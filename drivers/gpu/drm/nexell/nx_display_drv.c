// SPDX-License-Identifier: GPL-2.0
/*
 * Nexell S5P6818 display driver - atomic KMS (WIP, phase 4).
 *
 * A minimal single-CRTC / single-plane atomic-KMS driver built on
 * drm_simple_display_pipe + drm_gem_dma, exposing /dev/dri/card0 and a DRM
 * fbdev console on HDMI. It programmes the HDMI PHY/Link and the DPC timing
 * for the mode, and drives MLC.0 RGB layer 0 (the plane) from the DRM
 * framebuffer.
 */

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#include <linux/dma-mapping.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include "soc/s5pxx18_soc_mlc.h"
#include "soc/s5pxx18_soc_disptop.h"
#include "soc/s5pxx18_soc_dp_glue.h"
#include "soc/s5pxx18_dp_hdmi.h"

/* DISPLAYTOP clkgen modules feeding HDMI: spdif = module 2, vclk = module 4. */
#define NX_DISPTOP_CLKGEN_HDMI_SPDIF	0xc0105000
#define NX_DISPTOP_CLKGEN_HDMI_VCLK	0xc0109000
#define NX_CLKGEN_ON			0x0000000f

/* HDMI LINK/CTRL block. */
#define NX_HDMI_CTRL_BASE		0xc0200000
#define NX_HDMI_CTRL_SIZE		0x1000
#define NX_HDMI_HPD_STATUS		0x000c

/* MLC.0 (multi-layer controller feeding DPC.0). */
#define NX_MLC0_BASE			0xc0102000
#define NX_MLC0_SIZE			0x1000

/* Fixed mode = what u-boot set (MLC screensize reg reads 0x02cf04ff). */
#define FB_W				1280
#define FB_H				720

#define MAX_W				1920
#define MAX_H				1080

struct nx_drm {
	struct drm_device drm;
	void __iomem *clk_spdif;
	void __iomem *clk_vclk;
	void __iomem *hdmi_ctrl;
	void __iomem *mlc;
	struct drm_simple_display_pipe pipe;
	struct drm_connector conn;
	struct i2c_adapter *ddc;

	/* SoC HDMI/DPC self-programming (vendor SoC layer). */
	struct nx_drm_device nxdev;
	bool hdmi_ready;
};

#define pipe_to_nx(p)	container_of(p, struct nx_drm, pipe)
#define conn_to_nx(c)	container_of(c, struct nx_drm, conn)

/* ---- connector: HDMI, EDID from the DDC (i2c_1) ---- */

/* If the preferred mode is not supported, prefer the largest one that is. */
static void nx_conn_set_preferred(struct drm_connector *conn)
{
	struct drm_display_mode *mode;

	/* preferred modes first, then by size */
	drm_mode_sort(&conn->probed_modes);
	list_for_each_entry(mode, &conn->probed_modes, head) {
		if (mode->hdisplay > MAX_W || mode->vdisplay > MAX_H ||
		    mode->flags & DRM_MODE_FLAG_INTERLACE ||
		    !nx_dp_hdmi_mode_valid(mode))
			continue;
		mode->type |= DRM_MODE_TYPE_PREFERRED;
		break;
	}
}

static int nx_conn_get_modes(struct drm_connector *conn)
{
	struct nx_drm *nx = conn_to_nx(conn);
	const struct drm_edid *drm_edid;
	int n;

	if (nx->ddc) {
		drm_edid = drm_edid_read_ddc(conn, nx->ddc);
		drm_edid_connector_update(conn, drm_edid);
		if (drm_edid) {
			n = drm_edid_connector_add_modes(conn);
			drm_edid_free(drm_edid);
			if (n) {
				/* Guarantee the fixed 720p mode is offered too. */
				drm_add_modes_noedid(conn, FB_W, FB_H);
				if (nx->hdmi_ready)
					nx_conn_set_preferred(conn);
				return n;
			}
		}
	}
 
	/* No EDID (or empty): fall back to the bootloader's fixed mode. */
	n = drm_add_modes_noedid(conn, FB_W, FB_H);

	drm_set_preferred_mode(conn, FB_W, FB_H);
	return n;
}

static const struct drm_connector_helper_funcs nx_conn_helper_funcs = {
	.get_modes = nx_conn_get_modes,
};

static const struct drm_connector_funcs nx_conn_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* ---- SoC HDMI/DPC self-programming ---- */

/* DISPLAYTOP clkgen module physical bases (index 0..4). */
static const u32 nx_clkgen_phys[5] = {
	0xc0106000, 0xc0107000, 0xc0105000, 0xc0108000, 0xc0109000,
};

/* One-time SoC-layer base + reset + dp_output setup. */
static int nx_hdmi_setup(struct nx_drm *nx)
{
	struct device *dev = nx->drm.dev;
	struct dp_control_dev *dpc = &nx->nxdev.ctrl.dpc;
	void __iomem *base;
	int i;

	nx->nxdev.dev = dev;

	/* DISPLAYTOP + DPC.0 register bases (MLC.0 base set in probe). */
	base = devm_ioremap(dev, 0xc0101000, 0x1000);
	if (!base)
		return -ENOMEM;
	nx_soc_dp_cont_top_base(0, base);

	base = devm_ioremap(dev, 0xc0102800, 0x1000);	/* DPC.0 */
	if (!base)
		return -ENOMEM;
	nx_soc_dp_cont_dpc_base(0, base);

	nx_soc_dp_cont_mlc_base(0, nx->mlc);

	/* DISPLAYTOP clkgen module bases. */
	for (i = 0; i < 5; i++) {
		base = devm_ioremap(dev, nx_clkgen_phys[i], 0x100);
		if (!base)
			return -ENOMEM;
		nx_soc_dp_cont_top_clk_base(i, base);
	}

	/* HDMI register window (macros add 0x200000/0x210000/0xf0000). */
	nx->nxdev.res.dev_bases[0] = devm_ioremap(dev, 0xc0000000, 0x300000);
	if (!nx->nxdev.res.dev_bases[0])
		return -ENOMEM;
	nx->nxdev.res.num_devs = 1;

	/* HDMI resets: hdmi, video, spdif, tmds, phy (phy last, skipped by
	 * hdmi_reset and pulsed by the PHY programming). */
	for (i = 0; i < 5; i++) {
		struct reset_control *rc =
			devm_reset_control_get_exclusive_by_index(dev, i);
		if (IS_ERR(rc))
			return PTR_ERR(rc);
		nx->nxdev.res.dev_resets[i] = rc;
	}
	nx->nxdev.res.num_dev_resets = 5;

	dpc->module = 0;
	if (nx_dp_device_hdmi_register(dev, NULL, dpc))
		return -ENOMEM;

	/* Latch the HDMI register base + enable HPD interrupt. */
	dpc->ops->set_base(dpc, nx->nxdev.res.dev_bases,
			   nx->nxdev.res.num_devs);
	return 0;
}

/* Program the DPC timing + HDMI PHY/Link for a mode (independent of u-boot). */
static void nx_hdmi_set_mode(struct nx_drm *nx,
			     const struct drm_display_mode *in)
{
	struct dp_control_dev *dpc = &nx->nxdev.ctrl.dpc;
	struct dp_sync_info *sync = &dpc->sync;
	struct drm_display_mode mode = *in;	/* mode_set mutates it */

	/* Pick + program the HDMI preset (also fills dpc->ctrl). */
	if (nx_dp_hdmi_mode_set(&nx->nxdev, &mode, false, 0))
		return;

	/* Fill the DPC sync from the (now preset) timing. */
	sync->h_active_len  = mode.hdisplay;
	sync->h_sync_width  = mode.hsync_end - mode.hsync_start;
	sync->h_back_porch  = mode.htotal - mode.hsync_end;
	sync->h_front_porch = mode.hsync_start - mode.hdisplay;
	sync->h_sync_invert = !(mode.flags & DRM_MODE_FLAG_PHSYNC);
	sync->v_active_len  = mode.vdisplay;
	sync->v_sync_width  = mode.vsync_end - mode.vsync_start;
	sync->v_back_porch  = mode.vtotal - mode.vsync_end;
	sync->v_front_porch = mode.vsync_start - mode.vdisplay;
	sync->v_sync_invert = !(mode.flags & DRM_MODE_FLAG_PVSYNC);
	sync->pixel_clock_hz = mode.clock * 1000;
	sync->interlace = 0;

	nx_soc_dp_cont_prepare(dpc);		/* DPC timing */
	if (nx_dp_hdmi_mode_commit(&nx->nxdev, 0)) {	/* HDMI PHY + Link */
		dev_err(nx->drm.dev, "HDMI PHY/Link commit failed\n");
		return;
	}
	nx_soc_dp_cont_power_on(dpc, true);	/* DPC enable */
	nx_dp_hdmi_power(&nx->nxdev, true);	/* HDMI enable */
}

/* ---- plane/CRTC = MLC.0 RGB layer 0 ---- */

static void nx_pipe_enable(struct drm_simple_display_pipe *pipe,
			   struct drm_crtc_state *crtc_state,
			   struct drm_plane_state *plane_state)
{
	struct nx_drm *nx = pipe_to_nx(pipe);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct drm_gem_dma_object *gem;
	u32 stride = mode->hdisplay * 4;
	u32 addr = 0;

	if (plane_state->fb) {
		gem = drm_fb_dma_get_gem_obj(plane_state->fb, 0);
		addr = (u32)gem->dma_addr;
		stride = plane_state->fb->pitches[0];
	}

	/* Programme the DPC timing + HDMI PHY for this mode ourselves. */
	if (nx->hdmi_ready)
		nx_hdmi_set_mode(nx, mode);

	nx_mlc_set_base_address(0, nx->mlc);
	/* turn off whatever layer u-boot left running (stale RAM = noise) */
	nx_mlc_set_layer_enable(0, 1, 0);
	nx_mlc_set_dirty_flag(0, 1);

	nx_mlc_set_screen_size(0, mode->hdisplay, mode->vdisplay);
	nx_mlc_set_layer_priority(0, nx_mlc_priority_videofirst);

	nx_mlc_set_lock_size(0, 0, 16);
	nx_mlc_set_alpha_blending(0, 0, 0, 0);
	nx_mlc_set_color_inversion(0, 0, 0, 0);
	nx_mlc_set_format_rgb(0, 0, nx_mlc_rgbfmt_x8r8g8b8);
	nx_mlc_set_position(0, 0, 0, 0, mode->hdisplay - 1, mode->vdisplay - 1);
	nx_mlc_set_rgblayer_invalid_position(0, 0, 0, 0, 0, 0, 0, 0);
	nx_mlc_set_rgblayer_invalid_position(0, 0, 1, 0, 0, 0, 0, 0);
	nx_mlc_set_rgblayer_stride(0, 0, 4, stride);
	nx_mlc_set_rgblayer_address(0, 0, addr);
	nx_mlc_set_layer_enable(0, 0, 1);
	nx_mlc_set_dirty_flag(0, 0);
	nx_mlc_set_top_dirty_flag(0);
}

static void nx_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct nx_drm *nx = pipe_to_nx(pipe);

	nx_mlc_set_layer_enable(0, 0, 0);
	nx_mlc_set_dirty_flag(0, 0);
	nx_mlc_set_top_dirty_flag(0);

	if (nx->hdmi_ready) {
		nx_dp_hdmi_power(&nx->nxdev, false);
		nx_soc_dp_cont_power_on(&nx->nxdev.ctrl.dpc, false);
	}
}

static void nx_pipe_update(struct drm_simple_display_pipe *pipe,
			   struct drm_plane_state *old_state)
{
	struct drm_framebuffer *fb = pipe->plane.state->fb;
	struct drm_gem_dma_object *gem;

	if (!fb)
		return;
	gem = drm_fb_dma_get_gem_obj(fb, 0);
	nx_mlc_set_rgblayer_stride(0, 0, 4, fb->pitches[0]);
	nx_mlc_set_rgblayer_address(0, 0, (u32)gem->dma_addr);
	nx_mlc_set_dirty_flag(0, 0);
	nx_mlc_set_top_dirty_flag(0);
}

static enum drm_mode_status
nx_pipe_mode_valid(struct drm_simple_display_pipe *pipe,
		   const struct drm_display_mode *mode)
{
	struct nx_drm *nx = pipe_to_nx(pipe);

	/* With self-programming, accept any mode the HDMI presets support. */
	if (nx->hdmi_ready)
		return nx_dp_hdmi_mode_valid(mode) ? MODE_OK : MODE_BAD;

	/* Otherwise only the bootloader-programmed fixed mode works. */
	if (mode->hdisplay == FB_W && mode->vdisplay == FB_H)
		return MODE_OK;
	return MODE_BAD;
}

static const struct drm_simple_display_pipe_funcs nx_pipe_funcs = {
	.mode_valid = nx_pipe_mode_valid,
	.enable = nx_pipe_enable,
	.disable = nx_pipe_disable,
	.update = nx_pipe_update,
};

static const uint32_t nx_formats[] = {
	DRM_FORMAT_XRGB8888,
};

static const struct drm_mode_config_funcs nx_modecfg_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(nx_drm_fops);

static const struct drm_driver nx_drm_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = "nexell",
	.desc = "Nexell S5P6818 display",
	.major = 1,
	.minor = 0,
	.fops = &nx_drm_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int nx_load(struct nx_drm *nx)
{
	struct drm_device *drm = &nx->drm;
	struct device_node *ddc_node;
	u32 hpd;
	int ret;

	nx->clk_spdif = devm_ioremap(drm->dev, NX_DISPTOP_CLKGEN_HDMI_SPDIF, 0x100);
	nx->clk_vclk  = devm_ioremap(drm->dev, NX_DISPTOP_CLKGEN_HDMI_VCLK, 0x100);
	nx->hdmi_ctrl = devm_ioremap(drm->dev, NX_HDMI_CTRL_BASE, NX_HDMI_CTRL_SIZE);
	nx->mlc       = devm_ioremap(drm->dev, NX_MLC0_BASE, NX_MLC0_SIZE);
	if (!nx->clk_spdif || !nx->clk_vclk || !nx->hdmi_ctrl || !nx->mlc)
		return -ENOMEM;

	/*
	 * Register the MLC base with the soc layer now: the simple-pipe helper
	 * can call .update (which touches MLC) before .enable on the first
	 * modeset, so the base must be live before any pipe callback runs.
	 */
	nx_mlc_set_base_address(0, nx->mlc);

	/* Ungate the HDMI display clocks. */
	writel(NX_CLKGEN_ON, nx->clk_spdif);
	writel(NX_CLKGEN_ON, nx->clk_vclk);
	hpd = readl(nx->hdmi_ctrl + NX_HDMI_HPD_STATUS);
	dev_info(drm->dev, "HDMI clocks enabled; monitor %s\n",
		 (hpd & 1) ? "CONNECTED" : "not detected");

	if (dma_set_mask_and_coherent(drm->dev, DMA_BIT_MASK(32)))
		return -ENODEV;

	/* Set up the SoC HDMI/DPC layer so we can programme modes ourselves.
	 * Non-fatal: on failure we keep riding the bootloader-programmed mode. */
	ret = nx_hdmi_setup(nx);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret == 0)
		nx->hdmi_ready = true;
	else
		dev_warn(drm->dev,
			 "HDMI self-programming unavailable; using bootloader mode\n");

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 0;
	drm->mode_config.min_height = 0;
	drm->mode_config.max_width = MAX_W;
	drm->mode_config.max_height = MAX_H;
	drm->mode_config.funcs = &nx_modecfg_funcs;

	/* HDMI DDC for EDID (optional). */
	ddc_node = of_parse_phandle(drm->dev->of_node, "ddc-i2c-bus", 0);
	if (ddc_node) {
		nx->ddc = of_get_i2c_adapter_by_node(ddc_node);
		of_node_put(ddc_node);
		if (!nx->ddc)
			return -EPROBE_DEFER;
	}

	drm_connector_helper_add(&nx->conn, &nx_conn_helper_funcs);
	ret = drm_connector_init_with_ddc(drm, &nx->conn, &nx_conn_funcs,
					  DRM_MODE_CONNECTOR_HDMIA, nx->ddc);
	if (ret)
		return ret;

	ret = drm_simple_display_pipe_init(drm, &nx->pipe, &nx_pipe_funcs,
					   nx_formats, ARRAY_SIZE(nx_formats),
					   NULL, &nx->conn);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);
	return 0;
}

static int nx_display_probe(struct platform_device *pdev)
{
	struct nx_drm *nx;
	int ret;

	nx = devm_drm_dev_alloc(&pdev->dev, &nx_drm_driver, struct nx_drm, drm);
	if (IS_ERR(nx))
		return PTR_ERR(nx);

	ret = nx_load(nx);
	if (ret)
		return ret;

	ret = drm_dev_register(&nx->drm, 0);
	if (ret)
		return ret;

	drm_client_setup_with_fourcc(&nx->drm, DRM_FORMAT_XRGB8888);
	platform_set_drvdata(pdev, &nx->drm);
	return 0;
}

static void nx_display_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct nx_drm *nx = container_of(drm, struct nx_drm, drm);

	drm_dev_unregister(drm);
	drm_kms_helper_poll_fini(drm);
	drm_atomic_helper_shutdown(drm);
	if (nx->ddc)
		i2c_put_adapter(nx->ddc);
}

static const struct of_device_id nx_display_of_match[] = {
	{ .compatible = "nexell,s5p6818-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, nx_display_of_match);

static struct platform_driver nx_display_driver = {
	.probe = nx_display_probe,
	.remove = nx_display_remove,
	.driver = {
		.name = "nexell-display",
		.of_match_table = nx_display_of_match,
	},
};
module_platform_driver(nx_display_driver);

MODULE_DESCRIPTION("Nexell S5P6818 display/HDMI atomic-KMS driver");
MODULE_LICENSE("GPL");
