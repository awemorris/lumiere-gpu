// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_disp.c: DISP2 display controller KMS driver (ghci.md 13.2, 13.3).
 *
 * When the GPU has a DISP2 extended capability with DC_ID == "ATDC", we expose
 * a single simple display pipeline driven in ring order via CMD_DISP_SET and
 * CMD_FLIP.
 */

#include <drm/drm_atomic_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_edid.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#include "ghci_drv.h"

static const u32 ghci_disp_all_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
};

static int ghci_disp_dc_format(u32 fourcc, u32 *dc_fmt)
{
	switch (fourcc) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		*dc_fmt = GHCI_DC_FMT_BGRA8;
		return 0;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		*dc_fmt = GHCI_DC_FMT_RGBA8;
		return 0;
	case DRM_FORMAT_RGB565:
		*dc_fmt = GHCI_DC_FMT_RGB565;
		return 0;
	default:
		return -EINVAL;
	}
}

static void ghci_disp_read_modes(struct ghci_device *gdev)
{
	struct ghci_disp *disp = &gdev->disp;
	unsigned int n = GHCI_DC_CAPS_MODES(disp->dc_caps);
	unsigned int i;

	if (n > GHCI_DISP_MAX_MODES)
		n = GHCI_DISP_MAX_MODES;

	disp->num_modes = 0;
	for (i = 0; i < n; i++) {
		struct drm_display_mode *m = &disp->modes[disp->num_modes];
		u32 h0, h1, v0, v1, clk, flags;

		ghci_write(gdev, gdev->disp2_regs + GHCI_DC_MODE_INDEX, i);
		h0 = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_MODE_H0);
		h1 = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_MODE_H1);
		v0 = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_MODE_V0);
		v1 = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_MODE_V1);
		clk = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_MODE_CLOCK);
		flags = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_MODE_FLAGS);

		if (!(h0 & 0xffff) || !(v0 & 0xffff) || !clk)
			continue;

		m->hdisplay = h0 & 0xffff;
		m->hsync_start = m->hdisplay + (h1 & 0xffff);
		m->hsync_end = m->hsync_start + (h0 >> 16);
		m->htotal = m->hsync_end + (h1 >> 16);

		m->vdisplay = v0 & 0xffff;
		m->vsync_start = m->vdisplay + (v1 & 0xffff);
		m->vsync_end = m->vsync_start + (v0 >> 16);
		m->vtotal = m->vsync_end + (v1 >> 16);

		m->clock = clk;
		m->flags = ((flags & 1) ? DRM_MODE_FLAG_PHSYNC :
					  DRM_MODE_FLAG_NHSYNC) |
			   ((flags & 2) ? DRM_MODE_FLAG_PVSYNC :
					  DRM_MODE_FLAG_NVSYNC);
		disp->mode_pclk_sel[disp->num_modes] =
			GHCI_DC_MODE_PCLK_SEL(flags);

		drm_mode_set_name(m);
		if (disp->num_modes == 0)
			m->type |= DRM_MODE_TYPE_PREFERRED;
		m->type |= DRM_MODE_TYPE_DRIVER;
		disp->num_modes++;
	}
}

static u32 ghci_disp_pclk_sel_for_mode(const struct ghci_disp *disp,
				       const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < disp->num_modes; i++) {
		if (disp->modes[i].hdisplay == mode->hdisplay &&
		    disp->modes[i].vdisplay == mode->vdisplay &&
		    disp->modes[i].clock == mode->clock)
			return disp->mode_pclk_sel[i];
	}

	return 0;
}

static int ghci_disp_connector_get_modes(struct drm_connector *connector)
{
	struct ghci_device *gdev = to_ghci(connector->dev);
	struct ghci_disp *disp = &gdev->disp;
	unsigned int i;
	int count = 0;

	for (i = 0; i < disp->num_modes; i++) {
		struct drm_display_mode *m;

		m = drm_mode_duplicate(connector->dev, &disp->modes[i]);
		if (!m)
			break;
		drm_mode_probed_add(connector, m);
		count++;
	}

	if (!count) {
		count = drm_add_modes_noedid(connector, 1920, 1080);
		drm_set_preferred_mode(connector, 1024, 768);
	}

	return count;
}

static enum drm_connector_status
ghci_disp_connector_detect(struct drm_connector *connector, bool force)
{
	struct ghci_device *gdev = to_ghci(connector->dev);
	u32 status;

	if (!(gdev->disp.dc_caps & GHCI_DC_CAPS_SENSE))
		return connector_status_connected;

	status = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_STATUS);
	return (status & GHCI_DC_ST_CONNECTED) ? connector_status_connected :
						  connector_status_disconnected;
}

static const struct drm_connector_helper_funcs ghci_disp_conn_helper_funcs = {
	.get_modes = ghci_disp_connector_get_modes,
};

static const struct drm_connector_funcs ghci_disp_conn_funcs = {
	.detect = ghci_disp_connector_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static int ghci_disp_check(struct drm_simple_display_pipe *pipe,
			   struct drm_plane_state *plane_state,
			   struct drm_crtc_state *crtc_state)
{
	struct ghci_device *gdev = to_ghci(pipe->crtc.dev);
	struct drm_framebuffer *fb = plane_state->fb;
	struct drm_gem_object *obj;
	u32 pa;

	if (gdev->polled)
		crtc_state->no_vblank = true;

	if (!fb)
		return 0;

	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return -EINVAL;

	return ghci_bo_scanout_addr(gdev, to_ghci_bo(obj), &pa);
}

static void ghci_disp_enable(struct drm_simple_display_pipe *pipe,
			     struct drm_crtc_state *crtc_state,
			     struct drm_plane_state *plane_state)
{
	struct ghci_device *gdev = to_ghci(pipe->crtc.dev);
	struct ghci_disp *disp = &gdev->disp;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	struct drm_framebuffer *fb = plane_state->fb;
	struct drm_gem_object *obj;
	u32 dc_fmt = GHCI_DC_FMT_BGRA8;
	u32 pa = 0;
	u32 ctrl_base;
	u32 set_pkts[1 + 2 * 13];
	u32 flip_pkt[8];
	u32 en_pkt[3];
	u32 sync_pol;
	u32 pclk_sel;
	u64 seq;
	int n = 0;
	int ret;

	if (!fb)
		return;

	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj || ghci_bo_scanout_addr(gdev, to_ghci_bo(obj), &pa))
		return;

	ghci_disp_dc_format(fb->format->format, &dc_fmt);

	ctrl_base = GHCI_DC_CTRL_FORMAT(dc_fmt);
	if (disp->dc_caps & BIT(1))
		ctrl_base |= GHCI_DC_CTRL_OUTPUT_HDMI;

	sync_pol = ((mode->flags & DRM_MODE_FLAG_PHSYNC) ? BIT(0) : 0) |
		   ((mode->flags & DRM_MODE_FLAG_PVSYNC) ? BIT(1) : 0);
	pclk_sel = ghci_disp_pclk_sel_for_mode(disp, mode);

	/* CMD_DISP_SET with flags[0] = 1 (wait idle) to configure mode. */
	set_pkts[n++] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET, 1 + 2 * 13, 1);
	set_pkts[n++] = GHCI_DC_CTRL;
	set_pkts[n++] = ctrl_base;
	set_pkts[n++] = GHCI_DC_FB_STRIDE;
	set_pkts[n++] = fb->pitches[0];
	set_pkts[n++] = GHCI_DC_FB_SIZE;
	set_pkts[n++] = ((u32)mode->vdisplay << 16) | mode->hdisplay;
	set_pkts[n++] = GHCI_DC_H_ACTIVE;
	set_pkts[n++] = mode->hdisplay;
	set_pkts[n++] = GHCI_DC_H_FP;
	set_pkts[n++] = mode->hsync_start - mode->hdisplay;
	set_pkts[n++] = GHCI_DC_H_SYNC;
	set_pkts[n++] = mode->hsync_end - mode->hsync_start;
	set_pkts[n++] = GHCI_DC_H_BP;
	set_pkts[n++] = mode->htotal - mode->hsync_end;
	set_pkts[n++] = GHCI_DC_V_ACTIVE;
	set_pkts[n++] = mode->vdisplay;
	set_pkts[n++] = GHCI_DC_V_FP;
	set_pkts[n++] = mode->vsync_start - mode->vdisplay;
	set_pkts[n++] = GHCI_DC_V_SYNC;
	set_pkts[n++] = mode->vsync_end - mode->vsync_start;
	set_pkts[n++] = GHCI_DC_V_BP;
	set_pkts[n++] = mode->vtotal - mode->vsync_end;
	set_pkts[n++] = GHCI_DC_SYNC_POL;
	set_pkts[n++] = sync_pol;
	set_pkts[n++] = GHCI_DC_PCLK_SEL;
	set_pkts[n++] = pclk_sel;

	flip_pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_FLIP, 8, 0);
	flip_pkt[1] = 0;
	flip_pkt[2] = pa;
	flip_pkt[3] = 0;
	flip_pkt[4] = GHCI_FLIP_FLAG_IMMEDIATE;
	flip_pkt[5] = (++disp->flip_seq) & 0x7fffffffu;
	flip_pkt[6] = 0;
	flip_pkt[7] = 0;

	en_pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET, 3, 0);
	en_pkt[1] = GHCI_DC_CTRL;
	en_pkt[2] = ctrl_base | GHCI_DC_CTRL_ENABLE;

	mutex_lock(&gdev->ring_lock);
	ret = ghci_ring_emit_locked(gdev, set_pkts, n);
	if (!ret)
		ret = ghci_ring_emit_locked(gdev, flip_pkt,
					    ARRAY_SIZE(flip_pkt));
	if (!ret)
		ret = ghci_ring_emit_locked(gdev, en_pkt, ARRAY_SIZE(en_pkt));
	mutex_unlock(&gdev->ring_lock);

	if (!ret) {
		seq = ghci_ring_emit_fence(gdev);
		ghci_fence_wait(gdev, seq, 1000);
	}

	if (disp->boot_fb_active) {
		ghci_hw_close_local_window(gdev);
		disp->boot_fb_active = false;
	}

	drm_crtc_vblank_on(&pipe->crtc);
}

static void ghci_disp_disable(struct drm_simple_display_pipe *pipe)
{
	struct ghci_device *gdev = to_ghci(pipe->crtc.dev);
	u32 dis_pkt[3];
	u64 seq;

	drm_crtc_vblank_off(&pipe->crtc);

	dis_pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET, 3, 1);
	dis_pkt[1] = GHCI_DC_CTRL;
	dis_pkt[2] = 0;

	if (!ghci_ring_emit(gdev, dis_pkt, ARRAY_SIZE(dis_pkt))) {
		seq = ghci_ring_emit_fence(gdev);
		ghci_fence_wait(gdev, seq, 1000);
	}
}

static void ghci_disp_update(struct drm_simple_display_pipe *pipe,
			     struct drm_plane_state *old_state)
{
	struct ghci_device *gdev = to_ghci(pipe->crtc.dev);
	struct ghci_disp *disp = &gdev->disp;
	struct drm_plane_state *state = pipe->plane.state;
	struct drm_crtc *crtc = &pipe->crtc;
	struct drm_pending_vblank_event *event;
	struct drm_gem_object *obj;
	u32 pa;

	if (state->fb && state->fb != old_state->fb) {
		obj = drm_gem_fb_get_obj(state->fb, 0);
		if (obj && !ghci_bo_scanout_addr(gdev, to_ghci_bo(obj), &pa)) {
			u32 flip_pkt[8] = {
				GHCI_MAKE_HEADER(GHCI_CMD_FLIP, 8, 0),
				0,
				pa,
				0,
				GHCI_FLIP_FLAG_VSYNC_WAIT,
				(++disp->flip_seq) & 0x7fffffffu,
				0,
				0,
			};

			if (!ghci_ring_emit(gdev, flip_pkt,
					    ARRAY_SIZE(flip_pkt))) {
				u64 seq = ghci_ring_emit_fence(gdev);

				ghci_fence_wait(gdev, seq, 1000);
			}
			if (disp->boot_fb_active) {
				ghci_hw_close_local_window(gdev);
				disp->boot_fb_active = false;
			}
		}
	}

	spin_lock_irq(&crtc->dev->event_lock);
	event = crtc->state->event;
	if (event) {
		crtc->state->event = NULL;
		if (drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, event);
		else
			drm_crtc_send_vblank_event(crtc, event);
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static int ghci_disp_enable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct ghci_device *gdev = to_ghci(pipe->crtc.dev);
	u32 mask;

	if (gdev->polled)
		return -EINVAL;

	gdev->disp.vblank_enabled = true;
	mask = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_IRQ_ENABLE);
	mask |= GHCI_DC_IRQ_VSYNC | GHCI_DC_IRQ_FLIP_DONE |
		GHCI_DC_IRQ_HOTPLUG;
	ghci_write(gdev, gdev->disp2_regs + GHCI_DC_IRQ_ENABLE, mask);
	return 0;
}

static void ghci_disp_disable_vblank(struct drm_simple_display_pipe *pipe)
{
	struct ghci_device *gdev = to_ghci(pipe->crtc.dev);
	u32 mask;

	gdev->disp.vblank_enabled = false;
	mask = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_IRQ_ENABLE);
	mask &= ~GHCI_DC_IRQ_VSYNC;
	ghci_write(gdev, gdev->disp2_regs + GHCI_DC_IRQ_ENABLE, mask);
}

static const struct drm_simple_display_pipe_funcs ghci_disp_pipe_funcs = {
	.check = ghci_disp_check,
	.enable = ghci_disp_enable,
	.disable = ghci_disp_disable,
	.update = ghci_disp_update,
	.enable_vblank = ghci_disp_enable_vblank,
	.disable_vblank = ghci_disp_disable_vblank,
};

static struct drm_framebuffer *
ghci_disp_fb_create(struct drm_device *dev, struct drm_file *file,
		    const struct drm_mode_fb_cmd2 *mode_cmd)
{
	struct ghci_device *gdev = to_ghci(dev);
	u32 dc_fmt;

	if (ghci_disp_dc_format(mode_cmd->pixel_format, &dc_fmt))
		return ERR_PTR(-EINVAL);

	/* DISP2 framebuffer row stride must be 64-byte aligned (memory line). */
	if (mode_cmd->pitches[0] & 63)
		return ERR_PTR(-EINVAL);

	if (!(gdev->disp.dc_caps & (1u << (4 + dc_fmt))) &&
	    (gdev->disp.dc_caps & 0x70u))
		return ERR_PTR(-EINVAL);

	return drm_gem_fb_create(dev, file, mode_cmd);
}

static const struct drm_mode_config_funcs ghci_mode_config_funcs = {
	.fb_create = ghci_disp_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

void ghci_disp_irq(struct ghci_device *gdev)
{
	u32 st;

	if (!gdev->has_display)
		return;

	st = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_IRQ_STATUS);
	if (!st)
		return;

	ghci_write(gdev, gdev->disp2_regs + GHCI_DC_IRQ_STATUS, st);

	if (st & GHCI_DC_IRQ_VSYNC)
		drm_crtc_handle_vblank(&gdev->disp.pipe.crtc);

	if (st & GHCI_DC_IRQ_HOTPLUG)
		drm_kms_helper_hotplug_event(&gdev->drm);
}

int ghci_disp_init(struct ghci_device *gdev)
{
	struct ghci_disp *disp = &gdev->disp;
	u32 dc_id;
	int ret;

	if (!gdev->disp2_regs)
		return 0;

	dc_id = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_ID);
	if (dc_id != GHCI_DC_ID_VALUE) {
		drm_warn(&gdev->drm, "unexpected DISP2 ID %08x; ignoring display\n",
			 dc_id);
		return 0;
	}

	disp->dc_caps = ghci_read(gdev, gdev->disp2_regs + GHCI_DC_CAPS);
	disp->boot_fb_active = !!(ghci_read(gdev, gdev->disp2_regs + GHCI_DC_CTRL) &
				  GHCI_DC_CTRL_ENABLE);

	ghci_disp_read_modes(gdev);

	ret = drmm_mode_config_init(&gdev->drm);
	if (ret)
		return ret;

	gdev->drm.mode_config.min_width = 64;
	gdev->drm.mode_config.max_width = 16384;
	gdev->drm.mode_config.min_height = 64;
	gdev->drm.mode_config.max_height = 16384;
	gdev->drm.mode_config.preferred_depth = 24;
	gdev->drm.mode_config.funcs = &ghci_mode_config_funcs;

	ret = drm_connector_init(&gdev->drm, &disp->connector,
				 &ghci_disp_conn_funcs,
				 (disp->dc_caps & BIT(1)) ?
					 DRM_MODE_CONNECTOR_HDMIA :
					 DRM_MODE_CONNECTOR_VGA);
	if (ret)
		return ret;

	drm_connector_helper_add(&disp->connector, &ghci_disp_conn_helper_funcs);
	disp->connector.polled = DRM_CONNECTOR_POLL_HPD;

	ret = drm_simple_display_pipe_init(&gdev->drm, &disp->pipe,
					   &ghci_disp_pipe_funcs,
					   ghci_disp_all_formats,
					   ARRAY_SIZE(ghci_disp_all_formats),
					   NULL, &disp->connector);
	if (ret)
		return ret;

	ret = drm_vblank_init(&gdev->drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(&gdev->drm);
	drm_kms_helper_poll_init(&gdev->drm);

	gdev->has_display = true;
	if (!gdev->polled) {
		ghci_write(gdev, gdev->disp2_regs + GHCI_DC_IRQ_STATUS, ~0u);
		ghci_write(gdev, gdev->disp2_regs + GHCI_DC_IRQ_ENABLE,
			   GHCI_DC_IRQ_HOTPLUG);
		ghci_hw_update_irq_mask(gdev);
	}

	return 0;
}

void ghci_disp_fini(struct ghci_device *gdev)
{
	if (!gdev->has_display)
		return;

	ghci_write(gdev, gdev->disp2_regs + GHCI_DC_IRQ_ENABLE, 0);
	drm_kms_helper_poll_fini(&gdev->drm);
	drm_atomic_helper_shutdown(&gdev->drm);
	gdev->has_display = false;
}
