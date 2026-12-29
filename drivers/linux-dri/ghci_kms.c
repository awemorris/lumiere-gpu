// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_kms.c: Linux DRM atomic KMS objects (primary plane, CRTC, encoder,
 * connector, framebuffer validation, and commit_tail) built on top of the
 * display command layer in ghci_dc.h.
 */

#include <linux/dma-resv.h>
#include <linux/i2c.h>
#include <linux/overflow.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/version.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "ghci_drv.h"

/* Maps a DRM fourcc format to its GHCI scanout format ID and pixel size. */
struct ghci_fmt_entry {
	u32 fourcc;
	u8 ghci_fmt;
	u8 cpp;
};

/* Candidate linear scanout formats supported by GHCI 1.x display controllers. */
static const struct ghci_fmt_entry ghci_scanout_fmts[] = {
	{ DRM_FORMAT_XRGB8888,    GHCI_FMT_B8G8R8A8_UNORM,        4 },
	{ DRM_FORMAT_ARGB8888,    GHCI_FMT_B8G8R8A8_UNORM,        4 },
	{ DRM_FORMAT_XBGR8888,    GHCI_FMT_R8G8B8A8_UNORM,        4 },
	{ DRM_FORMAT_ABGR8888,    GHCI_FMT_R8G8B8A8_UNORM,        4 },
	{ DRM_FORMAT_XBGR2101010, GHCI_FMT_A2B10G10R10_UNORM_P32, 4 },
	{ DRM_FORMAT_ABGR2101010, GHCI_FMT_A2B10G10R10_UNORM_P32, 4 },
	{ DRM_FORMAT_RGB565,      GHCI_FMT_R5G6B5_UNORM_P16,      2 },
};

/* Linear modifier list exposed on every plane. */
static const u64 ghci_linear_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

/* Hardware cursor supports fixed 64x64 linear ARGB8888 only. */
static const u32 ghci_cursor_formats[] = {
	DRM_FORMAT_ARGB8888,
};

/* Per-plane atomic state carrying the pre-allocated scanout reference. */
struct ghci_plane_state {
	struct drm_plane_state base;
	struct ghci_scan_ref *scan_ref;
};

/* Primary or cursor DRM plane wrapper linking back to its display controller. */
struct ghci_plane {
	struct drm_plane base;
	struct ghci_dc *dc;
};

/* One per-display KMS output bundle: CRTC, TMDS encoder, and HDMI-A connector. */
struct ghci_output {
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct ghci_dc *dc;
	struct ghci_device *gdev;
	struct i2c_adapter *ddc;
	const struct drm_edid *cached_edid;
	enum drm_connector_status last_status;
};

static inline struct ghci_plane_state *
to_ghci_plane_state(struct drm_plane_state *state)
{
	return container_of(state, struct ghci_plane_state, base);
}

static inline struct ghci_plane *to_ghci_plane(struct drm_plane *plane)
{
	return container_of(plane, struct ghci_plane, base);
}

static inline struct ghci_output *crtc_to_output(struct drm_crtc *crtc)
{
	return container_of(crtc, struct ghci_output, crtc);
}

static inline struct ghci_output *
connector_to_output(struct drm_connector *connector)
{
	return container_of(connector, struct ghci_output, connector);
}

/* ---- Format and mode helpers ---- */

/* Finds the GHCI format entry if supported for scanout by this device. */
static const struct ghci_fmt_entry *
ghci_find_scanout_fmt(const struct ghci_device *gdev, u32 fourcc)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(ghci_scanout_fmts); i++) {
		u32 feat;

		if (ghci_scanout_fmts[i].fourcc != fourcc)
			continue;
		feat = ghci_caps_word(gdev, GHCI_CAP_WORD_FMT_BASE +
					    ghci_scanout_fmts[i].ghci_fmt);
		if (feat & GHCI_FMT_FEAT_SCANOUT)
			return &ghci_scanout_fmts[i];
		return NULL;
	}

	return NULL;
}

/* Copies the capability words used by ghci_mode_check(). */
static void ghci_read_disp_caps(const struct ghci_device *gdev,
				struct ghci_disp_caps *caps)
{
	caps->pclk_min_khz = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ);
	caps->pclk_max_khz = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ);
	caps->pclk_info = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_PCLK_INFO);
	caps->limits_h = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_LIMITS_H);
	caps->limits_v = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_LIMITS_V);
	caps->min_h_blank = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_MIN_H_BLANK);
	caps->min_v_blank = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_MIN_V_BLANK);
}

/* Converts a DRM display mode into a GHCI timing descriptor if progressive. */
static bool ghci_drm_mode_to_desc(const struct drm_display_mode *mode,
				  GhciDisplayModeDesc *desc)
{
	if (mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN |
			   DRM_MODE_FLAG_3D_MASK))
		return false;
	if (mode->vscan > 1 || mode->hskew != 0)
		return false;
	if (mode->clock <= 0 ||
	    mode->hdisplay <= 0 || mode->htotal <= 0 ||
	    mode->vdisplay <= 0 || mode->vtotal <= 0)
		return false;
	if (mode->htotal > U16_MAX || mode->vtotal > U16_MAX ||
	    mode->hsync_start > U16_MAX || mode->hsync_end > U16_MAX ||
	    mode->vsync_start > U16_MAX || mode->vsync_end > U16_MAX)
		return false;

	memset(desc, 0, sizeof(*desc));
	desc->struct_bytes = (u32)sizeof(*desc);
	desc->pixel_clock_khz = (u32)mode->clock;
	desc->hactive = (u16)mode->hdisplay;
	desc->hsync_start = (u16)mode->hsync_start;
	desc->hsync_end = (u16)mode->hsync_end;
	desc->htotal = (u16)mode->htotal;
	desc->vactive = (u16)mode->vdisplay;
	desc->vsync_start = (u16)mode->vsync_start;
	desc->vsync_end = (u16)mode->vsync_end;
	desc->vtotal = (u16)mode->vtotal;
	if (mode->flags & DRM_MODE_FLAG_PHSYNC)
		desc->flags |= GHCI_DISP_MODE_FLAG_HSYNC_POS;
	if (mode->flags & DRM_MODE_FLAG_PVSYNC)
		desc->flags |= GHCI_DISP_MODE_FLAG_VSYNC_POS;
	desc->mode_id = GHCI_DISP_MODE_ID_ARBITRARY;
	return true;
}

/* Populates a drm_display_mode from a GHCI fixed mode descriptor. */
static void ghci_desc_to_drm_mode(const GhciDisplayModeDesc *desc,
				  struct drm_display_mode *mode)
{
	mode->clock = (int)desc->pixel_clock_khz;
	mode->hdisplay = desc->hactive;
	mode->hsync_start = desc->hsync_start;
	mode->hsync_end = desc->hsync_end;
	mode->htotal = desc->htotal;
	mode->vdisplay = desc->vactive;
	mode->vsync_start = desc->vsync_start;
	mode->vsync_end = desc->vsync_end;
	mode->vtotal = desc->vtotal;
	mode->flags = 0;
	mode->flags |= (desc->flags & GHCI_DISP_MODE_FLAG_HSYNC_POS) ?
		       DRM_MODE_FLAG_PHSYNC : DRM_MODE_FLAG_NHSYNC;
	mode->flags |= (desc->flags & GHCI_DISP_MODE_FLAG_VSYNC_POS) ?
		       DRM_MODE_FLAG_PVSYNC : DRM_MODE_FLAG_NVSYNC;
	mode->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_set_name(mode);
}

/* Validates a DRM mode against capabilities and optionally snaps to a fixed mode. */
static enum drm_mode_status
ghci_validate_drm_mode(struct ghci_output *out,
		       const struct drm_display_mode *mode,
		       struct drm_display_mode *adjusted)
{
	struct ghci_dc *dc;
	const struct drm_display_info *info;
	struct ghci_disp_caps caps;
	GhciDisplayModeDesc desc;

	if (!ghci_drm_mode_to_desc(mode, &desc))
		return MODE_BAD;

	dc = out->dc;
	info = &out->connector.display_info;
	ghci_read_disp_caps(out->gdev, &caps);

	if (!(caps.pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK)) {
		int idx;

		idx = ghci_mode_match_fixed(dc->fixed, dc->num_fixed, &desc);
		if (idx < 0)
			return MODE_BAD;
		desc = dc->fixed[idx];
		if (adjusted)
			ghci_desc_to_drm_mode(&desc, adjusted);
	}

	if (info->max_tmds_clock > 0 &&
	    desc.pixel_clock_khz > (u32)info->max_tmds_clock)
		return MODE_CLOCK_HIGH;

	/* Clocks above 340 MHz require hardware scrambling, DDC, and sink SCDC. */
	if (desc.pixel_clock_khz > GHCI_HDMI_TMDS_SCRAMBLE_KHZ) {
		if (!(caps.pclk_info & GHCI_DISP_INFO_TMDS_SCRAMBLE) ||
		    !(caps.pclk_info & GHCI_DISP_INFO_HAS_I2C) ||
		    !out->ddc ||
		    !info->hdmi.scdc.supported ||
		    !info->hdmi.scdc.scrambling.supported)
			return MODE_CLOCK_HIGH;
	}

	if (ghci_mode_check(&caps, &desc, dc->fixed, dc->num_fixed) !=
	    GHCI_DISP_MODE_STATUS_OK)
		return MODE_BAD;

	return MODE_OK;
}

/* ---- Framebuffer creation ---- */

static const struct drm_framebuffer_funcs ghci_fb_funcs = {
	.destroy = drm_gem_fb_destroy,
	.create_handle = drm_gem_fb_create_handle,
};

/* Validates scanout requirements before creating a linear GEM framebuffer. */
static struct drm_framebuffer *
ghci_fb_create(struct drm_device *dev, struct drm_file *file,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 17, 0)
	       const struct drm_format_info *info,
#endif
	       const struct drm_mode_fb_cmd2 *mode_cmd)
{
	struct ghci_device *gdev;
	const struct ghci_fmt_entry *fmt;
	struct drm_gem_object *obj;
	struct ghci_bo *bo;
	struct ghci_scan_req req;
	u64 pa;
	u64 start;
	int ret;

	gdev = to_ghci(dev);

	if ((mode_cmd->flags & DRM_MODE_FB_MODIFIERS) &&
	    mode_cmd->modifier[0] != DRM_FORMAT_MOD_LINEAR)
		return ERR_PTR(-EINVAL);

	fmt = ghci_find_scanout_fmt(gdev, mode_cmd->pixel_format);
	if (!fmt)
		return ERR_PTR(-EINVAL);

	if (mode_cmd->pitches[0] == 0u ||
	    !IS_ALIGNED(mode_cmd->pitches[0], GHCI_SCAN_ALIGN) ||
	    !IS_ALIGNED(mode_cmd->offsets[0], GHCI_SCAN_ALIGN))
		return ERR_PTR(-EINVAL);

	obj = drm_gem_object_lookup(file, mode_cmd->handles[0]);
	if (!obj)
		return ERR_PTR(-ENOENT);

	bo = to_ghci_bo(obj);
	if (!obj->import_attach && !(bo->flags & DRM_GHCI_BO_SCANOUT)) {
		drm_gem_object_put(obj);
		return ERR_PTR(-EINVAL);
	}

	ret = ghci_bo_scanout_addr(gdev, bo, &pa);
	if (ret) {
		drm_gem_object_put(obj);
		return ERR_PTR(-EINVAL);
	}

	memset(&req, 0, sizeof(req));
	req.base = pa;
	req.size = obj->size;
	req.pa_bits = gdev->pa_bits;
	req.offset = mode_cmd->offsets[0];
	req.pitch = mode_cmd->pitches[0];
	req.cpp = fmt->cpp;
	req.width = mode_cmd->width;
	req.height = mode_cmd->height;

	ret = ghci_scan_check(&req, &start);
	drm_gem_object_put(obj);
	if (ret)
		return ERR_PTR(-EINVAL);

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 17, 0)
	return drm_gem_fb_create_with_funcs(dev, file, info, mode_cmd,
					    &ghci_fb_funcs);
#else
	return drm_gem_fb_create_with_funcs(dev, file, mode_cmd, &ghci_fb_funcs);
#endif
}

/* ---- Primary plane ---- */

static void ghci_plane_reset(struct drm_plane *plane)
{
	struct ghci_plane_state *pstate;

	if (plane->state) {
		pstate = to_ghci_plane_state(plane->state);
		ghci_scan_ref_put(pstate->scan_ref);
		pstate->scan_ref = NULL;
		__drm_atomic_helper_plane_destroy_state(plane->state);
		kfree(pstate);
		plane->state = NULL;
	}

	pstate = kzalloc(sizeof(*pstate), GFP_KERNEL);
	if (!pstate)
		return;

	__drm_atomic_helper_plane_reset(plane, &pstate->base);
}

static struct drm_plane_state *
ghci_plane_duplicate_state(struct drm_plane *plane)
{
	struct ghci_plane_state *old_st;
	struct ghci_plane_state *new_st;

	if (WARN_ON(!plane->state))
		return NULL;

	old_st = to_ghci_plane_state(plane->state);
	new_st = kzalloc(sizeof(*new_st), GFP_KERNEL);
	if (!new_st)
		return NULL;

	__drm_atomic_helper_plane_duplicate_state(plane, &new_st->base);
	new_st->scan_ref = old_st->scan_ref;
	ghci_scan_ref_get(new_st->scan_ref);
	return &new_st->base;
}

static void ghci_plane_destroy_state(struct drm_plane *plane,
				     struct drm_plane_state *state)
{
	struct ghci_plane_state *pstate;

	pstate = to_ghci_plane_state(state);
	ghci_scan_ref_put(pstate->scan_ref);
	pstate->scan_ref = NULL;
	__drm_atomic_helper_plane_destroy_state(state);
	kfree(pstate);
}

static bool ghci_plane_format_mod_supported(struct drm_plane *plane,
					    u32 format, u64 modifier)
{
	(void)plane;
	(void)format;
	return modifier == DRM_FORMAT_MOD_LINEAR;
}

static const struct drm_plane_funcs ghci_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.reset = ghci_plane_reset,
	.atomic_duplicate_state = ghci_plane_duplicate_state,
	.atomic_destroy_state = ghci_plane_destroy_state,
	.format_mod_supported = ghci_plane_format_mod_supported,
};

/* Validates primary plane placement, scanout alignment, and protection flags. */
static int ghci_primary_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state;
	struct drm_crtc_state *crtc_state;
	struct ghci_device *gdev;
	const struct ghci_fmt_entry *fmt;
	struct drm_framebuffer *fb;
	struct drm_gem_object *obj;
	struct ghci_bo *bo;
	struct ghci_scan_req req;
	u64 pa;
	u64 start;
	u32 prot_maps;
	int ret;

	new_state = drm_atomic_get_new_plane_state(state, plane);
	gdev = to_ghci(plane->dev);

	if (!new_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (!crtc_state)
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, true);
	if (ret)
		return ret;

	if (!new_state->visible)
		return 0;

	/* Primary plane must cover the entire active display area. */
	if (new_state->dst.x1 != 0 || new_state->dst.y1 != 0 ||
	    new_state->dst.x2 != crtc_state->mode.hdisplay ||
	    new_state->dst.y2 != crtc_state->mode.vdisplay)
		return -EINVAL;

	fb = new_state->fb;
	fmt = ghci_find_scanout_fmt(gdev, fb->format->format);
	if (!fmt)
		return -EINVAL;

	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return -EINVAL;
	bo = to_ghci_bo(obj);

	mutex_lock(&bo->lock);
	prot_maps = bo->prot_maps;
	mutex_unlock(&bo->lock);
	if (prot_maps != 0u &&
	    !(gdev->ext_cap_feature2 & GHCI_CAP2_DISP_PROTECTED))
		return -EINVAL;

	ret = ghci_bo_scanout_addr(gdev, bo, &pa);
	if (ret)
		return -EINVAL;

	memset(&req, 0, sizeof(req));
	req.base = pa;
	req.size = obj->size;
	req.pa_bits = gdev->pa_bits;
	req.offset = fb->offsets[0];
	req.pitch = fb->pitches[0];
	req.cpp = fmt->cpp;
	req.x = (u32)(new_state->src.x1 >> 16);
	req.y = (u32)(new_state->src.y1 >> 16);
	req.width = (u32)(drm_rect_width(&new_state->src) >> 16);
	req.height = (u32)(drm_rect_height(&new_state->src) >> 16);

	return ghci_scan_check(&req, &start);
}

/* Allocates a fresh scanout reference for every primary plane commit. */
static int ghci_primary_prepare_fb(struct drm_plane *plane,
				   struct drm_plane_state *new_state)
{
	struct ghci_plane_state *pstate;
	struct ghci_device *gdev;
	const struct ghci_fmt_entry *fmt;
	struct drm_framebuffer *fb;
	struct drm_gem_object *obj;
	struct ghci_scan_ref *sref;
	struct ghci_scan_req req;
	u64 pa;
	u64 start;
	int ret;

	pstate = to_ghci_plane_state(new_state);
	gdev = to_ghci(plane->dev);

	if (!new_state->fb) {
		ghci_scan_ref_put(pstate->scan_ref);
		pstate->scan_ref = NULL;
		return 0;
	}

	ret = drm_gem_plane_helper_prepare_fb(plane, new_state);
	if (ret)
		return ret;

	fb = new_state->fb;
	fmt = ghci_find_scanout_fmt(gdev, fb->format->format);
	if (!fmt)
		return -EINVAL;

	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return -EINVAL;

	ret = ghci_bo_scanout_addr(gdev, to_ghci_bo(obj), &pa);
	if (ret)
		return -EINVAL;

	memset(&req, 0, sizeof(req));
	req.base = pa;
	req.size = obj->size;
	req.pa_bits = gdev->pa_bits;
	req.offset = fb->offsets[0];
	req.pitch = fb->pitches[0];
	req.cpp = fmt->cpp;
	req.x = (u32)(new_state->src.x1 >> 16);
	req.y = (u32)(new_state->src.y1 >> 16);
	req.width = (u32)(drm_rect_width(&new_state->src) >> 16);
	req.height = (u32)(drm_rect_height(&new_state->src) >> 16);

	ret = ghci_scan_check(&req, &start);
	if (ret)
		return ret;

	sref = ghci_scan_ref_new(gdev, obj);
	if (!sref)
		return -ENOMEM;

	sref->img.pa = start;
	sref->img.stride = fb->pitches[0];
	sref->img.format = fmt->ghci_fmt;

	ghci_scan_ref_put(pstate->scan_ref);
	pstate->scan_ref = sref;
	return 0;
}

/* Primary updates are applied atomically in crtc->atomic_flush. */
static void ghci_primary_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_state *state)
{
	(void)plane;
	(void)state;
}

static const struct drm_plane_helper_funcs ghci_primary_helper_funcs = {
	.prepare_fb = ghci_primary_prepare_fb,
	.atomic_check = ghci_primary_atomic_check,
	.atomic_update = ghci_primary_atomic_update,
};

/* ---- Cursor plane ---- */

/* Validates 64x64 ARGB8888 hardware cursor bounds, pitch, and protection. */
static int ghci_cursor_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state;
	struct drm_crtc_state *crtc_state;
	struct ghci_device *gdev;
	struct drm_framebuffer *fb;
	struct drm_gem_object *obj;
	struct ghci_bo *bo;
	struct ghci_scan_req req;
	u64 pa;
	u64 start;
	u32 prot_maps;
	int ret;

	new_state = drm_atomic_get_new_plane_state(state, plane);
	gdev = to_ghci(plane->dev);

	if (!new_state->crtc || !new_state->fb)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (!crtc_state)
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret)
		return ret;

	if (new_state->crtc_x < S16_MIN || new_state->crtc_x > S16_MAX ||
	    new_state->crtc_y < S16_MIN || new_state->crtc_y > S16_MAX)
		return -EINVAL;

	fb = new_state->fb;
	if (fb->format->format != DRM_FORMAT_ARGB8888 ||
	    fb->pitches[0] != GHCI_CURSOR_PITCH)
		return -EINVAL;

	if (new_state->crtc_w != GHCI_CURSOR_SIZE ||
	    new_state->crtc_h != GHCI_CURSOR_SIZE ||
	    (new_state->src_w >> 16) != GHCI_CURSOR_SIZE ||
	    (new_state->src_h >> 16) != GHCI_CURSOR_SIZE ||
	    new_state->src_x != 0 || new_state->src_y != 0)
		return -EINVAL;

	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return -EINVAL;
	bo = to_ghci_bo(obj);

	mutex_lock(&bo->lock);
	prot_maps = bo->prot_maps;
	mutex_unlock(&bo->lock);
	if (prot_maps != 0u &&
	    !(gdev->ext_cap_feature2 & GHCI_CAP2_DISP_PROTECTED))
		return -EINVAL;

	ret = ghci_bo_scanout_addr(gdev, bo, &pa);
	if (ret)
		return -EINVAL;

	memset(&req, 0, sizeof(req));
	req.base = pa;
	req.size = obj->size;
	req.pa_bits = gdev->pa_bits;
	req.offset = fb->offsets[0];
	req.pitch = GHCI_CURSOR_PITCH;
	req.cpp = 4u;
	req.width = GHCI_CURSOR_SIZE;
	req.height = GHCI_CURSOR_SIZE;

	return ghci_scan_check(&req, &start);
}

/*
 * Allocates a new cursor scanout reference only when the framebuffer changed;
 * position-only updates inherit the duplicated reference from plane->state.
 */
static int ghci_cursor_prepare_fb(struct drm_plane *plane,
				  struct drm_plane_state *new_state)
{
	struct ghci_plane_state *new_ps;
	struct drm_framebuffer *old_fb;
	struct ghci_device *gdev;
	struct drm_framebuffer *fb;
	struct drm_gem_object *obj;
	struct ghci_scan_ref *sref;
	struct ghci_scan_req req;
	u64 pa;
	u64 start;
	int ret;

	new_ps = to_ghci_plane_state(new_state);
	gdev = to_ghci(plane->dev);

	if (!new_state->fb) {
		ghci_scan_ref_put(new_ps->scan_ref);
		new_ps->scan_ref = NULL;
		return 0;
	}

	ret = drm_gem_plane_helper_prepare_fb(plane, new_state);
	if (ret)
		return ret;

	old_fb = plane->state ? plane->state->fb : NULL;
	if (new_state->fb == old_fb && new_ps->scan_ref != NULL)
		return 0;

	fb = new_state->fb;
	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return -EINVAL;

	ret = ghci_bo_scanout_addr(gdev, to_ghci_bo(obj), &pa);
	if (ret)
		return -EINVAL;

	memset(&req, 0, sizeof(req));
	req.base = pa;
	req.size = obj->size;
	req.pa_bits = gdev->pa_bits;
	req.offset = fb->offsets[0];
	req.pitch = GHCI_CURSOR_PITCH;
	req.cpp = 4u;
	req.width = GHCI_CURSOR_SIZE;
	req.height = GHCI_CURSOR_SIZE;

	ret = ghci_scan_check(&req, &start);
	if (ret)
		return ret;

	sref = ghci_scan_ref_new(gdev, obj);
	if (!sref)
		return -ENOMEM;

	/* Cursor flip packets carry stride 0 and format 0. */
	sref->img.pa = start;
	sref->img.stride = 0u;
	sref->img.format = 0u;

	ghci_scan_ref_put(new_ps->scan_ref);
	new_ps->scan_ref = sref;
	return 0;
}

/* Cursor updates in normal atomic commits are applied in crtc->atomic_flush. */
static void ghci_cursor_atomic_update(struct drm_plane *plane,
				      struct drm_atomic_state *state)
{
	(void)plane;
	(void)state;
}

/*
 * Legacy cursor ioctls bypass fence waiting via async commit; reject whenever
 * a WRITE fence is still unsignaled so DRM falls back to a regular commit.
 */
static int ghci_cursor_atomic_async_check(struct drm_plane *plane,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 15, 0)
					  struct drm_atomic_state *state,
					  bool flip)
#else
					  struct drm_atomic_state *state)
#endif
{
	struct drm_plane_state *new_state;
	struct drm_gem_object *obj;

	new_state = drm_atomic_get_new_plane_state(state, plane);
	if (!new_state || !new_state->crtc || !new_state->fb ||
	    !plane->state || plane->state->crtc != new_state->crtc)
		return -EINVAL;

	if (new_state->crtc_x < S16_MIN || new_state->crtc_x > S16_MAX ||
	    new_state->crtc_y < S16_MIN || new_state->crtc_y > S16_MAX)
		return -EINVAL;

	if (new_state->fb->format->format != DRM_FORMAT_ARGB8888 ||
	    new_state->fb->pitches[0] != GHCI_CURSOR_PITCH ||
	    new_state->crtc_w != GHCI_CURSOR_SIZE ||
	    new_state->crtc_h != GHCI_CURSOR_SIZE ||
	    (new_state->src_w >> 16) != GHCI_CURSOR_SIZE ||
	    (new_state->src_h >> 16) != GHCI_CURSOR_SIZE ||
	    new_state->src_x != 0 || new_state->src_y != 0)
		return -EINVAL;

	if (new_state->fence)
		return -EBUSY;

	obj = drm_gem_fb_get_obj(new_state->fb, 0);
	if (!obj)
		return -EINVAL;

	if (!dma_resv_test_signaled(obj->resv, DMA_RESV_USAGE_WRITE))
		return -EBUSY;

	return 0;
}

/*
 * Applies a legacy cursor move or image change in-place, swapping fb and
 * scan_ref with new_state so the helper cleans up the replaced references.
 */
static void ghci_cursor_atomic_async_update(struct drm_plane *plane,
					    struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state;
	struct ghci_plane_state *cur_ps;
	struct ghci_plane_state *new_ps;
	struct ghci_plane *gplane;
	struct ghci_want want;
	bool fb_changed;
	u32 change;

	new_state = drm_atomic_get_new_plane_state(state, plane);
	cur_ps = to_ghci_plane_state(plane->state);
	new_ps = to_ghci_plane_state(new_state);
	gplane = to_ghci_plane(plane);

	fb_changed = (plane->state->fb != new_state->fb);

	swap(plane->state->fb, new_state->fb);
	swap(cur_ps->scan_ref, new_ps->scan_ref);

	plane->state->crtc_x = new_state->crtc_x;
	plane->state->crtc_y = new_state->crtc_y;
	plane->state->crtc_w = new_state->crtc_w;
	plane->state->crtc_h = new_state->crtc_h;
	plane->state->src_x = new_state->src_x;
	plane->state->src_y = new_state->src_y;
	plane->state->src_w = new_state->src_w;
	plane->state->src_h = new_state->src_h;
	plane->state->src = new_state->src;
	plane->state->dst = new_state->dst;
	plane->state->visible = new_state->visible;

	memset(&want, 0, sizeof(want));
	want.x = (s16)plane->state->crtc_x;
	want.y = (s16)plane->state->crtc_y;
	want.show = (plane->state->fb != NULL);
	change = GHCI_CH_POS;

	if (fb_changed) {
		change |= GHCI_CH_CURS;
		if (plane->state->fb && cur_ps->scan_ref) {
			ghci_scan_ref_get(cur_ps->scan_ref);
			want.img[GHCI_PL_CURS] = cur_ps->scan_ref->img;
		}
	}

	(void)ghci_dc_update(gplane->dc, &want, change, NULL);
}

static const struct drm_plane_helper_funcs ghci_cursor_helper_funcs = {
	.prepare_fb = ghci_cursor_prepare_fb,
	.atomic_check = ghci_cursor_atomic_check,
	.atomic_update = ghci_cursor_atomic_update,
	.atomic_async_check = ghci_cursor_atomic_async_check,
	.atomic_async_update = ghci_cursor_atomic_async_update,
};

/* ---- CRTC ---- */

static enum drm_mode_status
ghci_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	struct ghci_output *out;

	out = crtc_to_output(crtc);
	return ghci_validate_drm_mode(out, mode, NULL);
}

static int ghci_crtc_atomic_check(struct drm_crtc *crtc,
				  struct drm_atomic_state *state)
{
	struct drm_crtc_state *crtc_state;
	struct ghci_output *out;
	enum drm_mode_status status;
	int ret;

	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	out = crtc_to_output(crtc);

	if (!crtc_state->enable || !crtc_state->active)
		return 0;

	ret = drm_atomic_helper_check_crtc_primary_plane(crtc_state);
	if (ret)
		return ret;

	status = ghci_validate_drm_mode(out, &crtc_state->mode,
					&crtc_state->adjusted_mode);
	if (status != MODE_OK)
		return -EINVAL;

	return 0;
}

static void ghci_crtc_atomic_flush(struct drm_crtc *crtc,
				   struct drm_atomic_state *state)
{
	struct drm_crtc_state *new_crtc_state;
	struct drm_plane_state *prim_state;
	struct drm_pending_vblank_event *event;
	struct ghci_output *out;
	struct ghci_want want;
	u32 change;
	bool taken;
	int vbl_ret;

	new_crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	if (!new_crtc_state || drm_atomic_crtc_needs_modeset(new_crtc_state))
		return;

	out = crtc_to_output(crtc);
	memset(&want, 0, sizeof(want));
	change = 0u;

	prim_state = drm_atomic_get_new_plane_state(state, crtc->primary);
	if (prim_state) {
		struct ghci_plane_state *ps;

		ps = to_ghci_plane_state(prim_state);
		if (prim_state->visible && ps->scan_ref) {
			ghci_scan_ref_get(ps->scan_ref);
			want.img[GHCI_PL_PRIM] = ps->scan_ref->img;
		}
		change |= GHCI_CH_PRIM;
	}

	if (crtc->cursor) {
		struct drm_plane_state *old_curs;
		struct drm_plane_state *new_curs;

		old_curs = drm_atomic_get_old_plane_state(state, crtc->cursor);
		new_curs = drm_atomic_get_new_plane_state(state, crtc->cursor);
		if (new_curs) {
			struct ghci_plane_state *cps;
			bool fb_changed;
			bool pos_changed;

			cps = to_ghci_plane_state(new_curs);
			fb_changed = !old_curs ||
				     (old_curs->fb != new_curs->fb) ||
				     (to_ghci_plane_state(old_curs)->scan_ref !=
				      cps->scan_ref);
			pos_changed = !old_curs ||
				      (old_curs->crtc_x != new_curs->crtc_x) ||
				      (old_curs->crtc_y != new_curs->crtc_y);

			if (fb_changed) {
				change |= GHCI_CH_CURS;
				if (new_curs->fb && cps->scan_ref) {
					ghci_scan_ref_get(cps->scan_ref);
					want.img[GHCI_PL_CURS] =
						cps->scan_ref->img;
				}
			}
			if (pos_changed || (fb_changed && new_curs->fb)) {
				change |= GHCI_CH_POS;
				want.x = (s16)new_curs->crtc_x;
				want.y = (s16)new_curs->crtc_y;
				want.show = (new_curs->fb != NULL);
			}
		}
	}

	event = new_crtc_state->event;
	new_crtc_state->event = NULL;

	if (!event) {
		if (change != 0u)
			(void)ghci_dc_update(out->dc, &want, change, NULL);
		return;
	}

	/* Acquire vblank ref before ghci_dc_update so enable_vblank never nests in dc->lock. */
	vbl_ret = drm_crtc_vblank_get(crtc);
	if (vbl_ret != 0) {
		unsigned long flags;

		if (change != 0u)
			(void)ghci_dc_update(out->dc, &want, change, NULL);

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		return;
	}

	taken = false;
	if (change != 0u)
		taken = ghci_dc_update(out->dc, &want, change, event);

	if (!taken) {
		unsigned long flags;

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_arm_vblank_event(crtc, event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static void ghci_crtc_atomic_enable(struct drm_crtc *crtc,
				    struct drm_atomic_state *state)
{
	struct drm_crtc_state *new_crtc_state;
	struct drm_pending_vblank_event *event;
	struct ghci_output *out;
	struct ghci_plane_state *ps;
	struct ghci_want want;
	int ret;

	new_crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	out = crtc_to_output(crtc);

	memset(&want, 0, sizeof(want));
	want.on = true;
	if (ghci_drm_mode_to_desc(&new_crtc_state->adjusted_mode, &want.mode)) {
		want.need_scdc =
			want.mode.pixel_clock_khz > GHCI_HDMI_TMDS_SCRAMBLE_KHZ;
		if (crtc->primary && crtc->primary->state) {
			ps = to_ghci_plane_state(crtc->primary->state);
			if (crtc->primary->state->visible && ps->scan_ref) {
				ghci_scan_ref_get(ps->scan_ref);
				want.img[GHCI_PL_PRIM] = ps->scan_ref->img;
			}
		}
		if (crtc->cursor && crtc->cursor->state) {
			ps = to_ghci_plane_state(crtc->cursor->state);
			want.x = (s16)crtc->cursor->state->crtc_x;
			want.y = (s16)crtc->cursor->state->crtc_y;
			want.show = (crtc->cursor->state->fb != NULL &&
				     ps->scan_ref != NULL);
			if (want.show) {
				ghci_scan_ref_get(ps->scan_ref);
				want.img[GHCI_PL_CURS] = ps->scan_ref->img;
			}
		}

		ret = ghci_dc_prog_begin(out->dc, &want);
		if (ret == 0) {
			for (;;) {
				u64 epoch;

				ret = ghci_dc_prepare(out->dc, &epoch);
				if (ret == 0 &&
				    (want.need_scdc || out->dc->scdc_on)) {
					bool scdc_ok;

					scdc_ok = ghci_scdc_setup(&out->connector,
								  want.need_scdc);
					if (want.need_scdc)
						out->dc->scdc_on = true;
					else if (scdc_ok)
						out->dc->scdc_on = false;
				}
				if (ret == 0)
					ret = ghci_dc_enable(out->dc, epoch);
				if (ret != -EAGAIN)
					break;
			}
			ghci_dc_prog_end(out->dc);
		}
	}

	/* Enable vblank and arm the modeset event even if hardware enable failed. */
	drm_crtc_vblank_on(crtc);

	event = new_crtc_state->event;
	new_crtc_state->event = NULL;
	if (event) {
		unsigned long flags;

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		if (drm_crtc_vblank_get(crtc) == 0)
			drm_crtc_arm_vblank_event(crtc, event);
		else
			drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

/* Never guard disable with drm_dev_enter: remove() calls this after unplug. */
static void ghci_crtc_atomic_disable(struct drm_crtc *crtc,
				     struct drm_atomic_state *state)
{
	struct drm_crtc_state *new_crtc_state;
	struct drm_pending_vblank_event *event;
	struct ghci_output *out;

	new_crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	out = crtc_to_output(crtc);

	drm_crtc_vblank_off(crtc);
	(void)ghci_dc_disable(out->dc);

	if (new_crtc_state && new_crtc_state->event) {
		unsigned long flags;

		event = new_crtc_state->event;
		new_crtc_state->event = NULL;
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static int ghci_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct ghci_output *out;

	out = crtc_to_output(crtc);
	ghci_dc_vblank_enable(out->dc, true);
	return 0;
}

static void ghci_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct ghci_output *out;

	out = crtc_to_output(crtc);
	ghci_dc_vblank_enable(out->dc, false);
}

static u32 ghci_crtc_get_vblank_counter(struct drm_crtc *crtc)
{
	struct ghci_output *out;

	out = crtc_to_output(crtc);
	return ghci_dc_vblank_count(out->dc);
}

static bool ghci_crtc_get_vblank_timestamp(struct drm_crtc *crtc,
					   int *max_error,
					   ktime_t *vblank_time,
					   bool in_vblank_irq)
{
	struct ghci_output *out;

	(void)in_vblank_irq;
	out = crtc_to_output(crtc);
	*max_error = 0;
	return ghci_dc_vblank_time(out->dc, vblank_time);
}

static const struct drm_crtc_funcs ghci_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = ghci_crtc_enable_vblank,
	.disable_vblank = ghci_crtc_disable_vblank,
	.get_vblank_counter = ghci_crtc_get_vblank_counter,
	.get_vblank_timestamp = ghci_crtc_get_vblank_timestamp,
};

static const struct drm_crtc_helper_funcs ghci_crtc_helper_funcs = {
	.mode_valid = ghci_crtc_mode_valid,
	.atomic_check = ghci_crtc_atomic_check,
	.atomic_flush = ghci_crtc_atomic_flush,
	.atomic_enable = ghci_crtc_atomic_enable,
	.atomic_disable = ghci_crtc_atomic_disable,
};

/* ---- Connector ---- */

/* Returns true if the display controller is currently active or wanted on. */
static bool ghci_dc_is_active(struct ghci_dc *dc)
{
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&dc->lock, flags);
	active = dc->o.want.on || (dc->o.taken_over && dc->o.hw == GHCI_HW_ON);
	spin_unlock_irqrestore(&dc->lock, flags);
	return active;
}

/* Clears cached EDID state when a connector disconnects. */
static void ghci_connector_drop_edid(struct ghci_output *out, bool has_i2c)
{
	unsigned long flags;

	if (out->cached_edid) {
		drm_edid_free(out->cached_edid);
		out->cached_edid = NULL;
	}
	if (has_i2c)
		drm_edid_connector_update(&out->connector, NULL);

	spin_lock_irqsave(&out->dc->lock, flags);
	out->dc->edid_stale = true;
	spin_unlock_irqrestore(&out->dc->lock, flags);
}

static int ghci_connector_detect_ctx(struct drm_connector *connector,
				     struct drm_modeset_acquire_ctx *ctx,
				     bool force)
{
	struct ghci_output *out;
	enum drm_connector_status status;
	u32 pclk_info;
	bool has_sense;
	bool has_i2c;
	int idx;

	(void)ctx;
	(void)force;
	out = connector_to_output(connector);
	if (!drm_dev_enter(&out->gdev->drm, &idx))
		return connector_status_disconnected;

	if (!READ_ONCE(out->gdev->has_display)) {
		drm_dev_exit(idx);
		return connector_status_disconnected;
	}

	pclk_info = ghci_caps_word(out->gdev, GHCI_CAP_WORD_DISP_PCLK_INFO);
	has_sense = (pclk_info & GHCI_DISP_INFO_HAS_SENSE) != 0u;
	has_i2c = (pclk_info & GHCI_DISP_INFO_HAS_I2C) != 0u && out->ddc != NULL;

	if (!has_sense && !has_i2c) {
		out->last_status = connector_status_connected;
		status = connector_status_connected;
		goto out_exit;
	}

	if (has_sense) {
		GhciDisplayState st;
		unsigned long flags;
		bool connected;

		if (ghci_dc_query_state(out->dc, &st, GHCI_WHY_LOOK) == 0) {
			connected = (st.state_flags &
				     GHCI_DISP_STATE_CONNECTED) != 0u;
			spin_lock_irqsave(&out->dc->lock, flags);
			out->dc->connected = connected;
			spin_unlock_irqrestore(&out->dc->lock, flags);
		} else {
			spin_lock_irqsave(&out->dc->lock, flags);
			connected = out->dc->connected;
			spin_unlock_irqrestore(&out->dc->lock, flags);
		}

		if (!connected) {
			ghci_connector_drop_edid(out, has_i2c);
			out->last_status = connector_status_disconnected;
			status = connector_status_disconnected;
			goto out_exit;
		}
		out->last_status = connector_status_connected;
		status = connector_status_connected;
		goto out_exit;
	}

	/* No sense bit, I2C present: avoid DDC while active unless stale. */
	{
		unsigned long flags;
		bool stale;
		bool active;

		active = ghci_dc_is_active(out->dc);
		spin_lock_irqsave(&out->dc->lock, flags);
		stale = out->dc->edid_stale;
		spin_unlock_irqrestore(&out->dc->lock, flags);

		if (active && !stale &&
		    out->last_status != connector_status_unknown) {
			status = out->last_status;
			goto out_exit;
		}

		if (drm_probe_ddc(out->ddc)) {
			out->last_status = connector_status_connected;
			status = connector_status_connected;
			goto out_exit;
		}

		ghci_connector_drop_edid(out, true);
		out->last_status = connector_status_disconnected;
		status = connector_status_disconnected;
	}

out_exit:
	drm_dev_exit(idx);
	return status;
}

/*
 * Selects the fixed mode matching the EDID's preferred mode (size and refresh
 * within 1%), cleaning up the temporary EDID probed modes afterwards.
 */
static int ghci_find_fixed_pref_from_edid(struct drm_connector *connector,
					  struct ghci_dc *dc)
{
	struct list_head *prev_tail;
	struct list_head *pos;
	struct list_head *tmp;
	int pref_idx;

	pref_idx = -1;
	prev_tail = connector->probed_modes.prev;
	(void)drm_edid_connector_add_modes(connector);

	for (pos = prev_tail->next, tmp = pos->next;
	     pos != &connector->probed_modes;
	     pos = tmp, tmp = pos->next) {
		struct drm_display_mode *m;

		m = list_entry(pos, struct drm_display_mode, head);
		if (pref_idx < 0 && (m->type & DRM_MODE_TYPE_PREFERRED)) {
			GhciDisplayModeDesc pref_desc;

			if (ghci_drm_mode_to_desc(m, &pref_desc))
				pref_idx = ghci_mode_match_fixed(dc->fixed,
								 dc->num_fixed,
								 &pref_desc);
		}
		list_del(&m->head);
		drm_mode_destroy(connector->dev, m);
	}

	return pref_idx >= 0 ? pref_idx : 0;
}

static int ghci_connector_get_modes(struct drm_connector *connector)
{
	struct ghci_output *out;
	struct ghci_disp_caps caps;
	bool has_i2c;
	int count;
	u32 i;

	out = connector_to_output(connector);
	ghci_read_disp_caps(out->gdev, &caps);
	has_i2c = (caps.pclk_info & GHCI_DISP_INFO_HAS_I2C) != 0u &&
		  out->ddc != NULL;

	if (has_i2c) {
		unsigned long flags;
		bool stale;
		bool active;

		active = ghci_dc_is_active(out->dc);
		spin_lock_irqsave(&out->dc->lock, flags);
		stale = out->dc->edid_stale;
		spin_unlock_irqrestore(&out->dc->lock, flags);

		/* Never touch DDC while active unless EDID was marked stale. */
		if (stale || (!out->cached_edid && !active)) {
			const struct drm_edid *edid;

			edid = drm_edid_read_ddc(connector, out->ddc);
			drm_edid_free(out->cached_edid);
			out->cached_edid = edid;
			drm_edid_connector_update(connector, edid);
			if (edid) {
				spin_lock_irqsave(&out->dc->lock, flags);
				out->dc->edid_stale = false;
				spin_unlock_irqrestore(&out->dc->lock, flags);
			}
		} else {
			drm_edid_connector_update(connector, out->cached_edid);
		}
	}

	if (!(caps.pclk_info & GHCI_DISP_INFO_ARBITRARY_PCLK)) {
		int pref_idx;

		pref_idx = out->cached_edid ?
			   ghci_find_fixed_pref_from_edid(connector, out->dc) :
			   0;
		count = 0;
		for (i = 0; i < out->dc->num_fixed; i++) {
			struct drm_display_mode *mode;

			mode = drm_mode_create(connector->dev);
			if (!mode)
				break;
			ghci_desc_to_drm_mode(&out->dc->fixed[i], mode);
			if ((int)i == pref_idx)
				mode->type |= DRM_MODE_TYPE_PREFERRED;
			drm_mode_probed_add(connector, mode);
			count++;
		}
		return count;
	}

	if (out->cached_edid) {
		count = drm_edid_connector_add_modes(connector);
		if (count > 0)
			return count;
	}

	{
		u32 max_w;
		u32 max_h;

		max_w = GHCI_DISP_LIMIT_ACTIVE(caps.limits_h);
		max_h = GHCI_DISP_LIMIT_ACTIVE(caps.limits_v);
		if (max_w == 0u)
			max_w = 1920u;
		if (max_h == 0u)
			max_h = 1080u;
		count = drm_add_modes_noedid(connector, (int)max_w, (int)max_h);
		drm_set_preferred_mode(connector,
				       (int)min_t(u32, max_w, 1024u),
				       (int)min_t(u32, max_h, 768u));
		return count;
	}
}

static enum drm_mode_status
ghci_connector_mode_valid(struct drm_connector *connector,
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 15, 0)
			  const struct drm_display_mode *mode)
#else
			  struct drm_display_mode *mode)
#endif
{
	struct ghci_output *out;

	out = connector_to_output(connector);
	return ghci_validate_drm_mode(out, mode, NULL);
}

/*
 * Debounced hotplug handler (the sole path that updates link_status).
 * Emits an explicit hotplug uevent when link_bad was set even if the
 * connector status did not change across a brief unplug/replug.
 */
void ghci_kms_hpd_work(struct ghci_dc *dc)
{
	struct drm_connector *connector;
	enum drm_connector_status old_status;
	enum drm_connector_status new_status;
	unsigned long flags;
	bool bad;
	bool changed;
	int idx;

	if (!dc || !dc->gdev || !dc->connector)
		return;

	connector = dc->connector;
	if (!drm_dev_enter(&dc->gdev->drm, &idx))
		return;

	spin_lock_irqsave(&dc->lock, flags);
	bad = dc->link_bad;
	dc->link_bad = false;
	spin_unlock_irqrestore(&dc->lock, flags);

	mutex_lock(&connector->dev->mode_config.mutex);
	old_status = connector->status;
	mutex_unlock(&connector->dev->mode_config.mutex);

	if (bad)
		drm_connector_set_link_status_property(connector,
						       DRM_LINK_STATUS_BAD);

	/* An output without a sense line has no hotplug to look for. */
	changed = (connector->polled & DRM_CONNECTOR_POLL_HPD) &&
		  drm_connector_helper_hpd_irq_event(connector);

	mutex_lock(&connector->dev->mode_config.mutex);
	new_status = connector->status;
	mutex_unlock(&connector->dev->mode_config.mutex);

	if (!bad &&
	    old_status == connector_status_disconnected &&
	    new_status == connector_status_connected) {
		drm_connector_set_link_status_property(connector,
						       DRM_LINK_STATUS_BAD);
		drm_kms_helper_connector_hotplug_event(connector);
	} else if (bad && !changed) {
		drm_kms_helper_connector_hotplug_event(connector);
	}

	drm_dev_exit(idx);
}

static const struct drm_connector_funcs ghci_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_connector_helper_funcs ghci_connector_helper_funcs = {
	.detect_ctx = ghci_connector_detect_ctx,
	.get_modes = ghci_connector_get_modes,
	.mode_valid = ghci_connector_mode_valid,
};

/* ---- Mode config and commit_tail ---- */

static void ghci_commit_tail(struct drm_atomic_state *old_state)
{
	struct drm_device *dev;

	dev = old_state->dev;

	drm_atomic_helper_commit_modeset_disables(dev, old_state);
	drm_atomic_helper_commit_planes(dev, old_state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_commit_modeset_enables(dev, old_state);
	drm_atomic_helper_fake_vblank(old_state);
	drm_atomic_helper_commit_hw_done(old_state);
	drm_atomic_helper_wait_for_flip_done(dev, old_state);
	drm_atomic_helper_cleanup_planes(dev, old_state);
}

static const struct drm_mode_config_funcs ghci_mode_config_funcs = {
	.fb_create = ghci_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs ghci_mode_config_helper_funcs = {
	.atomic_commit_tail = ghci_commit_tail,
};

/* Frees cached EDID when a DRM output is released. */
static void ghci_output_release_edid(struct drm_device *drm, void *res)
{
	struct ghci_output *out;

	(void)drm;
	out = res;
	drm_edid_free(out->cached_edid);
	out->cached_edid = NULL;
}

/* Initializes DRM atomic KMS objects for every display controller. */
int ghci_kms_init(struct ghci_device *gdev)
{
	struct drm_device *drm;
	u32 formats[ARRAY_SIZE(ghci_scanout_fmts)];
	u32 pclk_info;
	bool has_sense;
	bool has_i2c;
	bool has_cursor;
	unsigned int nfmt;
	size_t f;
	u32 i;
	int ret;

	if (!gdev->has_display || !gdev->dcs || gdev->display_count == 0u)
		return 0;

	drm = &gdev->drm;
	pclk_info = ghci_caps_word(gdev, GHCI_CAP_WORD_DISP_PCLK_INFO);
	has_sense = (pclk_info & GHCI_DISP_INFO_HAS_SENSE) != 0u;
	has_i2c = (pclk_info & GHCI_DISP_INFO_HAS_I2C) != 0u;
	has_cursor = (pclk_info & GHCI_DISP_INFO_HAS_CURSOR) != 0u;

	nfmt = 0;
	for (f = 0; f < ARRAY_SIZE(ghci_scanout_fmts); f++) {
		u32 feat;

		feat = ghci_caps_word(gdev, GHCI_CAP_WORD_FMT_BASE +
					    ghci_scanout_fmts[f].ghci_fmt);
		if (feat & GHCI_FMT_FEAT_SCANOUT)
			formats[nfmt++] = ghci_scanout_fmts[f].fourcc;
	}
	if (nfmt == 0u) {
		drm_warn(drm, "no scanout pixel formats supported; disabling KMS\n");
		return -ENODEV;
	}

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 1;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_width = 16384;
	drm->mode_config.max_height = 16384;
	drm->mode_config.cursor_width = GHCI_CURSOR_SIZE;
	drm->mode_config.cursor_height = GHCI_CURSOR_SIZE;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.async_page_flip = false;
	drm->mode_config.funcs = &ghci_mode_config_funcs;
	drm->mode_config.helper_private = &ghci_mode_config_helper_funcs;

	for (i = 0; i < gdev->display_count; i++) {
		struct ghci_dc *dc;
		struct ghci_output *out;
		struct ghci_plane *primary;
		struct ghci_plane *cursor;

		dc = &gdev->dcs[i];
		out = drmm_kzalloc(drm, sizeof(*out), GFP_KERNEL);
		if (!out)
			return -ENOMEM;

		out->dc = dc;
		out->gdev = gdev;
		out->last_status = connector_status_unknown;

		ret = drmm_add_action_or_reset(drm, ghci_output_release_edid, out);
		if (ret)
			return ret;

		if (has_i2c) {
			out->ddc = ghci_ddc_init(dc);
			if (IS_ERR(out->ddc))
				return PTR_ERR(out->ddc);
		}

		primary = drmm_universal_plane_alloc(drm, struct ghci_plane,
						     base, 0, &ghci_plane_funcs,
						     formats, nfmt,
						     ghci_linear_modifiers,
						     DRM_PLANE_TYPE_PRIMARY,
						     "primary-%u", i);
		if (IS_ERR(primary))
			return PTR_ERR(primary);
		primary->dc = dc;
		drm_plane_helper_add(&primary->base, &ghci_primary_helper_funcs);

		cursor = NULL;
		if (has_cursor) {
			cursor = drmm_universal_plane_alloc(drm,
							    struct ghci_plane,
							    base, 0,
							    &ghci_plane_funcs,
							    ghci_cursor_formats,
							    ARRAY_SIZE(ghci_cursor_formats),
							    ghci_linear_modifiers,
							    DRM_PLANE_TYPE_CURSOR,
							    "cursor-%u", i);
			if (IS_ERR(cursor))
				return PTR_ERR(cursor);
			cursor->dc = dc;
			drm_plane_helper_add(&cursor->base,
					     &ghci_cursor_helper_funcs);
		}

		ret = drmm_crtc_init_with_planes(drm, &out->crtc,
						 &primary->base,
						 cursor ? &cursor->base : NULL,
						 &ghci_crtc_funcs,
						 "crtc-%u", i);
		if (ret)
			return ret;
		drm_crtc_helper_add(&out->crtc, &ghci_crtc_helper_funcs);

		out->encoder.possible_crtcs = drm_crtc_mask(&out->crtc);
		ret = drmm_encoder_init(drm, &out->encoder, NULL,
					DRM_MODE_ENCODER_TMDS, "tmds-%u", i);
		if (ret)
			return ret;

		ret = drmm_connector_init(drm, &out->connector,
					  &ghci_connector_funcs,
					  DRM_MODE_CONNECTOR_HDMIA, out->ddc);
		if (ret)
			return ret;
		drm_connector_helper_add(&out->connector,
					 &ghci_connector_helper_funcs);

		if (has_sense)
			out->connector.polled = DRM_CONNECTOR_POLL_HPD;
		else if (has_i2c)
			out->connector.polled = DRM_CONNECTOR_POLL_CONNECT;
		else
			out->connector.polled = 0;

		ret = drm_connector_attach_encoder(&out->connector,
						   &out->encoder);
		if (ret)
			return ret;

		dc->crtc = &out->crtc;
		dc->connector = &out->connector;
	}

	drm->max_vblank_count = 0xffffffffu;
	ret = drm_vblank_init(drm, gdev->display_count);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	if (has_sense || has_i2c) {
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 16, 0)
		drmm_kms_helper_poll_init(drm);
#else
		ret = drmm_kms_helper_poll_init(drm);
		if (ret)
			return ret;
#endif
	}

	return 0;
}

/* ---- Debugfs ---- */

static const char *ghci_hw_st_name(enum ghci_hw_st st)
{
	switch (st) {
	case GHCI_HW_ON:
		return "ON";
	case GHCI_HW_HELD:
		return "HELD";
	case GHCI_HW_CLEAR:
		return "CLEAR";
	}
	return "?";
}

static const char *ghci_life_name(enum ghci_life life)
{
	switch (life) {
	case GHCI_LIFE_RUN:
		return "RUN";
	case GHCI_LIFE_SUSPENDED:
		return "SUSPENDED";
	case GHCI_LIFE_DEAD:
		return "DEAD";
	}
	return "?";
}

static const char *ghci_slot_st_name(enum ghci_slot_st st)
{
	switch (st) {
	case GHCI_SLOT_FREE:
		return "FREE";
	case GHCI_SLOT_BUSY:
		return "BUSY";
	case GHCI_SLOT_DONE:
		return "DONE";
	case GHCI_SLOT_TIMEDOUT:
		return "TIMEDOUT";
	}
	return "?";
}

static const char *ghci_pl_st_name(enum ghci_pl_st st)
{
	switch (st) {
	case GHCI_PL_IDLE:
		return "IDLE";
	case GHCI_PL_QUEUED:
		return "QUEUED";
	case GHCI_PL_DECODED:
		return "DECODED";
	case GHCI_PL_PROBE:
		return "PROBE";
	}
	return "?";
}

static int ghci_display_debugfs_show(struct seq_file *m, void *unused)
{
	struct ghci_device *gdev;
	int idx;
	u32 i;

	(void)unused;
	gdev = m->private;
	if (!READ_ONCE(gdev->has_display) || !gdev->dcs) {
		seq_puts(m, "display: none\n");
		return 0;
	}

	if (!drm_dev_enter(&gdev->drm, &idx))
		return -ENODEV;

	for (i = 0; i < gdev->display_count; i++) {
		struct ghci_dc *dc;
		struct ghci_dc_stats stats;
		GhciDisplayState hw_state;
		enum ghci_hw_st hw;
		enum ghci_life life;
		enum ghci_slot_st s0;
		enum ghci_slot_st s1;
		enum ghci_pl_st p0;
		enum ghci_pl_st p1;
		unsigned long flags;
		bool wedged;
		bool dark;
		bool in_reset;
		bool programming;
		bool taken_over;
		bool want_on;
		bool connected;
		bool link_bad;
		bool edid_stale;
		bool scdc_on;
		u32 vbl_count;
		u64 ev_next;
		int qret;

		dc = &gdev->dcs[i];
		spin_lock_irqsave(&dc->lock, flags);
		hw = dc->o.hw;
		life = dc->o.life;
		wedged = dc->o.wedged;
		dark = dc->o.dark;
		in_reset = dc->o.in_reset;
		programming = dc->o.programming;
		taken_over = dc->o.taken_over;
		want_on = dc->o.want.on;
		vbl_count = dc->o.vbl_count;
		ev_next = dc->ev_next;
		connected = dc->connected;
		link_bad = dc->link_bad;
		edid_stale = dc->edid_stale;
		scdc_on = dc->scdc_on;
		s0 = dc->slot[0].st;
		s1 = dc->slot[1].st;
		p0 = dc->o.pl[0].st;
		p1 = dc->o.pl[1].st;
		stats = dc->stats;
		spin_unlock_irqrestore(&dc->lock, flags);

		seq_printf(m, "display %u:\n", dc->id);
		seq_printf(m,
			   "  state: hw=%s life=%s wedged=%d dark=%d in_reset=%d programming=%d taken_over=%d want_on=%d\n",
			   ghci_hw_st_name(hw), ghci_life_name(life),
			   wedged, dark, in_reset, programming,
			   taken_over, want_on);
		seq_printf(m,
			   "  link: connected=%d link_bad=%d edid_stale=%d scdc_on=%d\n",
			   connected, link_bad, edid_stale, scdc_on);
		seq_printf(m,
			   "  vblank: vbl_count=%u ev_next=%llu slots=%s,%s planes=%s,%s\n",
			   vbl_count, (unsigned long long)ev_next,
			   ghci_slot_st_name(s0), ghci_slot_st_name(s1),
			   ghci_pl_st_name(p0), ghci_pl_st_name(p1));

		/* Never issue QUERY_STATE on a wedged or non-running controller. */
		if (!wedged && life == GHCI_LIFE_RUN) {
			memset(&hw_state, 0, sizeof(hw_state));
			qret = ghci_dc_query_state(dc, &hw_state, GHCI_WHY_LOOK);
			if (qret == 0) {
				seq_printf(m,
					   "  hw_state: ok=1 flags=0x%08x frame_count=%u event_status=0x%08x active_mode=%ux%u@%ukHz\n",
					   hw_state.state_flags,
					   hw_state.frame_count,
					   hw_state.event_status,
					   hw_state.active_mode.hactive,
					   hw_state.active_mode.vactive,
					   hw_state.active_mode.pixel_clock_khz);
			} else {
				seq_printf(m, "  hw_state: ok=0 err=%d\n", qret);
			}
		} else {
			seq_puts(m, "  hw_state: ok=0 skipped\n");
		}

		seq_printf(m,
			   "  stats: flips=%llu refused=%llu reissued=%llu underflows=%llu event_skips=%llu event_errors=%llu hangs=%llu heals=%llu restore_exits=%llu stuck_slots=%u kept_images=%u\n",
			   (unsigned long long)stats.flips,
			   (unsigned long long)stats.refused,
			   (unsigned long long)stats.reissued,
			   (unsigned long long)stats.underflows,
			   (unsigned long long)stats.event_skips,
			   (unsigned long long)stats.event_errors,
			   (unsigned long long)stats.hangs,
			   (unsigned long long)stats.heals,
			   (unsigned long long)stats.restore_exits,
			   stats.stuck_slots, stats.kept_images);
	}

	drm_dev_exit(idx);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(ghci_display_debugfs);

void ghci_kms_debugfs_init(struct drm_minor *minor)
{
	struct ghci_device *gdev;

	gdev = to_ghci(minor->dev);
	if (!READ_ONCE(gdev->has_display) || !gdev->dcs)
		return;

	debugfs_create_file("ghci_display", 0444, minor->debugfs_root,
			    gdev, &ghci_display_debugfs_fops);
}
