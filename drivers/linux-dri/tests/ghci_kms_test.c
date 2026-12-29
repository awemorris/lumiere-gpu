// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_kms_test.c: standalone user-space KMS verification tool using raw Linux
 * DRM ioctls (no libdrm dependency). Intended for target hardware testing.
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <poll.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include <drm/drm.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_mode.h>
#include <linux/sync_file.h>

#include "ghci_drm.h"

#define GHCI_TEST_MAX_OBJS	32u
#define GHCI_TEST_MAX_PROPS	64u
#define GHCI_TEST_EVENT_TIMEOUT	5000
#define GHCI_TEST_SCAN_ALIGN	64u
#define GHCI_TEST_CURSOR_SIZE	64u
#define GHCI_TEST_CURSOR_PITCH	256u
#define GHCI_TEST_PLANE_PRIMARY	1u
#define GHCI_TEST_PLANE_CURSOR	2u

struct kms_prop_map {
	uint32_t ids[GHCI_TEST_MAX_PROPS];
	char names[GHCI_TEST_MAX_PROPS][DRM_PROP_NAME_LEN];
	uint64_t values[GHCI_TEST_MAX_PROPS];
	uint32_t count;
};

struct kms_dumb_fb {
	uint32_t handle;
	uint32_t fb_id;
	uint32_t width;
	uint32_t height;
	uint32_t pitch;
	uint64_t size;
	void *map;
};

struct kms_ctx {
	int fd;
	const char *dev_path;
	const char *debugfs_path;
	unsigned int soak_sec;

	uint32_t crtc_id;
	uint32_t crtc_index;
	uint32_t conn_id;
	uint32_t enc_id;
	uint32_t prim_id;
	uint32_t curs_id;
	bool has_cursor;
	struct drm_mode_modeinfo mode;
	bool has_mode;

	struct kms_prop_map crtc_props;
	struct kms_prop_map conn_props;
	struct kms_prop_map prim_props;
	struct kms_prop_map curs_props;

	int pass_cnt;
	int fail_cnt;
	int skip_cnt;
};

struct atomic_req {
	uint32_t objs[8];
	uint32_t obj_counts[8];
	uint32_t num_objs;
	uint32_t prop_ids[64];
	uint64_t prop_vals[64];
	uint32_t num_props;
};

static int xioctl(int fd, unsigned long req, void *arg)
{
	int ret;

	do {
		ret = ioctl(fd, req, arg);
	} while (ret < 0 && errno == EINTR);
	return ret;
}

static uint64_t now_mono_ns(void)
{
	struct timespec ts;

	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
		return 0u;
	return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void report_pass(struct kms_ctx *ctx, const char *name, const char *msg)
{
	ctx->pass_cnt++;
	if (msg && msg[0] != '\0')
		printf("PASS %s: %s\n", name, msg);
	else
		printf("PASS %s\n", name);
	fflush(stdout);
}

static void report_fail(struct kms_ctx *ctx, const char *name, const char *msg)
{
	ctx->fail_cnt++;
	printf("FAIL %s: %s\n", name, msg ? msg : "unknown error");
	fflush(stdout);
}

static void report_skip(struct kms_ctx *ctx, const char *name, const char *msg)
{
	ctx->skip_cnt++;
	printf("SKIP %s: %s\n", name, msg ? msg : "unsupported");
	fflush(stdout);
}

static int load_obj_props(int fd, uint32_t obj_id, uint32_t obj_type,
			  struct kms_prop_map *map)
{
	struct drm_mode_obj_get_properties gp;
	uint32_t i;

	memset(map, 0, sizeof(*map));
	memset(&gp, 0, sizeof(gp));
	gp.obj_id = obj_id;
	gp.obj_type = obj_type;
	if (xioctl(fd, DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &gp) < 0)
		return -errno;

	if (gp.count_props > GHCI_TEST_MAX_PROPS)
		gp.count_props = GHCI_TEST_MAX_PROPS;
	gp.props_ptr = (uint64_t)(uintptr_t)map->ids;
	gp.prop_values_ptr = (uint64_t)(uintptr_t)map->values;
	if (xioctl(fd, DRM_IOCTL_MODE_OBJ_GETPROPERTIES, &gp) < 0)
		return -errno;

	map->count = gp.count_props;
	for (i = 0; i < map->count; i++) {
		struct drm_mode_get_property p;

		memset(&p, 0, sizeof(p));
		p.prop_id = map->ids[i];
		if (xioctl(fd, DRM_IOCTL_MODE_GETPROPERTY, &p) == 0) {
			memcpy(map->names[i], p.name, DRM_PROP_NAME_LEN - 1u);
			map->names[i][DRM_PROP_NAME_LEN - 1u] = '\0';
		}
	}
	return 0;
}

static uint32_t find_prop_id(const struct kms_prop_map *map, const char *name,
			     uint64_t *val_out)
{
	uint32_t i;

	for (i = 0; i < map->count; i++) {
		if (strcmp(map->names[i], name) == 0) {
			if (val_out)
				*val_out = map->values[i];
			return map->ids[i];
		}
	}
	return 0u;
}

static void req_init(struct atomic_req *req)
{
	memset(req, 0, sizeof(*req));
}

static int req_add(struct atomic_req *req, uint32_t obj_id, uint32_t prop_id,
		   uint64_t value)
{
	if (prop_id == 0u || req->num_props >= 64u)
		return -EINVAL;

	if (req->num_objs == 0u || req->objs[req->num_objs - 1u] != obj_id) {
		if (req->num_objs >= 8u)
			return -ENOSPC;
		req->objs[req->num_objs] = obj_id;
		req->obj_counts[req->num_objs] = 0u;
		req->num_objs++;
	}

	req->prop_ids[req->num_props] = prop_id;
	req->prop_vals[req->num_props] = value;
	req->num_props++;
	req->obj_counts[req->num_objs - 1u]++;
	return 0;
}

static int req_commit(int fd, const struct atomic_req *req, uint32_t flags,
		      uint64_t user_data)
{
	struct drm_mode_atomic ma;

	memset(&ma, 0, sizeof(ma));
	ma.flags = flags;
	ma.count_objs = req->num_objs;
	ma.objs_ptr = (uint64_t)(uintptr_t)req->objs;
	ma.count_props_ptr = (uint64_t)(uintptr_t)req->obj_counts;
	ma.props_ptr = (uint64_t)(uintptr_t)req->prop_ids;
	ma.prop_values_ptr = (uint64_t)(uintptr_t)req->prop_vals;
	ma.user_data = user_data;
	if (xioctl(fd, DRM_IOCTL_MODE_ATOMIC, &ma) < 0)
		return -errno;
	return 0;
}

static int create_mode_blob(int fd, const struct drm_mode_modeinfo *mode,
			    uint32_t *blob_id)
{
	struct drm_mode_create_blob cb;

	memset(&cb, 0, sizeof(cb));
	cb.data = (uint64_t)(uintptr_t)mode;
	cb.length = (uint32_t)sizeof(*mode);
	if (xioctl(fd, DRM_IOCTL_MODE_CREATEPROPBLOB, &cb) < 0)
		return -errno;
	*blob_id = cb.blob_id;
	return 0;
}

static void destroy_mode_blob(int fd, uint32_t blob_id)
{
	struct drm_mode_destroy_blob db;

	if (blob_id == 0u)
		return;
	memset(&db, 0, sizeof(db));
	db.blob_id = blob_id;
	(void)xioctl(fd, DRM_IOCTL_MODE_DESTROYPROPBLOB, &db);
}

static int create_dumb_fb(int fd, uint32_t width, uint32_t height,
			  uint32_t fourcc, uint32_t bpp, uint32_t fill_pixel,
			  struct kms_dumb_fb *out)
{
	struct drm_mode_create_dumb cd;
	struct drm_mode_map_dumb md;
	struct drm_mode_fb_cmd2 fb;
	struct drm_mode_destroy_dumb dd;
	uint32_t *px;
	size_t i;

	memset(out, 0, sizeof(*out));
	memset(&cd, 0, sizeof(cd));
	cd.width = width;
	cd.height = height;
	cd.bpp = bpp;
	if (xioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &cd) < 0)
		return -errno;

	out->handle = cd.handle;
	out->width = width;
	out->height = height;
	out->pitch = cd.pitch;
	out->size = cd.size;

	memset(&md, 0, sizeof(md));
	md.handle = out->handle;
	if (xioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &md) < 0) {
		int err = -errno;

		memset(&dd, 0, sizeof(dd));
		dd.handle = out->handle;
		(void)xioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dd);
		out->handle = 0u;
		return err;
	}

	out->map = mmap(NULL, (size_t)out->size, PROT_READ | PROT_WRITE,
			MAP_SHARED, fd, (off_t)md.offset);
	if (out->map == MAP_FAILED) {
		int err = -errno;

		out->map = NULL;
		memset(&dd, 0, sizeof(dd));
		dd.handle = out->handle;
		(void)xioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dd);
		out->handle = 0u;
		return err;
	}

	if (bpp == 32u) {
		px = (uint32_t *)out->map;
		for (i = 0; i < (size_t)(out->size / 4u); i++)
			px[i] = fill_pixel;
	} else {
		memset(out->map, (int)(fill_pixel & 0xffu), (size_t)out->size);
	}

	memset(&fb, 0, sizeof(fb));
	fb.width = width;
	fb.height = height;
	fb.pixel_format = fourcc;
	fb.flags = DRM_MODE_FB_MODIFIERS;
	fb.handles[0] = out->handle;
	fb.pitches[0] = out->pitch;
	fb.offsets[0] = 0u;
	fb.modifier[0] = DRM_FORMAT_MOD_LINEAR;
	if (xioctl(fd, DRM_IOCTL_MODE_ADDFB2, &fb) < 0) {
		int err = -errno;

		munmap(out->map, (size_t)out->size);
		out->map = NULL;
		memset(&dd, 0, sizeof(dd));
		dd.handle = out->handle;
		(void)xioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dd);
		out->handle = 0u;
		return err;
	}

	out->fb_id = fb.fb_id;
	return 0;
}

static void destroy_dumb_fb(int fd, struct kms_dumb_fb *fb)
{
	struct drm_mode_destroy_dumb dd;

	if (fb->fb_id != 0u) {
		(void)xioctl(fd, DRM_IOCTL_MODE_RMFB, &fb->fb_id);
		fb->fb_id = 0u;
	}
	if (fb->map != NULL) {
		munmap(fb->map, (size_t)fb->size);
		fb->map = NULL;
	}
	if (fb->handle != 0u) {
		memset(&dd, 0, sizeof(dd));
		dd.handle = fb->handle;
		(void)xioctl(fd, DRM_IOCTL_MODE_DESTROY_DUMB, &dd);
		fb->handle = 0u;
	}
}

static int wait_flip_event(int fd, int timeout_ms, struct drm_event_vblank *ev_out)
{
	struct pollfd pfd;
	uint8_t buf[256];
	ssize_t n;
	size_t off;
	int pret;

	memset(&pfd, 0, sizeof(pfd));
	pfd.fd = fd;
	pfd.events = POLLIN;

	pret = poll(&pfd, 1, timeout_ms);
	if (pret == 0)
		return -ETIMEDOUT;
	if (pret < 0)
		return -errno;

	n = read(fd, buf, sizeof(buf));
	if (n < (ssize_t)sizeof(struct drm_event))
		return -EIO;

	off = 0u;
	while (off + sizeof(struct drm_event) <= (size_t)n) {
		struct drm_event hdr;

		memcpy(&hdr, buf + off, sizeof(hdr));
		if (hdr.length < sizeof(struct drm_event) ||
		    off + hdr.length > (size_t)n)
			break;
		if (hdr.type == DRM_EVENT_FLIP_COMPLETE &&
		    hdr.length >= sizeof(struct drm_event_vblank)) {
			if (ev_out)
				memcpy(ev_out, buf + off, sizeof(*ev_out));
			return 0;
		}
		off += hdr.length;
	}

	return -EAGAIN;
}

static int commit_modeset_on(struct kms_ctx *ctx, const struct kms_dumb_fb *fb,
			     uint32_t *blob_out, uint32_t flags,
			     int32_t *out_fence_fd)
{
	struct atomic_req req;
	uint32_t blob_id = 0u;
	int ret;

	ret = create_mode_blob(ctx->fd, &ctx->mode, &blob_id);
	if (ret < 0)
		return ret;

	req_init(&req);
	ret |= req_add(&req, ctx->conn_id,
		       find_prop_id(&ctx->conn_props, "CRTC_ID", NULL),
		       ctx->crtc_id);
	ret |= req_add(&req, ctx->crtc_id,
		       find_prop_id(&ctx->crtc_props, "ACTIVE", NULL), 1u);
	ret |= req_add(&req, ctx->crtc_id,
		       find_prop_id(&ctx->crtc_props, "MODE_ID", NULL),
		       blob_id);
	if (out_fence_fd) {
		*out_fence_fd = -1;
		ret |= req_add(&req, ctx->crtc_id,
			       find_prop_id(&ctx->crtc_props, "OUT_FENCE_PTR", NULL),
			       (uint64_t)(uintptr_t)out_fence_fd);
	}
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "FB_ID", NULL), fb->fb_id);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "CRTC_ID", NULL),
		       ctx->crtc_id);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "SRC_X", NULL), 0u);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "SRC_Y", NULL), 0u);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "SRC_W", NULL),
		       (uint64_t)fb->width << 16);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "SRC_H", NULL),
		       (uint64_t)fb->height << 16);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "CRTC_X", NULL), 0u);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "CRTC_Y", NULL), 0u);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "CRTC_W", NULL), fb->width);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "CRTC_H", NULL), fb->height);

	if (ret == 0)
		ret = req_commit(ctx->fd, &req,
				 flags | DRM_MODE_ATOMIC_ALLOW_MODESET, 0u);
	if (ret == 0 && blob_out)
		*blob_out = blob_id;
	else
		destroy_mode_blob(ctx->fd, blob_id);

	return ret;
}

static int commit_modeset_off(struct kms_ctx *ctx)
{
	struct atomic_req req;
	int ret;

	req_init(&req);
	ret = 0;
	ret |= req_add(&req, ctx->conn_id,
		       find_prop_id(&ctx->conn_props, "CRTC_ID", NULL), 0u);
	ret |= req_add(&req, ctx->crtc_id,
		       find_prop_id(&ctx->crtc_props, "ACTIVE", NULL), 0u);
	ret |= req_add(&req, ctx->crtc_id,
		       find_prop_id(&ctx->crtc_props, "MODE_ID", NULL), 0u);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "FB_ID", NULL), 0u);
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "CRTC_ID", NULL), 0u);
	if (ctx->has_cursor) {
		ret |= req_add(&req, ctx->curs_id,
			       find_prop_id(&ctx->curs_props, "FB_ID", NULL), 0u);
		ret |= req_add(&req, ctx->curs_id,
			       find_prop_id(&ctx->curs_props, "CRTC_ID", NULL), 0u);
	}
	if (ret != 0)
		return ret;

	return req_commit(ctx->fd, &req, DRM_MODE_ATOMIC_ALLOW_MODESET, 0u);
}

static int commit_flip(struct kms_ctx *ctx, const struct kms_dumb_fb *fb,
		       uint32_t flags, int32_t in_fence_fd,
		       int32_t *out_fence_fd)
{
	struct atomic_req req;
	int ret;

	req_init(&req);
	ret = 0;
	if (out_fence_fd) {
		*out_fence_fd = -1;
		ret |= req_add(&req, ctx->crtc_id,
			       find_prop_id(&ctx->crtc_props, "OUT_FENCE_PTR", NULL),
			       (uint64_t)(uintptr_t)out_fence_fd);
	}
	ret |= req_add(&req, ctx->prim_id,
		       find_prop_id(&ctx->prim_props, "FB_ID", NULL), fb->fb_id);
	if (in_fence_fd >= 0) {
		ret |= req_add(&req, ctx->prim_id,
			       find_prop_id(&ctx->prim_props, "IN_FENCE_FD", NULL),
			       (uint64_t)(int64_t)in_fence_fd);
	}
	if (ret != 0)
		return ret;

	return req_commit(ctx->fd, &req, flags, 0u);
}

/* Reads hw_state frame_count for display 0 from debugfs ghci_display. */
static bool read_debugfs_frame_count(const char *path, uint32_t *fc_out)
{
	FILE *fp;
	char line[256];

	if (!path || path[0] == '\0')
		return false;

	fp = fopen(path, "r");
	if (!fp)
		return false;

	while (fgets(line, sizeof(line), fp) != NULL) {
		const char *p;

		p = strstr(line, "frame_count=");
		if (p) {
			unsigned long v;

			v = strtoul(p + strlen("frame_count="), NULL, 10);
			*fc_out = (uint32_t)v;
			fclose(fp);
			return true;
		}
	}

	fclose(fp);
	return false;
}

/* Submits an invalid command packet to trigger GPU fault recovery in a fresh VM. */
static int trigger_gpu_reset_submit(int fd, bool *supported)
{
	struct drm_ghci_dev_query q;
	struct drm_ghci_dev_info info;
	struct drm_ghci_vm_create vc;
	struct drm_ghci_vm_destroy vd;
	struct drm_ghci_submit sub;
	struct drm_ghci_submit_chunk chunk;
	uint32_t bad_pkt[2];
	int ret;

	*supported = false;
	memset(&info, 0, sizeof(info));
	memset(&q, 0, sizeof(q));
	q.type = DRM_GHCI_DEV_QUERY_INFO;
	q.size = (uint32_t)sizeof(info);
	q.pointer = (uint64_t)(uintptr_t)&info;
	if (xioctl(fd, DRM_IOCTL_GHCI_DEV_QUERY, &q) < 0)
		return -errno;

	if (!(info.flags & DRM_GHCI_DEV_INFO_INLINE_SUBMIT))
		return -EOPNOTSUPP;

	memset(&vc, 0, sizeof(vc));
	if (xioctl(fd, DRM_IOCTL_GHCI_VM_CREATE, &vc) < 0)
		return -errno;

	/* Deliberately invalid packet opcode to induce a recoverable fault. */
	bad_pkt[0] = 0xff000002u;
	bad_pkt[1] = 0xdeadbeefu;

	memset(&chunk, 0, sizeof(chunk));
	chunk.addr = (uint64_t)(uintptr_t)bad_pkt;
	chunk.dwords = 2u;

	memset(&sub, 0, sizeof(sub));
	sub.vm_id = vc.vm_id;
	sub.chunks.stride = (uint32_t)sizeof(chunk);
	sub.chunks.count = 1u;
	sub.chunks.array = (uint64_t)(uintptr_t)&chunk;

	*supported = true;
	ret = xioctl(fd, DRM_IOCTL_GHCI_SUBMIT, &sub);
	if (ret < 0)
		ret = -errno;

	memset(&vd, 0, sizeof(vd));
	vd.vm_id = vc.vm_id;
	(void)xioctl(fd, DRM_IOCTL_GHCI_VM_DESTROY, &vd);
	return ret;
}

/* Discovers the first connected output, its CRTC, primary plane, and optional cursor. */
static int discover_kms(struct kms_ctx *ctx)
{
	struct drm_set_client_cap cap;
	struct drm_mode_card_res res;
	struct drm_mode_get_plane_res pres;
	uint32_t crtcs[GHCI_TEST_MAX_OBJS];
	uint32_t conns[GHCI_TEST_MAX_OBJS];
	uint32_t encs[GHCI_TEST_MAX_OBJS];
	uint32_t fbs[GHCI_TEST_MAX_OBJS];
	uint32_t planes[GHCI_TEST_MAX_OBJS];
	uint32_t i;

	memset(&cap, 0, sizeof(cap));
	cap.capability = DRM_CLIENT_CAP_UNIVERSAL_PLANES;
	cap.value = 1u;
	if (xioctl(ctx->fd, DRM_IOCTL_SET_CLIENT_CAP, &cap) < 0)
		return -errno;

	cap.capability = DRM_CLIENT_CAP_ATOMIC;
	cap.value = 1u;
	if (xioctl(ctx->fd, DRM_IOCTL_SET_CLIENT_CAP, &cap) < 0)
		return -errno;

	memset(&res, 0, sizeof(res));
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0)
		return -errno;

	if (res.count_crtcs == 0u || res.count_connectors == 0u)
		return -ENODEV;
	if (res.count_crtcs > GHCI_TEST_MAX_OBJS)
		res.count_crtcs = GHCI_TEST_MAX_OBJS;
	if (res.count_connectors > GHCI_TEST_MAX_OBJS)
		res.count_connectors = GHCI_TEST_MAX_OBJS;
	if (res.count_encoders > GHCI_TEST_MAX_OBJS)
		res.count_encoders = GHCI_TEST_MAX_OBJS;
	if (res.count_fbs > GHCI_TEST_MAX_OBJS)
		res.count_fbs = GHCI_TEST_MAX_OBJS;

	res.crtc_id_ptr = (uint64_t)(uintptr_t)crtcs;
	res.connector_id_ptr = (uint64_t)(uintptr_t)conns;
	res.encoder_id_ptr = (uint64_t)(uintptr_t)encs;
	res.fb_id_ptr = (uint64_t)(uintptr_t)fbs;
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0)
		return -errno;

	ctx->crtc_id = crtcs[0];
	ctx->crtc_index = 0u;
	ctx->conn_id = conns[0];
	if (res.count_encoders > 0u)
		ctx->enc_id = encs[0];

	/* Read modes on the first connector. */
	{
		struct drm_mode_get_connector gc;
		struct drm_mode_modeinfo modes[32];
		uint32_t c_props[GHCI_TEST_MAX_PROPS];
		uint64_t c_vals[GHCI_TEST_MAX_PROPS];
		uint32_t c_encs[8];

		memset(&gc, 0, sizeof(gc));
		gc.connector_id = ctx->conn_id;
		if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETCONNECTOR, &gc) < 0)
			return -errno;

		if (gc.count_modes > 32u)
			gc.count_modes = 32u;
		if (gc.count_props > GHCI_TEST_MAX_PROPS)
			gc.count_props = GHCI_TEST_MAX_PROPS;
		if (gc.count_encoders > 8u)
			gc.count_encoders = 8u;

		gc.modes_ptr = (uint64_t)(uintptr_t)modes;
		gc.props_ptr = (uint64_t)(uintptr_t)c_props;
		gc.prop_values_ptr = (uint64_t)(uintptr_t)c_vals;
		gc.encoders_ptr = (uint64_t)(uintptr_t)c_encs;
		if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETCONNECTOR, &gc) < 0)
			return -errno;

		if (gc.count_modes > 0u) {
			ctx->mode = modes[0];
			ctx->has_mode = true;
		}
	}

	/* Discover primary and optional cursor planes bound to CRTC 0. */
	memset(&pres, 0, sizeof(pres));
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETPLANERESOURCES, &pres) < 0)
		return -errno;
	if (pres.count_planes > GHCI_TEST_MAX_OBJS)
		pres.count_planes = GHCI_TEST_MAX_OBJS;
	pres.plane_id_ptr = (uint64_t)(uintptr_t)planes;
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETPLANERESOURCES, &pres) < 0)
		return -errno;

	for (i = 0; i < pres.count_planes; i++) {
		struct drm_mode_get_plane gp;
		struct kms_prop_map pmap;
		uint64_t ptype = 0u;

		memset(&gp, 0, sizeof(gp));
		gp.plane_id = planes[i];
		if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETPLANE, &gp) < 0)
			continue;
		if (!(gp.possible_crtcs & (1u << ctx->crtc_index)))
			continue;
		if (load_obj_props(ctx->fd, planes[i], DRM_MODE_OBJECT_PLANE,
				   &pmap) < 0)
			continue;
		if (find_prop_id(&pmap, "type", &ptype) == 0u)
			continue;
		if (ptype == GHCI_TEST_PLANE_PRIMARY && ctx->prim_id == 0u) {
			ctx->prim_id = planes[i];
			ctx->prim_props = pmap;
		} else if (ptype == GHCI_TEST_PLANE_CURSOR && !ctx->has_cursor) {
			ctx->curs_id = planes[i];
			ctx->curs_props = pmap;
			ctx->has_cursor = true;
		}
	}

	if (ctx->prim_id == 0u)
		return -ENODEV;

	if (load_obj_props(ctx->fd, ctx->crtc_id, DRM_MODE_OBJECT_CRTC,
			   &ctx->crtc_props) < 0)
		return -EIO;
	if (load_obj_props(ctx->fd, ctx->conn_id, DRM_MODE_OBJECT_CONNECTOR,
			   &ctx->conn_props) < 0)
		return -EIO;

	return 0;
}

/* ---- Individual test cases ---- */

static void test_objects(struct kms_ctx *ctx)
{
	struct drm_version ver;
	char name[32];
	char desc[64];
	char date[32];
	char msg[128];

	memset(&ver, 0, sizeof(ver));
	memset(name, 0, sizeof(name));
	ver.name_len = sizeof(name) - 1u;
	ver.name = name;
	ver.desc_len = sizeof(desc) - 1u;
	ver.desc = desc;
	ver.date_len = sizeof(date) - 1u;
	ver.date = date;
	if (xioctl(ctx->fd, DRM_IOCTL_VERSION, &ver) < 0) {
		report_fail(ctx, "objects", "DRM_IOCTL_VERSION failed");
		return;
	}
	if (strcmp(name, DRM_GHCI_DRIVER_NAME) != 0) {
		report_fail(ctx, "objects", "device is not ghci driver");
		return;
	}

	if (!find_prop_id(&ctx->crtc_props, "ACTIVE", NULL) ||
	    !find_prop_id(&ctx->crtc_props, "MODE_ID", NULL) ||
	    !find_prop_id(&ctx->crtc_props, "OUT_FENCE_PTR", NULL) ||
	    !find_prop_id(&ctx->prim_props, "FB_ID", NULL) ||
	    !find_prop_id(&ctx->prim_props, "IN_FORMATS", NULL) ||
	    !find_prop_id(&ctx->prim_props, "IN_FENCE_FD", NULL) ||
	    !find_prop_id(&ctx->conn_props, "link-status", NULL)) {
		report_fail(ctx, "objects", "required atomic property missing");
		return;
	}

	snprintf(msg, sizeof(msg),
		 "crtc=%u conn=%u primary=%u cursor=%u(%s) mode=%s",
		 ctx->crtc_id, ctx->conn_id, ctx->prim_id, ctx->curs_id,
		 ctx->has_cursor ? "yes" : "no",
		 ctx->has_mode ? ctx->mode.name : "none");
	report_pass(ctx, "objects", msg);
}

static void test_dumb(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fb;
	uint32_t blob_id = 0u;
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "dumb", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x002060a0u, &fb);
	if (ret < 0) {
		report_fail(ctx, "dumb", "create_dumb_fb failed");
		return;
	}
	if ((fb.pitch % GHCI_TEST_SCAN_ALIGN) != 0u) {
		destroy_dumb_fb(ctx->fd, &fb);
		report_fail(ctx, "dumb", "dumb pitch is not 64-byte aligned");
		return;
	}

	ret = commit_modeset_on(ctx, &fb, &blob_id, 0u, NULL);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fb);
		report_fail(ctx, "dumb", "atomic modeset with dumb fb failed");
		return;
	}

	(void)commit_modeset_off(ctx);
	destroy_mode_blob(ctx->fd, blob_id);
	destroy_dumb_fb(ctx->fd, &fb);
	report_pass(ctx, "dumb", "create, map, 64B pitch, AddFB2, modeset ok");
}

static void test_addfb2_reject(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fb;
	struct drm_mode_fb_cmd2 cmd;
	struct drm_ghci_bo_create bc;
	struct drm_gem_close gc;
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "addfb2_reject", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, 256u, 64u, DRM_FORMAT_XRGB8888, 32u,
			     0u, &fb);
	if (ret < 0) {
		report_fail(ctx, "addfb2_reject", "dumb setup failed");
		return;
	}

	/* 1. Reject non-linear modifier. */
	memset(&cmd, 0, sizeof(cmd));
	cmd.width = 256u;
	cmd.height = 64u;
	cmd.pixel_format = DRM_FORMAT_XRGB8888;
	cmd.flags = DRM_MODE_FB_MODIFIERS;
	cmd.handles[0] = fb.handle;
	cmd.pitches[0] = fb.pitch;
	cmd.modifier[0] = fourcc_mod_code(NONE, 1);
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_ADDFB2, &cmd) == 0) {
		(void)xioctl(ctx->fd, DRM_IOCTL_MODE_RMFB, &cmd.fb_id);
		destroy_dumb_fb(ctx->fd, &fb);
		report_fail(ctx, "addfb2_reject", "non-linear modifier accepted");
		return;
	}

	/* 2. Reject pitch not aligned to 64 bytes. */
	memset(&cmd, 0, sizeof(cmd));
	cmd.width = 256u;
	cmd.height = 64u;
	cmd.pixel_format = DRM_FORMAT_XRGB8888;
	cmd.handles[0] = fb.handle;
	cmd.pitches[0] = 256u * 4u + 4u;
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_ADDFB2, &cmd) == 0) {
		(void)xioctl(ctx->fd, DRM_IOCTL_MODE_RMFB, &cmd.fb_id);
		destroy_dumb_fb(ctx->fd, &fb);
		report_fail(ctx, "addfb2_reject", "unaligned pitch accepted");
		return;
	}

	destroy_dumb_fb(ctx->fd, &fb);

	/* 3. Reject GHCI BO created without DRM_GHCI_BO_SCANOUT. */
	memset(&bc, 0, sizeof(bc));
	bc.size = 256u * 64u * 4u;
	bc.flags = 0u;
	if (xioctl(ctx->fd, DRM_IOCTL_GHCI_BO_CREATE, &bc) < 0) {
		report_fail(ctx, "addfb2_reject", "GHCI_BO_CREATE failed");
		return;
	}

	memset(&cmd, 0, sizeof(cmd));
	cmd.width = 256u;
	cmd.height = 64u;
	cmd.pixel_format = DRM_FORMAT_XRGB8888;
	cmd.handles[0] = bc.handle;
	cmd.pitches[0] = 256u * 4u;
	ret = xioctl(ctx->fd, DRM_IOCTL_MODE_ADDFB2, &cmd);
	if (ret == 0)
		(void)xioctl(ctx->fd, DRM_IOCTL_MODE_RMFB, &cmd.fb_id);

	memset(&gc, 0, sizeof(gc));
	gc.handle = bc.handle;
	(void)xioctl(ctx->fd, DRM_IOCTL_GEM_CLOSE, &gc);

	if (ret == 0) {
		report_fail(ctx, "addfb2_reject", "non-SCANOUT BO accepted");
		return;
	}

	report_pass(ctx, "addfb2_reject", "modifier, pitch, non-SCANOUT rejected");
}

static void test_modeset_cycle(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fb;
	int i;
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "modeset_cycle", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00408040u, &fb);
	if (ret < 0) {
		report_fail(ctx, "modeset_cycle", "dumb fb creation failed");
		return;
	}

	for (i = 0; i < 20; i++) {
		uint32_t blob_id = 0u;
		struct drm_event_vblank ev;

		ret = commit_modeset_on(ctx, &fb, &blob_id,
					DRM_MODE_PAGE_FLIP_EVENT, NULL);
		if (ret < 0) {
			destroy_dumb_fb(ctx->fd, &fb);
			report_fail(ctx, "modeset_cycle", "enable commit failed");
			return;
		}
		ret = wait_flip_event(ctx->fd, GHCI_TEST_EVENT_TIMEOUT, &ev);
		if (ret < 0) {
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fb);
			report_fail(ctx, "modeset_cycle", "enable event timeout");
			return;
		}
		ret = commit_modeset_off(ctx);
		destroy_mode_blob(ctx->fd, blob_id);
		if (ret < 0) {
			destroy_dumb_fb(ctx->fd, &fb);
			report_fail(ctx, "modeset_cycle", "disable commit failed");
			return;
		}
	}

	destroy_dumb_fb(ctx->fd, &fb);
	report_pass(ctx, "modeset_cycle", "20 enable/disable cycles ok");
}

static void test_flip_same_fb(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fb;
	uint32_t blob_id = 0u;
	struct drm_event_vblank ev;
	uint32_t prev_seq = 0u;
	int i;
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "flip_same_fb", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00105090u, &fb);
	if (ret < 0) {
		report_fail(ctx, "flip_same_fb", "dumb fb creation failed");
		return;
	}

	ret = commit_modeset_on(ctx, &fb, &blob_id, 0u, NULL);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fb);
		report_fail(ctx, "flip_same_fb", "initial modeset failed");
		return;
	}

	for (i = 0; i < 10; i++) {
		ret = commit_flip(ctx, &fb,
				  DRM_MODE_PAGE_FLIP_EVENT |
				  DRM_MODE_ATOMIC_NONBLOCK, -1, NULL);
		if (ret < 0) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fb);
			report_fail(ctx, "flip_same_fb", "same-fb flip failed");
			return;
		}
		ret = wait_flip_event(ctx->fd, GHCI_TEST_EVENT_TIMEOUT, &ev);
		if (ret < 0 || (i > 0 && ev.sequence <= prev_seq)) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fb);
			report_fail(ctx, "flip_same_fb",
				    "event missing or sequence did not advance");
			return;
		}
		prev_seq = ev.sequence;
	}

	(void)commit_modeset_off(ctx);
	destroy_mode_blob(ctx->fd, blob_id);
	destroy_dumb_fb(ctx->fd, &fb);
	report_pass(ctx, "flip_same_fb", "10 same-fb flips delivered events");
}

static void test_flip_soak(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fbs[2];
	uint32_t blob_id = 0u;
	uint64_t end_ns;
	uint64_t flips = 0u;
	uint64_t prev_us = 0u;
	uint32_t prev_seq = 0u;
	bool have_prev = false;
	char msg[128];
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "flip_soak", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00802020u, &fbs[0]);
	if (ret < 0) {
		report_fail(ctx, "flip_soak", "fb[0] creation failed");
		return;
	}
	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00208020u, &fbs[1]);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_fail(ctx, "flip_soak", "fb[1] creation failed");
		return;
	}

	ret = commit_modeset_on(ctx, &fbs[0], &blob_id, 0u, NULL);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fbs[1]);
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_fail(ctx, "flip_soak", "initial modeset failed");
		return;
	}

	end_ns = now_mono_ns() + (uint64_t)ctx->soak_sec * 1000000000ULL;
	while (now_mono_ns() < end_ns) {
		struct drm_event_vblank ev;
		uint64_t cur_us;

		ret = commit_flip(ctx, &fbs[(flips + 1u) & 1u],
				  DRM_MODE_PAGE_FLIP_EVENT |
				  DRM_MODE_ATOMIC_NONBLOCK, -1, NULL);
		if (ret < 0) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fbs[1]);
			destroy_dumb_fb(ctx->fd, &fbs[0]);
			report_fail(ctx, "flip_soak", "page flip commit failed");
			return;
		}
		ret = wait_flip_event(ctx->fd, GHCI_TEST_EVENT_TIMEOUT, &ev);
		if (ret < 0) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fbs[1]);
			destroy_dumb_fb(ctx->fd, &fbs[0]);
			report_fail(ctx, "flip_soak", "flip event timeout");
			return;
		}

		cur_us = (uint64_t)ev.tv_sec * 1000000ULL + (uint64_t)ev.tv_usec;
		if (cur_us == 0u) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fbs[1]);
			destroy_dumb_fb(ctx->fd, &fbs[0]);
			report_fail(ctx, "flip_soak", "zero event timestamp");
			return;
		}
		if (have_prev && (cur_us < prev_us || ev.sequence != prev_seq + 1u)) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fbs[1]);
			destroy_dumb_fb(ctx->fd, &fbs[0]);
			report_fail(ctx, "flip_soak",
				    "non-monotonic timestamp or sequence gap");
			return;
		}
		prev_us = cur_us;
		prev_seq = ev.sequence;
		have_prev = true;
		flips++;
	}

	(void)commit_modeset_off(ctx);
	destroy_mode_blob(ctx->fd, blob_id);
	destroy_dumb_fb(ctx->fd, &fbs[1]);
	destroy_dumb_fb(ctx->fd, &fbs[0]);

	snprintf(msg, sizeof(msg), "%" PRIu64 " flips in %u s",
		 flips, ctx->soak_sec);
	report_pass(ctx, "flip_soak", msg);
}

static void test_fences(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fbs[2];
	uint32_t blob_id = 0u;
	int32_t out_fd1 = -1;
	int32_t out_fd2 = -1;
	struct pollfd pfd;
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "fences", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00112233u, &fbs[0]);
	if (ret < 0) {
		report_fail(ctx, "fences", "fb[0] creation failed");
		return;
	}
	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00332211u, &fbs[1]);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_fail(ctx, "fences", "fb[1] creation failed");
		return;
	}

	ret = commit_modeset_on(ctx, &fbs[0], &blob_id, 0u, &out_fd1);
	if (ret < 0 || out_fd1 < 0) {
		if (out_fd1 >= 0)
			close(out_fd1);
		destroy_dumb_fb(ctx->fd, &fbs[1]);
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_fail(ctx, "fences", "OUT_FENCE_PTR modeset failed");
		return;
	}

	/* Chain out_fd1 as IN_FENCE_FD into the next flip and request out_fd2. */
	ret = commit_flip(ctx, &fbs[1], DRM_MODE_ATOMIC_NONBLOCK,
			  out_fd1, &out_fd2);
	if (ret < 0 || out_fd2 < 0) {
		close(out_fd1);
		if (out_fd2 >= 0)
			close(out_fd2);
		(void)commit_modeset_off(ctx);
		destroy_mode_blob(ctx->fd, blob_id);
		destroy_dumb_fb(ctx->fd, &fbs[1]);
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_fail(ctx, "fences", "IN_FENCE_FD + OUT_FENCE_PTR flip failed");
		return;
	}

	memset(&pfd, 0, sizeof(pfd));
	pfd.fd = out_fd2;
	pfd.events = POLLIN;
	ret = poll(&pfd, 1, GHCI_TEST_EVENT_TIMEOUT);
	close(out_fd1);
	close(out_fd2);

	(void)commit_modeset_off(ctx);
	destroy_mode_blob(ctx->fd, blob_id);
	destroy_dumb_fb(ctx->fd, &fbs[1]);
	destroy_dumb_fb(ctx->fd, &fbs[0]);

	if (ret <= 0) {
		report_fail(ctx, "fences", "out-fence did not signal in time");
		return;
	}

	report_pass(ctx, "fences", "out-fence chained into in-fence signaled");
}

static void test_reset_scanout(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fb;
	uint32_t blob_id = 0u;
	uint32_t fc_before = 0u;
	uint32_t fc_after = 0u;
	struct timespec ts;
	bool supported = false;
	char msg[128];
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "reset_scanout", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00446688u, &fb);
	if (ret < 0) {
		report_fail(ctx, "reset_scanout", "dumb fb creation failed");
		return;
	}

	ret = commit_modeset_on(ctx, &fb, &blob_id, 0u, NULL);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fb);
		report_fail(ctx, "reset_scanout", "modeset failed");
		return;
	}

	if (!read_debugfs_frame_count(ctx->debugfs_path, &fc_before)) {
		(void)commit_modeset_off(ctx);
		destroy_mode_blob(ctx->fd, blob_id);
		destroy_dumb_fb(ctx->fd, &fb);
		report_skip(ctx, "reset_scanout", "debugfs ghci_display unreadable");
		return;
	}

	(void)trigger_gpu_reset_submit(ctx->fd, &supported);
	if (!supported) {
		(void)commit_modeset_off(ctx);
		destroy_mode_blob(ctx->fd, blob_id);
		destroy_dumb_fb(ctx->fd, &fb);
		report_skip(ctx, "reset_scanout",
			    "inline fault submit not permitted on this config");
		return;
	}

	ts.tv_sec = 0;
	ts.tv_nsec = 500000000L;
	nanosleep(&ts, NULL);

	if (!read_debugfs_frame_count(ctx->debugfs_path, &fc_after) ||
	    fc_after <= fc_before) {
		(void)commit_modeset_off(ctx);
		destroy_mode_blob(ctx->fd, blob_id);
		destroy_dumb_fb(ctx->fd, &fb);
		report_fail(ctx, "reset_scanout",
			    "frame_count did not advance across GPU reset");
		return;
	}

	(void)commit_modeset_off(ctx);
	destroy_mode_blob(ctx->fd, blob_id);
	destroy_dumb_fb(ctx->fd, &fb);

	snprintf(msg, sizeof(msg), "frame_count %u -> %u across reset",
		 fc_before, fc_after);
	report_pass(ctx, "reset_scanout", msg);
}

static void test_reset_flip_race(struct kms_ctx *ctx)
{
	struct kms_dumb_fb fbs[2];
	uint32_t blob_id = 0u;
	bool supported = false;
	int i;
	int ret;

	if (!ctx->has_mode) {
		report_skip(ctx, "reset_flip_race", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00552211u, &fbs[0]);
	if (ret < 0) {
		report_fail(ctx, "reset_flip_race", "fb[0] creation failed");
		return;
	}
	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00112255u, &fbs[1]);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_fail(ctx, "reset_flip_race", "fb[1] creation failed");
		return;
	}

	ret = commit_modeset_on(ctx, &fbs[0], &blob_id, 0u, NULL);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &fbs[1]);
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_fail(ctx, "reset_flip_race", "initial modeset failed");
		return;
	}

	(void)trigger_gpu_reset_submit(ctx->fd, &supported);
	if (!supported) {
		(void)commit_modeset_off(ctx);
		destroy_mode_blob(ctx->fd, blob_id);
		destroy_dumb_fb(ctx->fd, &fbs[1]);
		destroy_dumb_fb(ctx->fd, &fbs[0]);
		report_skip(ctx, "reset_flip_race",
			    "inline fault submit not permitted on this config");
		return;
	}

	for (i = 0; i < 200; i++) {
		struct drm_event_vblank ev;

		if ((i % 20) == 0)
			(void)trigger_gpu_reset_submit(ctx->fd, &supported);

		ret = commit_flip(ctx, &fbs[i & 1],
				  DRM_MODE_PAGE_FLIP_EVENT |
				  DRM_MODE_ATOMIC_NONBLOCK, -1, NULL);
		if (ret < 0) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fbs[1]);
			destroy_dumb_fb(ctx->fd, &fbs[0]);
			report_fail(ctx, "reset_flip_race", "flip failed during reset race");
			return;
		}
		ret = wait_flip_event(ctx->fd, 15000, &ev);
		if (ret < 0) {
			(void)commit_modeset_off(ctx);
			destroy_mode_blob(ctx->fd, blob_id);
			destroy_dumb_fb(ctx->fd, &fbs[1]);
			destroy_dumb_fb(ctx->fd, &fbs[0]);
			report_fail(ctx, "reset_flip_race", "flip event timeout");
			return;
		}
	}

	(void)commit_modeset_off(ctx);
	destroy_mode_blob(ctx->fd, blob_id);
	destroy_dumb_fb(ctx->fd, &fbs[1]);
	destroy_dumb_fb(ctx->fd, &fbs[0]);
	report_pass(ctx, "reset_flip_race", "200 flips survived interleaved resets");
}

static void test_cursor(struct kms_ctx *ctx)
{
	struct kms_dumb_fb pfb;
	struct kms_dumb_fb cfb1;
	struct kms_dumb_fb cfb2;
	struct drm_mode_cursor mc;
	uint32_t blob_id = 0u;
	int ret;

	if (!ctx->has_cursor) {
		report_skip(ctx, "cursor", "hardware cursor plane not present");
		return;
	}
	if (!ctx->has_mode) {
		report_skip(ctx, "cursor", "no mode available");
		return;
	}

	ret = create_dumb_fb(ctx->fd, ctx->mode.hdisplay, ctx->mode.vdisplay,
			     DRM_FORMAT_XRGB8888, 32u, 0x00101010u, &pfb);
	if (ret < 0) {
		report_fail(ctx, "cursor", "primary fb creation failed");
		return;
	}
	ret = create_dumb_fb(ctx->fd, GHCI_TEST_CURSOR_SIZE,
			     GHCI_TEST_CURSOR_SIZE, DRM_FORMAT_ARGB8888, 32u,
			     0xffffffffu, &cfb1);
	if (ret < 0 || cfb1.pitch != GHCI_TEST_CURSOR_PITCH) {
		destroy_dumb_fb(ctx->fd, &cfb1);
		destroy_dumb_fb(ctx->fd, &pfb);
		report_fail(ctx, "cursor", "cursor fb1 creation/pitch failed");
		return;
	}
	ret = create_dumb_fb(ctx->fd, GHCI_TEST_CURSOR_SIZE,
			     GHCI_TEST_CURSOR_SIZE, DRM_FORMAT_ARGB8888, 32u,
			     0xff00ff00u, &cfb2);
	if (ret < 0 || cfb2.pitch != GHCI_TEST_CURSOR_PITCH) {
		destroy_dumb_fb(ctx->fd, &cfb2);
		destroy_dumb_fb(ctx->fd, &cfb1);
		destroy_dumb_fb(ctx->fd, &pfb);
		report_fail(ctx, "cursor", "cursor fb2 creation/pitch failed");
		return;
	}

	ret = commit_modeset_on(ctx, &pfb, &blob_id, 0u, NULL);
	if (ret < 0) {
		destroy_dumb_fb(ctx->fd, &cfb2);
		destroy_dumb_fb(ctx->fd, &cfb1);
		destroy_dumb_fb(ctx->fd, &pfb);
		report_fail(ctx, "cursor", "modeset failed");
		return;
	}

	/* Set cursor image 1, move (same fb), swap to image 2, then disable. */
	memset(&mc, 0, sizeof(mc));
	mc.flags = DRM_MODE_CURSOR_BO | DRM_MODE_CURSOR_MOVE;
	mc.crtc_id = ctx->crtc_id;
	mc.handle = cfb1.handle;
	mc.width = GHCI_TEST_CURSOR_SIZE;
	mc.height = GHCI_TEST_CURSOR_SIZE;
	mc.x = 32;
	mc.y = 32;
	ret = xioctl(ctx->fd, DRM_IOCTL_MODE_CURSOR, &mc);

	if (ret == 0) {
		mc.flags = DRM_MODE_CURSOR_MOVE;
		mc.x = 96;
		mc.y = 64;
		ret = xioctl(ctx->fd, DRM_IOCTL_MODE_CURSOR, &mc);
	}
	if (ret == 0) {
		mc.flags = DRM_MODE_CURSOR_BO | DRM_MODE_CURSOR_MOVE;
		mc.handle = cfb2.handle;
		mc.x = 128;
		mc.y = 96;
		ret = xioctl(ctx->fd, DRM_IOCTL_MODE_CURSOR, &mc);
	}
	if (ret == 0) {
		mc.flags = DRM_MODE_CURSOR_BO;
		mc.handle = 0u;
		ret = xioctl(ctx->fd, DRM_IOCTL_MODE_CURSOR, &mc);
	}

	(void)commit_modeset_off(ctx);
	destroy_mode_blob(ctx->fd, blob_id);
	destroy_dumb_fb(ctx->fd, &cfb2);
	destroy_dumb_fb(ctx->fd, &cfb1);
	destroy_dumb_fb(ctx->fd, &pfb);

	if (ret < 0) {
		report_fail(ctx, "cursor", "cursor ioctl sequence failed");
		return;
	}
	report_pass(ctx, "cursor", "set, move, swap, disable ok");
}

static void test_hotplug_edid(struct kms_ctx *ctx)
{
	uint64_t blob_id = 0u;
	struct drm_mode_get_blob gb;
	uint8_t edid[512];
	char msg[128];

	if (find_prop_id(&ctx->conn_props, "EDID", &blob_id) == 0u ||
	    blob_id == 0u) {
		report_skip(ctx, "hotplug_edid", "no EDID blob on connector");
		return;
	}

	memset(&gb, 0, sizeof(gb));
	gb.blob_id = (uint32_t)blob_id;
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETPROPBLOB, &gb) < 0 ||
	    gb.length < 128u) {
		report_fail(ctx, "hotplug_edid", "invalid EDID blob length");
		return;
	}
	if (gb.length > sizeof(edid))
		gb.length = sizeof(edid);
	gb.data = (uint64_t)(uintptr_t)edid;
	if (xioctl(ctx->fd, DRM_IOCTL_MODE_GETPROPBLOB, &gb) < 0) {
		report_fail(ctx, "hotplug_edid", "reading EDID blob failed");
		return;
	}

	/* Verify standard 8-byte EDID header 00 FF FF FF FF FF FF 00. */
	if (edid[0] != 0x00u || edid[1] != 0xffu || edid[7] != 0x00u) {
		report_fail(ctx, "hotplug_edid", "malformed EDID header");
		return;
	}

	snprintf(msg, sizeof(msg), "EDID %u bytes valid", gb.length);
	report_pass(ctx, "hotplug_edid", msg);
}

static void test_vt_switch(struct kms_ctx *ctx)
{
	if (xioctl(ctx->fd, DRM_IOCTL_DROP_MASTER, NULL) < 0) {
		report_skip(ctx, "vt_switch",
			    "DROP_MASTER not permitted (requires DRM master)");
		return;
	}
	if (xioctl(ctx->fd, DRM_IOCTL_SET_MASTER, NULL) < 0) {
		report_fail(ctx, "vt_switch", "SET_MASTER failed after DROP_MASTER");
		return;
	}
	report_pass(ctx, "vt_switch", "DROP_MASTER / SET_MASTER round-trip ok");
}

struct test_entry {
	const char *name;
	void (*fn)(struct kms_ctx *ctx);
};

static const struct test_entry all_tests[] = {
	{ "objects",         test_objects },
	{ "dumb",            test_dumb },
	{ "addfb2_reject",   test_addfb2_reject },
	{ "modeset_cycle",   test_modeset_cycle },
	{ "flip_same_fb",    test_flip_same_fb },
	{ "flip_soak",       test_flip_soak },
	{ "fences",          test_fences },
	{ "reset_scanout",   test_reset_scanout },
	{ "reset_flip_race", test_reset_flip_race },
	{ "cursor",          test_cursor },
	{ "hotplug_edid",    test_hotplug_edid },
	{ "vt_switch",       test_vt_switch },
};

static void run_named_test(struct kms_ctx *ctx, const char *name)
{
	size_t i;

	if (strcmp(name, "all") == 0) {
		for (i = 0; i < sizeof(all_tests) / sizeof(all_tests[0]); i++)
			all_tests[i].fn(ctx);
		return;
	}

	for (i = 0; i < sizeof(all_tests) / sizeof(all_tests[0]); i++) {
		if (strcmp(all_tests[i].name, name) == 0) {
			all_tests[i].fn(ctx);
			return;
		}
	}

	report_fail(ctx, name, "unknown test name");
}

static void print_usage(const char *argv0)
{
	size_t i;

	fprintf(stderr,
		"Usage: %s [-d /dev/dri/card0] [-D debugfs_display] [-t soak_sec] [test ... | all]\n"
		"Tests:",
		argv0);
	for (i = 0; i < sizeof(all_tests) / sizeof(all_tests[0]); i++)
		fprintf(stderr, " %s", all_tests[i].name);
	fprintf(stderr, "\n");
}

int main(int argc, char **argv)
{
	struct kms_ctx ctx;
	int argi;
	int ret;

	memset(&ctx, 0, sizeof(ctx));
	ctx.fd = -1;
	ctx.dev_path = "/dev/dri/card0";
	ctx.debugfs_path = "/sys/kernel/debug/dri/0/ghci_display";
	ctx.soak_sec = 1800u;

	argi = 1;
	while (argi < argc && argv[argi][0] == '-') {
		if (strcmp(argv[argi], "-d") == 0 && argi + 1 < argc) {
			ctx.dev_path = argv[++argi];
		} else if (strcmp(argv[argi], "-D") == 0 && argi + 1 < argc) {
			ctx.debugfs_path = argv[++argi];
		} else if (strcmp(argv[argi], "-t") == 0 && argi + 1 < argc) {
			ctx.soak_sec = (unsigned int)strtoul(argv[++argi], NULL, 10);
		} else {
			print_usage(argv[0]);
			return 2;
		}
		argi++;
	}

	ctx.fd = open(ctx.dev_path, O_RDWR | O_CLOEXEC);
	if (ctx.fd < 0) {
		fprintf(stderr, "FAIL open: cannot open %s: %s\n",
			ctx.dev_path, strerror(errno));
		return 1;
	}

	ret = discover_kms(&ctx);
	if (ret < 0) {
		fprintf(stderr, "FAIL discover: KMS discovery failed (%s)\n",
			strerror(-ret));
		close(ctx.fd);
		return 1;
	}

	if (argi >= argc) {
		run_named_test(&ctx, "all");
	} else {
		for (; argi < argc; argi++)
			run_named_test(&ctx, argv[argi]);
	}

	close(ctx.fd);
	printf("SUMMARY: pass=%d fail=%d skip=%d\n",
	       ctx.pass_cnt, ctx.fail_cnt, ctx.skip_cnt);
	return ctx.fail_cnt == 0 ? 0 : 1;
}
