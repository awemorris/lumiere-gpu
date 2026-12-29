/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * UEFI Graphics Output Protocol methods (QueryMode, SetMode, and Blt) backed
 * by a system-memory shadow framebuffer and write-only BAR2 updates.
 */

#include "ghci_gop.h"

static struct ghci_gop_child *child_from_gop(EFI_GRAPHICS_OUTPUT_PROTOCOL *self);
static int rect_in_bounds(UINTN x, UINTN y, UINTN width, UINTN height, uint32_t max_width, uint32_t max_height);
static uint32_t pack_fb_pixel(uint32_t ghci_format, const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *pixel);
static void unpack_fb_pixel(uint32_t ghci_format, uint32_t word, EFI_GRAPHICS_OUTPUT_BLT_PIXEL *pixel);
static EFI_STATUS flush_shadow_span(struct ghci_gop_child *child, UINTN x, UINTN y, UINTN pixel_count);
static EFI_STATUS blt_video_fill(struct ghci_gop_child *child, const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer, UINTN dst_x, UINTN dst_y, UINTN width, UINTN height);
static EFI_STATUS blt_video_to_buffer(struct ghci_gop_child *child, EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer, UINTN src_x, UINTN src_y, UINTN dst_x, UINTN dst_y, UINTN width, UINTN height, UINTN delta);
static EFI_STATUS blt_buffer_to_video(struct ghci_gop_child *child, const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer, UINTN src_x, UINTN src_y, UINTN dst_x, UINTN dst_y, UINTN width, UINTN height, UINTN delta);
static EFI_STATUS blt_video_to_video(struct ghci_gop_child *child, UINTN src_x, UINTN src_y, UINTN dst_x, UINTN dst_y, UINTN width, UINTN height);

/*
 * Initializes the GOP, mode, and zero-length EDID structures of a Display 0
 * child handle from validated boot display geometry.
 */
void
ghci_gop_init_protocol(
	struct ghci_gop_child *child,
	const struct ghci_gop_boot_info *info)
{
	/* Populates the single fixed graphics mode descriptor. */
	child->mode_info.Version = 0U;
	child->mode_info.HorizontalResolution = info->width;
	child->mode_info.VerticalResolution = info->height;
	child->mode_info.PixelFormat = info->pixel_format;
	child->mode_info.PixelInformation.RedMask = 0U;
	child->mode_info.PixelInformation.GreenMask = 0U;
	child->mode_info.PixelInformation.BlueMask = 0U;
	child->mode_info.PixelInformation.ReservedMask = 0U;
	child->mode_info.PixelsPerScanLine = info->stride_pixels;

	/* Populates the active mode header and linear BAR2 framebuffer address. */
	child->mode.MaxMode = 1U;
	child->mode.Mode = 0U;
	child->mode.Info = &child->mode_info;
	child->mode.SizeOfInfo = sizeof(child->mode_info);
	child->mode.FrameBufferBase = info->fb_cpu_base;
	child->mode.FrameBufferSize = (UINTN)info->fb_size;

	/* Binds the GOP method table to the child instance. */
	child->signature = GHCI_GOP_CHILD_SIGNATURE;
	child->gop.QueryMode = ghci_gop_query_mode;
	child->gop.SetMode = ghci_gop_set_mode;
	child->gop.Blt = ghci_gop_blt;
	child->gop.Mode = &child->mode;

	/* Initializes zero-length EDID Discovered and Active protocol structures. */
	child->edid_discovered.SizeOfEdid = 0U;
	child->edid_discovered.Edid = NULL;
	child->edid_active.SizeOfEdid = 0U;
	child->edid_active.Edid = NULL;

	/* Saves geometry fields used on every Blt and SetMode operation. */
	child->fb_offset = info->fb_offset;
	child->fb_size = info->fb_size;
	child->ghci_format = info->ghci_format;
	child->width = info->width;
	child->height = info->height;
	child->stride_bytes = info->stride_bytes;
	child->stride_pixels = info->stride_pixels;
}

/*
 * Clears the entire shadow framebuffer to black and writes every scanline
 * through BAR2.
 */
EFI_STATUS
ghci_gop_clear_screen(
	struct ghci_gop_child *child)
{
	EFI_STATUS status;
	uint64_t total_pixels;
	uint64_t index;
	UINTN row;

	/* Rejects an uninitialized child or missing shadow buffer. */
	if (child == NULL || child->shadow == NULL)
		return EFI_INVALID_PARAMETER;

	/* Zeroes every pixel and stride padding word in the shadow buffer. */
	total_pixels = child->fb_size / 4ULL;
	for (index = 0ULL; index < total_pixels; index++)
		child->shadow[index] = 0U;

	/* Flushes every scanline from the cleared shadow buffer into BAR2. */
	for (row = 0U; row < (UINTN)child->height; row++) {
		status = flush_shadow_span(child, 0U, row, (UINTN)child->stride_pixels);
		if (EFI_ERROR(status))
			return status;
	}

	/* Succeeded: both the shadow buffer and BAR2 framebuffer are black. */
	return EFI_SUCCESS;
}

/*
 * Returns an allocated copy of the mode information structure for Mode 0.
 */
EFI_STATUS EFIAPI
ghci_gop_query_mode(
	EFI_GRAPHICS_OUTPUT_PROTOCOL *self,
	UINT32 mode_number,
	UINTN *size_of_info,
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION **info)
{
	struct ghci_gop_child *child;
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *copy;
	EFI_STATUS status;

	/* Validates required pointers and the owning child state. */
	if (self == NULL || size_of_info == NULL || info == NULL)
		return EFI_INVALID_PARAMETER;
	if (ghci_gop_boot_services == NULL)
		return EFI_DEVICE_ERROR;

	child = child_from_gop(self);
	if (child == NULL)
		return EFI_INVALID_PARAMETER;

	/* Rejects mode numbers outside the single supported boot mode. */
	if (mode_number >= child->mode.MaxMode)
		return EFI_INVALID_PARAMETER;

	/* Allocates the mode information structure returned to the caller. */
	copy = NULL;
	status = ghci_gop_boot_services->AllocatePool(EfiBootServicesData,
						      sizeof(*copy),
						      (void **)&copy);
	if (EFI_ERROR(status) || copy == NULL)
		return EFI_OUT_OF_RESOURCES;

	/* Copies each mode information field into the caller-owned buffer. */
	copy->Version = child->mode_info.Version;
	copy->HorizontalResolution = child->mode_info.HorizontalResolution;
	copy->VerticalResolution = child->mode_info.VerticalResolution;
	copy->PixelFormat = child->mode_info.PixelFormat;
	copy->PixelInformation.RedMask = child->mode_info.PixelInformation.RedMask;
	copy->PixelInformation.GreenMask = child->mode_info.PixelInformation.GreenMask;
	copy->PixelInformation.BlueMask = child->mode_info.PixelInformation.BlueMask;
	copy->PixelInformation.ReservedMask = child->mode_info.PixelInformation.ReservedMask;
	copy->PixelsPerScanLine = child->mode_info.PixelsPerScanLine;

	/* Publishes the allocated mode descriptor and its size. */
	*size_of_info = sizeof(*copy);
	*info = copy;

	/* Succeeded: caller receives the allocated mode information copy. */
	return EFI_SUCCESS;
}

/*
 * Selects Mode 0 by clearing the display and shadow buffer to black without
 * touching display controller registers.
 */
EFI_STATUS EFIAPI
ghci_gop_set_mode(
	EFI_GRAPHICS_OUTPUT_PROTOCOL *self,
	UINT32 mode_number)
{
	struct ghci_gop_child *child;
	EFI_STATUS status;

	/* Validates the protocol instance. */
	child = child_from_gop(self);
	if (child == NULL)
		return EFI_INVALID_PARAMETER;

	/* Rejects any mode number other than the active boot mode 0. */
	if (mode_number >= child->mode.MaxMode)
		return EFI_UNSUPPORTED;

	/* Clears the shadow buffer and BAR2 framebuffer to black. */
	status = ghci_gop_clear_screen(child);
	if (EFI_ERROR(status))
		return status;

	/* Keeps Mode 0 active. */
	child->mode.Mode = mode_number;

	/* Succeeded: Mode 0 is active and cleared to black. */
	return EFI_SUCCESS;
}

/*
 * Performs a UEFI Graphics Output Protocol block transfer using the shadow
 * framebuffer and write-only BAR2 updates.
 */
EFI_STATUS EFIAPI
ghci_gop_blt(
	EFI_GRAPHICS_OUTPUT_PROTOCOL *self,
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer,
	int blt_operation,
	UINTN source_x,
	UINTN source_y,
	UINTN destination_x,
	UINTN destination_y,
	UINTN width,
	UINTN height,
	UINTN delta)
{
	struct ghci_gop_child *child;
	EFI_STATUS status;

	/* Validates the protocol pointer and operation enum range. */
	child = child_from_gop(self);
	if (child == NULL)
		return EFI_INVALID_PARAMETER;
	if (blt_operation < 0 || blt_operation >= EfiGraphicsOutputBltOperationMax)
		return EFI_INVALID_PARAMETER;

	/* Requires a non-null pixel buffer for every operation except VideoToVideo. */
	if (blt_operation != EfiBltVideoToVideo && blt_buffer == NULL)
		return EFI_INVALID_PARAMETER;

	/* Treats a zero-area rectangle as a valid no-op. */
	if (width == 0U || height == 0U)
		return EFI_SUCCESS;

	/* Dispatches the requested block transfer operation. */
	switch (blt_operation) {
	case EfiBltVideoFill:
		status = blt_video_fill(child,
					blt_buffer,
					destination_x,
					destination_y,
					width,
					height);
		break;
	case EfiBltVideoToBltBuffer:
		status = blt_video_to_buffer(child,
					     blt_buffer,
					     source_x,
					     source_y,
					     destination_x,
					     destination_y,
					     width,
					     height,
					     delta);
		break;
	case EfiBltBufferToVideo:
		status = blt_buffer_to_video(child,
					     blt_buffer,
					     source_x,
					     source_y,
					     destination_x,
					     destination_y,
					     width,
					     height,
					     delta);
		break;
	case EfiBltVideoToVideo:
		status = blt_video_to_video(child,
					    source_x,
					    source_y,
					    destination_x,
					    destination_y,
					    width,
					    height);
		break;
	default:
		return EFI_INVALID_PARAMETER;
	}

	/* Propagates any bounds check or PCIe write failure. */
	if (EFI_ERROR(status))
		return status;

	/* Succeeded: the block transfer completed. */
	return EFI_SUCCESS;
}

/* Recovers and validates the owning child context from a GOP interface pointer. */
static struct ghci_gop_child *
child_from_gop(
	EFI_GRAPHICS_OUTPUT_PROTOCOL *self)
{
	struct ghci_gop_child *child;

	/* Rejects a null protocol pointer. */
	if (self == NULL)
		return NULL;

	/* The GOP protocol sits at offset 0 of struct ghci_gop_child. */
	child = (struct ghci_gop_child *)self;
	if (child->signature != GHCI_GOP_CHILD_SIGNATURE)
		return NULL;
	if (child->shadow == NULL || child->pci_io == NULL)
		return NULL;

	/* Succeeded: returns the validated child state pointer. */
	return child;
}

/* Checks whether a rectangle lies entirely inside the active display resolution. */
static int
rect_in_bounds(
	UINTN x,
	UINTN y,
	UINTN width,
	UINTN height,
	uint32_t max_width,
	uint32_t max_height)
{
	/* Rejects widths or heights larger than the screen without overflow. */
	if (width > (UINTN)max_width)
		return 0;
	if (height > (UINTN)max_height)
		return 0;

	/* Rejects origins whose far edge extends beyond the screen. */
	if (x > ((UINTN)max_width - width))
		return 0;
	if (y > ((UINTN)max_height - height))
		return 0;

	/* Succeeded: the rectangle fits inside the framebuffer. */
	return 1;
}

/* Packs a UEFI Blt pixel into the native 32-bit little-endian framebuffer word. */
static uint32_t
pack_fb_pixel(
	uint32_t ghci_format,
	const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *pixel)
{
	uint32_t word;

	/* Packs channels in RGBA byte order for R8G8B8A8_UNORM, else BGRA order. */
	if (ghci_format == GHCI_FMT_R8G8B8A8_UNORM) {
		word = (uint32_t)pixel->Red;
		word |= ((uint32_t)pixel->Green) << 8;
		word |= ((uint32_t)pixel->Blue) << 16;
	} else {
		word = (uint32_t)pixel->Blue;
		word |= ((uint32_t)pixel->Green) << 8;
		word |= ((uint32_t)pixel->Red) << 16;
	}

	/* Succeeded: returns the packed 32-bit framebuffer pixel with reserved byte 0. */
	return word;
}

/* Unpacks a native 32-bit little-endian framebuffer word into a UEFI Blt pixel. */
static void
unpack_fb_pixel(
	uint32_t ghci_format,
	uint32_t word,
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL *pixel)
{
	/* Unpacks channels from RGBA byte order for R8G8B8A8_UNORM, else BGRA order. */
	if (ghci_format == GHCI_FMT_R8G8B8A8_UNORM) {
		pixel->Red = (UINT8)(word & 0xffU);
		pixel->Green = (UINT8)((word >> 8) & 0xffU);
		pixel->Blue = (UINT8)((word >> 16) & 0xffU);
	} else {
		pixel->Blue = (UINT8)(word & 0xffU);
		pixel->Green = (UINT8)((word >> 8) & 0xffU);
		pixel->Red = (UINT8)((word >> 16) & 0xffU);
	}
	pixel->Reserved = 0U;
}

/* Flushes one horizontal span of pixels from the shadow buffer to BAR2. */
static EFI_STATUS
flush_shadow_span(
	struct ghci_gop_child *child,
	UINTN x,
	UINTN y,
	UINTN pixel_count)
{
	uint64_t byte_offset;
	UINTN shadow_index;
	EFI_STATUS status;

	/* Computes the byte offset in BAR2 and word index in the shadow buffer. */
	byte_offset = child->fb_offset +
		      ((uint64_t)y * (uint64_t)child->stride_bytes) +
		      ((uint64_t)x * 4ULL);
	shadow_index = (y * (UINTN)child->stride_pixels) + x;

	/* Writes the modified span through BAR2 as sequential 32-bit writes. */
	status = child->pci_io->Mem.Write(child->pci_io,
					  EfiPciIoWidthUint32,
					  GHCI_GOP_PCI_BAR_LOCAL,
					  byte_offset,
					  pixel_count,
					  &child->shadow[shadow_index]);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	/* Succeeded: the span is written to BAR2. */
	return EFI_SUCCESS;
}

/* Fills a destination rectangle with pixel (0, 0) from BltBuffer. */
static EFI_STATUS
blt_video_fill(
	struct ghci_gop_child *child,
	const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer,
	UINTN dst_x,
	UINTN dst_y,
	UINTN width,
	UINTN height)
{
	int inside;
	uint32_t fill_word;
	UINTN row;
	UINTN col;
	uint32_t *dst_row;
	EFI_STATUS status;

	/* Validates that the destination rectangle fits on screen. */
	inside = rect_in_bounds(dst_x, dst_y, width, height, child->width, child->height);
	if (inside == 0)
		return EFI_INVALID_PARAMETER;

	/* Packs the single fill color once before looping over scanlines. */
	fill_word = pack_fb_pixel(child->ghci_format, blt_buffer);

	/* Fills each row in the shadow buffer and flushes that row span to BAR2. */
	for (row = 0U; row < height; row++) {
		dst_row = &child->shadow[((dst_y + row) * (UINTN)child->stride_pixels) + dst_x];
		for (col = 0U; col < width; col++)
			dst_row[col] = fill_word;

		status = flush_shadow_span(child, dst_x, dst_y + row, width);
		if (EFI_ERROR(status))
			return status;
	}

	/* Succeeded: the destination rectangle is filled. */
	return EFI_SUCCESS;
}

/* Copies a screen rectangle from the shadow framebuffer into BltBuffer. */
static EFI_STATUS
blt_video_to_buffer(
	struct ghci_gop_child *child,
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer,
	UINTN src_x,
	UINTN src_y,
	UINTN dst_x,
	UINTN dst_y,
	UINTN width,
	UINTN height,
	UINTN delta)
{
	int inside;
	UINTN effective_delta;
	UINTN row;
	UINTN col;
	const uint32_t *src_row;
	uint8_t *dst_bytes;
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL *dst_pixel;

	/* Validates that the source rectangle fits on screen. */
	inside = rect_in_bounds(src_x, src_y, width, height, child->width, child->height);
	if (inside == 0)
		return EFI_INVALID_PARAMETER;

	/* Guards pixel byte stride arithmetic against overflow. */
	if (width > (((UINTN)-1) / sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL)))
		return EFI_INVALID_PARAMETER;

	/* Uses packed row width when Delta is zero, otherwise the caller's byte stride. */
	if (delta == 0U) {
		effective_delta = width * sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL);
	} else {
		effective_delta = delta;
	}

	/* Unpacks each row from the system-memory shadow buffer without PCIe reads. */
	for (row = 0U; row < height; row++) {
		src_row = &child->shadow[((src_y + row) * (UINTN)child->stride_pixels) + src_x];
		dst_bytes = ((uint8_t *)blt_buffer) +
			    ((dst_y + row) * effective_delta) +
			    (dst_x * sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL));
		for (col = 0U; col < width; col++) {
			dst_pixel = (EFI_GRAPHICS_OUTPUT_BLT_PIXEL *)(dst_bytes + (col * sizeof(*dst_pixel)));
			unpack_fb_pixel(child->ghci_format, src_row[col], dst_pixel);
		}
	}

	/* Succeeded: the caller buffer holds the requested screen rectangle. */
	return EFI_SUCCESS;
}

/* Copies a rectangle from BltBuffer into the shadow framebuffer and BAR2. */
static EFI_STATUS
blt_buffer_to_video(
	struct ghci_gop_child *child,
	const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer,
	UINTN src_x,
	UINTN src_y,
	UINTN dst_x,
	UINTN dst_y,
	UINTN width,
	UINTN height,
	UINTN delta)
{
	int inside;
	UINTN effective_delta;
	UINTN row;
	UINTN col;
	const uint8_t *src_bytes;
	const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *src_pixel;
	uint32_t *dst_row;
	EFI_STATUS status;

	/* Validates that the destination rectangle fits on screen. */
	inside = rect_in_bounds(dst_x, dst_y, width, height, child->width, child->height);
	if (inside == 0)
		return EFI_INVALID_PARAMETER;

	/* Guards pixel byte stride arithmetic against overflow. */
	if (width > (((UINTN)-1) / sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL)))
		return EFI_INVALID_PARAMETER;

	/* Uses packed row width when Delta is zero, otherwise the caller's byte stride. */
	if (delta == 0U) {
		effective_delta = width * sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL);
	} else {
		effective_delta = delta;
	}

	/* Packs each row into the shadow buffer and flushes that row span to BAR2. */
	for (row = 0U; row < height; row++) {
		src_bytes = ((const uint8_t *)blt_buffer) +
			    ((src_y + row) * effective_delta) +
			    (src_x * sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL));
		dst_row = &child->shadow[((dst_y + row) * (UINTN)child->stride_pixels) + dst_x];
		for (col = 0U; col < width; col++) {
			src_pixel = (const EFI_GRAPHICS_OUTPUT_BLT_PIXEL *)(src_bytes + (col * sizeof(*src_pixel)));
			dst_row[col] = pack_fb_pixel(child->ghci_format, src_pixel);
		}

		status = flush_shadow_span(child, dst_x, dst_y + row, width);
		if (EFI_ERROR(status))
			return status;
	}

	/* Succeeded: the image rectangle is written to the shadow buffer and BAR2. */
	return EFI_SUCCESS;
}

/* Copies one screen rectangle to another in overlap-safe order using the shadow buffer. */
static EFI_STATUS
blt_video_to_video(
	struct ghci_gop_child *child,
	UINTN src_x,
	UINTN src_y,
	UINTN dst_x,
	UINTN dst_y,
	UINTN width,
	UINTN height)
{
	int src_inside;
	int dst_inside;
	UINTN step;
	UINTN row_index;
	UINTN col;
	const uint32_t *src_row;
	uint32_t *dst_row;
	EFI_STATUS status;

	/* Validates that both source and destination rectangles fit on screen. */
	src_inside = rect_in_bounds(src_x, src_y, width, height, child->width, child->height);
	if (src_inside == 0)
		return EFI_INVALID_PARAMETER;
	dst_inside = rect_in_bounds(dst_x, dst_y, width, height, child->width, child->height);
	if (dst_inside == 0)
		return EFI_INVALID_PARAMETER;

	/* Leaves the screen untouched when source and destination coincide. */
	if (src_x == dst_x && src_y == dst_y)
		return EFI_SUCCESS;

	/* Copies rows bottom-to-top when moving downward, otherwise top-to-bottom. */
	for (step = 0U; step < height; step++) {
		if (dst_y > src_y) {
			row_index = (height - 1U) - step;
		} else {
			row_index = step;
		}

		src_row = &child->shadow[((src_y + row_index) * (UINTN)child->stride_pixels) + src_x];
		dst_row = &child->shadow[((dst_y + row_index) * (UINTN)child->stride_pixels) + dst_x];

		/* Copies pixels right-to-left when shifting rightward on the same row. */
		if (dst_y == src_y && dst_x > src_x) {
			for (col = width; col > 0U; col--)
				dst_row[col - 1U] = src_row[col - 1U];
		} else {
			for (col = 0U; col < width; col++)
				dst_row[col] = src_row[col];
		}

		status = flush_shadow_span(child, dst_x, dst_y + row_index, width);
		if (EFI_ERROR(status))
			return status;
	}

	/* Succeeded: the destination rectangle matches the original source rectangle. */
	return EFI_SUCCESS;
}
