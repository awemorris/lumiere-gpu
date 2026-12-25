/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The formats: the table of the formats the GPU has (formats.inc,
 * generated from mk/fmtmodel.py) and the packing of a clear value
 * into a format's bits, with Vulkan's conversions (docs/ghci.md section
 * 8.5) done exactly in integers (the core has no FPU): UNORM and SNORM
 * rounded to nearest even, 16-bit and the packed unsigned floats rounded
 * to nearest even, sRGB to the nearest 8-bit code.
 */

#include "fw.h"

#include "formats.inc"

/* The fp32 bits of 1.0, the exponent mask and a quiet NaN. */
#define FMT_ONE 0x3F800000u
#define FMT_EXP_MASK 0x7F800000u
#define FMT_MANT_MASK 0x007FFFFFu

static uint32_t fmt_unorm(uint32_t bits, uint32_t width);
static uint32_t fmt_snorm(uint32_t bits, uint32_t width);
static uint32_t fmt_srgb(uint32_t bits);
static uint32_t fmt_small_float(uint32_t bits, uint32_t mantissa_bits, int sign);
static uint32_t fmt_e5b9g9r9(const uint32_t *color);
static uint32_t fmt_scale(uint32_t bits, uint64_t factor);
static uint32_t fmt_round_pow2(uint32_t bits, int32_t power);
static int fmt_is_nan(uint32_t bits);
static void fmt_put(uint32_t *raw, uint32_t position, uint32_t width, uint32_t value);

/*
 * Finds a format the GPU has.
 *
 * Returns NULL for a format it does not have (and for 0, no format).
 */
const struct fw_format *
fw_format_find(
	uint32_t format)
{
	uint32_t low;
	uint32_t high;
	uint32_t middle;

	/* A binary search of the table, which is in VkFormat order. */
	low = 0;
	high = sizeof(fw_formats) / sizeof(fw_formats[0]);
	while (low < high) {
		middle = (low + high) / 2u;
		if (fw_formats[middle].format == format)
			return &fw_formats[middle];
		if (fw_formats[middle].format < format) {
			low = middle + 1u;
		} else {
			high = middle;
		}
	}

	/* The GPU does not have the format. */
	return NULL;
}

/*
 * Packs a colour clear value (VkClearColorValue's four words: floats for
 * the normalized and float formats, integers for the integer formats)
 * into a texel's bits, raw[0] the lowest word.
 *
 * Returns 0, or -1 for a format without colour (or one the GPU lacks).
 */
int
fw_format_pack_color(
	uint32_t format,
	const uint32_t *color,
	uint32_t *raw)
{
	const struct fw_format *info;
	uint32_t component;
	uint32_t width;
	uint32_t value;

	/* The format's description; depth, stencil and blocks have no colour bits. */
	info = fw_format_find(format);
	if (info == NULL || (info->flags & (FW_FMT_DEPTH | FW_FMT_STENCIL | FW_FMT_BLOCK)) != 0)
		return -1;

	/* Starts from zero bits. */
	raw[0] = 0;
	raw[1] = 0;
	raw[2] = 0;
	raw[3] = 0;

	/* The shared exponent format packs its three components together. */
	if (info->type == FW_FMT_E5) {
		raw[0] = fmt_e5b9g9r9(color);
		return 0;
	}

	/* Each component the format has. */
	for (component = 0; component < info->components; component++) {
		width = info->comp[component].width;
		switch (info->type) {
		case FW_FMT_UNORM:
			value = fmt_unorm(color[component], width);
			break;
		case FW_FMT_SNORM:
			value = fmt_snorm(color[component], width);
			break;
		case FW_FMT_SRGB:
			value = fmt_unorm(color[component], 8);
			if (component < 3u)
				value = fmt_srgb(color[component]);
			break;
		case FW_FMT_SFLOAT:
			value = color[component];
			if (width == 16u)
				value = fmt_small_float(color[component], 10, 1);
			break;
		case FW_FMT_UFLOAT:
			value = fmt_small_float(color[component], width - 5u, 0);
			break;
		default:
			/* UINT and SINT keep the integer's low bits. */
			value = color[component];
			break;
		}
		fmt_put(raw, info->comp[component].position, width, value);
	}

	/* Succeeded: the texel's bits. */
	return 0;
}

/*
 * Packs a depth (fp32 bits) and a stencil value into a depth/stencil
 * texel's bits; `aspects` says which are written (VkImageAspectFlags:
 * [1] depth, [2] stencil), and `keep` gets the BLT_OP KEEP mask of the
 * bytes not written (D24_UNORM_S8_UINT only).
 *
 * Returns 0, or -1 for a format that is not depth/stencil.
 */
int
fw_format_pack_depth(
	uint32_t format,
	uint32_t depth,
	uint32_t stencil,
	uint32_t aspects,
	uint32_t *raw,
	uint32_t *keep)
{
	uint32_t value;

	/* Depth is clamped to [0, 1] for the UNORM formats (Vulkan's clear rule). */
	value = 0;
	*keep = 0;
	switch (format) {
	case FW_VK_FORMAT_D16_UNORM:
		value = fmt_unorm(depth, 16);
		break;
	case FW_VK_FORMAT_X8_D24_UNORM_PACK32:
		value = fmt_unorm(depth, 24);
		break;
	case FW_VK_FORMAT_D32_SFLOAT:
		value = depth;
		break;
	case FW_VK_FORMAT_D24_UNORM_S8_UINT:
		value = fmt_unorm(depth, 24) | (stencil & 0xFFu) << 24;
		if ((aspects & FW_ASPECT_DEPTH) == 0)
			*keep |= 0x7u;
		if ((aspects & FW_ASPECT_STENCIL) == 0)
			*keep |= 0x8u;
		break;
	default:
		return -1;
	}

	/* Succeeded: the texel's bits (zero upper words so callers never leak stack). */
	raw[0] = value;
	raw[1] = 0u;
	raw[2] = 0u;
	raw[3] = 0u;
	return 0;
}

/* RNE(clamp01(f) x (2^w - 1)); NaN and negative values (and -0) give 0. */
static uint32_t
fmt_unorm(
	uint32_t bits,
	uint32_t width)
{
	uint32_t maximum;

	/* The code of 1.0. */
	maximum = 0xFFFFFFFFu >> (32u - width);

	/* NaN and the negative values. */
	if (fmt_is_nan(bits) || (bits >> 31) != 0)
		return 0;

	/* 1.0 and above saturate. */
	if (bits >= FMT_ONE)
		return maximum;

	/* Succeeded: the scaled value. */
	return fmt_scale(bits, maximum);
}

/* RNE(clamp(f, -1, 1) x (2^(w-1) - 1)) in w bits; NaN gives 0. */
static uint32_t
fmt_snorm(
	uint32_t bits,
	uint32_t width)
{
	uint32_t maximum;
	uint32_t magnitude;
	uint32_t mask;

	/* The code of 1.0 and the field's bits. */
	maximum = 0xFFFFFFFFu >> (33u - width);
	mask = 0xFFFFFFFFu >> (32u - width);

	/* NaN. */
	if (fmt_is_nan(bits))
		return 0;

	/* The magnitude, saturated at 1.0. */
	if ((bits & 0x7FFFFFFFu) >= FMT_ONE) {
		magnitude = maximum;
	} else {
		magnitude = fmt_scale(bits & 0x7FFFFFFFu, maximum);
	}

	/* Negative values in two's complement. */
	if ((bits >> 31) != 0)
		return (0u - magnitude) & mask;

	/* Succeeded: the code. */
	return magnitude;
}

/* The nearest 8-bit sRGB code of a linear value: the thresholds at or below it. */
static uint32_t
fmt_srgb(
	uint32_t bits)
{
	uint32_t low;
	uint32_t high;
	uint32_t middle;

	/* NaN, the negative values and -0 give 0. */
	if (fmt_is_nan(bits) || (bits >> 31) != 0)
		return 0;

	/* The count of thresholds <= x; positive floats order as integers. */
	low = 0;
	high = 255;
	while (low < high) {
		middle = (low + high) / 2u;
		if (fw_srgb_thr[middle] <= bits) {
			low = middle + 1u;
		} else {
			high = middle;
		}
	}

	/* Succeeded: the code. */
	return low;
}

/*
 * A float of 5 exponent bits (bias 15) and `mantissa_bits`, rounded to
 * nearest even: binary16 (signed), or the 11- and 10-bit unsigned floats
 * of B10G11R11 (negative values give 0).  Denormals are kept; overflow
 * gives infinity; NaN gives a quiet NaN.
 */
static uint32_t
fmt_small_float(
	uint32_t bits,
	uint32_t mantissa_bits,
	int sign)
{
	uint32_t sign_bit;
	uint32_t exponent;
	uint32_t mantissa;
	uint32_t infinity;
	uint32_t shift;
	uint32_t result;
	uint32_t rest;
	uint32_t half;
	int32_t biased;

	/* The fields of the fp32 and of the result. */
	sign_bit = 0;
	if (sign && (bits >> 31) != 0)
		sign_bit = 1u << (5u + mantissa_bits);
	exponent = (bits >> 23) & 0xFFu;
	mantissa = bits & FMT_MANT_MASK;
	infinity = 0x1Fu << mantissa_bits;

	/* NaN: a quiet NaN of the format. */
	if (exponent == 0xFFu && mantissa != 0)
		return sign_bit | infinity | 1u << (mantissa_bits - 1u);

	/* An unsigned format clamps negative values (and -0) to 0. */
	if (!sign && (bits >> 31) != 0)
		return 0;

	/* Infinity. */
	if (exponent == 0xFFu)
		return sign_bit | infinity;

	/* Zero and the fp32 denormals (far below the result's smallest). */
	if (exponent == 0)
		return sign_bit;

	/* The value is 1.m x 2^(exponent - 127); the result's biased exponent. */
	mantissa |= 1u << 23;
	biased = (int32_t)exponent - 127 + 15;

	/* The bits shifted out: a normal result keeps mantissa_bits, a denormal fewer. */
	shift = 23u - mantissa_bits;
	if (biased <= 0) {
		if (biased < -24)
			return sign_bit;
		shift += (uint32_t)(1 - biased);
		biased = 0;
	}

	/* Below half of the smallest denormal: zero. */
	if (shift >= 25u)
		return sign_bit;

	/* Rounds to nearest even; a carry may reach the next exponent. */
	result = mantissa >> shift;
	rest = mantissa & ((1u << shift) - 1u);
	half = 1u << (shift - 1u);
	if (rest > half || (rest == half && (result & 1u) != 0))
		result++;

	/* A normal result: the hidden bit becomes the exponent's increment. */
	if (biased > 0) {
		result += ((uint32_t)biased - 1u) << mantissa_bits;
	}

	/* Overflow. */
	if (result >= infinity)
		return sign_bit | infinity;

	/* Succeeded: the float's bits. */
	return sign_bit | result;
}

/*
 * E5B9G9R9_UFLOAT_PACK32 from R, G, B (Vulkan's shared exponent
 * conversion: the components clamped to [0, 65408], the exponent from the
 * largest, each mantissa floor(c / 2^(exponent - 24) + 0.5)).
 */
static uint32_t
fmt_e5b9g9r9(
	const uint32_t *color)
{
	uint32_t component[3];
	uint32_t largest;
	uint32_t exponent;
	uint32_t index;
	uint32_t mantissa[3];
	int32_t shared;
	int32_t floor_log2;

	/* Clamps each to [0, 65408] (NaN to 0): 65408 is 0x477F8000. */
	largest = 0;
	for (index = 0; index < 3u; index++) {
		component[index] = color[index];
		if (fmt_is_nan(component[index]) || (component[index] >> 31) != 0)
			component[index] = 0;
		if (component[index] > 0x477F8000u)
			component[index] = 0x477F8000u;
		if (component[index] > largest)
			largest = component[index];
	}

	/* The shared exponent: max(-16, floor(log2(max))) + 16, bias 15, 9 mantissa bits. */
	exponent = (largest >> 23) & 0xFFu;
	floor_log2 = (int32_t)exponent - 127;
	if (largest == 0 || floor_log2 < -16)
		floor_log2 = -16;
	shared = floor_log2 + 1 + 15;

	/* The largest's mantissa at that exponent: 512 means one more exponent. */
	mantissa[0] = fmt_round_pow2(largest, 24 - shared);
	if (mantissa[0] == 512u)
		shared++;

	/* Each component: floor(c / 2^(shared - 15 - 9) + 0.5). */
	for (index = 0; index < 3u; index++)
		mantissa[index] = fmt_round_pow2(component[index], 24 - shared);

	/* Succeeded: R, G, B and the exponent. */
	return mantissa[0] | mantissa[1] << 9 | mantissa[2] << 18 | (uint32_t)shared << 27;
}

/*
 * RNE(f x factor) for a finite fp32 f in [0, 1): f is m x 2^(e - 150),
 * so the product is (m x factor) >> (150 - e), rounded.
 */
static uint32_t
fmt_scale(
	uint32_t bits,
	uint64_t factor)
{
	uint64_t product;
	uint64_t rest;
	uint64_t half;
	uint64_t result;
	uint32_t exponent;
	uint32_t mantissa;
	uint32_t shift;

	/* The mantissa with its hidden bit; denormals have none and exponent 1. */
	exponent = (bits >> 23) & 0xFFu;
	mantissa = bits & FMT_MANT_MASK;
	if (exponent == 0) {
		exponent = 1;
	} else {
		mantissa |= 1u << 23;
	}

	/* A value below 2^-64 of the factor rounds to 0. */
	shift = 150u - exponent;
	if (shift >= 64u)
		return 0;

	/* The product, shifted with rounding to nearest even. */
	product = (uint64_t)mantissa * factor;
	result = product >> shift;
	rest = product & (((uint64_t)1 << shift) - 1u);
	half = (uint64_t)1 << (shift - 1u);
	if (rest > half || (rest == half && (result & 1u) != 0))
		result++;

	/* Succeeded: the rounded product. */
	return (uint32_t)result;
}

/*
 * floor(f x 2^power + 0.5) for a finite fp32 f >= 0 (the shared exponent's
 * rounding); f is m x 2^(e - 150).
 */
static uint32_t
fmt_round_pow2(
	uint32_t bits,
	int32_t power)
{
	uint32_t exponent;
	uint32_t mantissa;
	int32_t shift;

	/* The mantissa with its hidden bit; denormals have none and exponent 1. */
	exponent = (bits >> 23) & 0xFFu;
	mantissa = bits & FMT_MANT_MASK;
	if (exponent == 0) {
		exponent = 1;
	} else {
		mantissa |= 1u << 23;
	}

	/* A left shift: the value is an integer already. */
	shift = 150 - (int32_t)exponent - power;
	if (shift <= 0)
		return mantissa << (uint32_t)(-shift);

	/* Far below one half: zero. */
	if (shift >= 26)
		return 0;

	/* Succeeded: half added, then the fraction dropped. */
	return (uint32_t)(((uint64_t)mantissa + ((uint64_t)1 << (shift - 1))) >> shift);
}

/* Reports whether fp32 bits are a NaN. */
static int
fmt_is_nan(
	uint32_t bits)
{
	/* All exponent bits and a mantissa. */
	if ((bits & FMT_EXP_MASK) == FMT_EXP_MASK && (bits & FMT_MANT_MASK) != 0)
		return 1;

	/* A number or an infinity. */
	return 0;
}

/* Puts a component's value into the texel's 128 bits at its position. */
static void
fmt_put(
	uint32_t *raw,
	uint32_t position,
	uint32_t width,
	uint32_t value)
{
	uint32_t word;
	uint32_t shift;

	/* The value's own bits only. */
	if (width < 32u)
		value &= (1u << width) - 1u;

	/* The word and the shift; a component never spans two words. */
	word = position / 32u;
	shift = position % 32u;
	raw[word] |= value << shift;
}

static uint32_t
fmt_get(
	const uint32_t *raw,
	uint32_t position,
	uint32_t width)
{
	uint32_t word = position / 32u;
	uint32_t shift = position % 32u;
	uint32_t val = raw[word] >> shift;
	if (width < 32u)
		val &= (1u << width) - 1u;
	return val;
}

static uint32_t
fmt_q16_to_f32(
	int32_t q16)
{
	uint32_t bits;
	uint32_t exp;
	if (q16 == 0)
		return 0u;
	bits = fw_f32_from_int(q16);
	exp = (bits >> 23) & 0xFFu;
	if (exp > 16u)
		bits -= (16u << 23);
	else
		bits = 0u;
	return bits;
}

static uint32_t
fmt_f16_to_f32(
	uint32_t h)
{
	uint32_t sign = (h & 0x8000u) << 16;
	uint32_t exp = (h >> 10) & 0x1Fu;
	uint32_t mant = h & 0x3FFu;
	if (exp == 0u) {
		if (mant == 0u)
			return sign;
		while ((mant & 0x400u) == 0u) {
			mant <<= 1;
			exp--;
		}
		mant &= 0x3FFu;
		return sign | ((127u - 14u + exp) << 23) | (mant << 13);
	}
	if (exp == 31u)
		return sign | 0x7F800000u | (mant << 13);
	return sign | ((exp + (127u - 15u)) << 23) | (mant << 13);
}

/* Exact IEC 61966-2-1 sRGB 8-bit -> IEEE-754 fp32 linear EOTF LUT (0/256 round-trip error). */
static const uint32_t fmt_srgb_f32[256] = {
	0x00000000u, 0x399F22B4u, 0x3A1F22B4u, 0x3A6EB40Eu, 0x3A9F22B4u, 0x3AC6EB61u, 0x3AEEB40Eu, 0x3B0B3E5Du,
	0x3B1F22B4u, 0x3B33070Au, 0x3B46EB61u, 0x3B5B518Eu, 0x3B70F18Fu, 0x3B83E1C6u, 0x3B8FE616u, 0x3B9C87FDu,
	0x3BA9C9B6u, 0x3BB7AD6Fu, 0x3BC6354Au, 0x3BD56360u, 0x3BE539C1u, 0x3BF5BA71u, 0x3C0373B6u, 0x3C0C6153u,
	0x3C15A705u, 0x3C1F45BEu, 0x3C293E6Bu, 0x3C3391F7u, 0x3C3E4149u, 0x3C494D44u, 0x3C54B6C9u, 0x3C607EB4u,
	0x3C6CA5DFu, 0x3C792D22u, 0x3C830AA9u, 0x3C89AF9Fu, 0x3C9085DCu, 0x3C978DC6u, 0x3C9EC7C2u, 0x3CA63433u,
	0x3CADD37Du, 0x3CB5A602u, 0x3CBDAC21u, 0x3CC5E63Au, 0x3CCE54ACu, 0x3CD6F7D5u, 0x3CDFD010u, 0x3CE8DDBAu,
	0x3CF2212Du, 0x3CFB9AC3u, 0x3D02A56Au, 0x3D0798DDu, 0x3D0CA7E6u, 0x3D11D2AFu, 0x3D171964u, 0x3D1C7C30u,
	0x3D21FB3Cu, 0x3D2796B2u, 0x3D2D4EBBu, 0x3D332381u, 0x3D39152Bu, 0x3D3F23E4u, 0x3D454FD2u, 0x3D4B991Du,
	0x3D51FFECu, 0x3D588468u, 0x3D5F26B6u, 0x3D65E6FDu, 0x3D6CC563u, 0x3D73C20Eu, 0x3D7ADD24u, 0x3D810B65u,
	0x3D84B793u, 0x3D88732Eu, 0x3D8C3E48u, 0x3D9018F4u, 0x3D940344u, 0x3D97FD49u, 0x3D9C0715u, 0x3DA020BAu,
	0x3DA44A4Au, 0x3DA883D6u, 0x3DACCD6Fu, 0x3DB12727u, 0x3DB5910Fu, 0x3DBA0B38u, 0x3DBE95B3u, 0x3DC33090u,
	0x3DC7DBE0u, 0x3DCC97B4u, 0x3DD1641Du, 0x3DD6412Bu, 0x3DDB2EEEu, 0x3DE02D76u, 0x3DE53CD4u, 0x3DEA5D18u,
	0x3DEF8E51u, 0x3DF4D090u, 0x3DFA23E5u, 0x3DFF885Eu, 0x3E027F06u, 0x3E05427Fu, 0x3E080EA2u, 0x3E0AE377u,
	0x3E0DC104u, 0x3E10A753u, 0x3E13966Au, 0x3E168E51u, 0x3E198F0Fu, 0x3E1C98ACu, 0x3E1FAB30u, 0x3E22C6A1u,
	0x3E25EB07u, 0x3E29186Au, 0x3E2C4ED0u, 0x3E2F8E42u, 0x3E32D6C5u, 0x3E362862u, 0x3E39831Fu, 0x3E3CE703u,
	0x3E405417u, 0x3E43CA60u, 0x3E4749E6u, 0x3E4AD2AFu, 0x3E4E64C3u, 0x3E520029u, 0x3E55A4E7u, 0x3E595305u,
	0x3E5D0A89u, 0x3E60CB7Au, 0x3E6495DFu, 0x3E6869BEu, 0x3E6C471Fu, 0x3E702E07u, 0x3E741E7Eu, 0x3E78188Bu,
	0x3E7C1C33u, 0x3E8014BFu, 0x3E822039u, 0x3E84308Bu, 0x3E8645B8u, 0x3E885FC3u, 0x3E8A7EB0u, 0x3E8CA281u,
	0x3E8ECB3Bu, 0x3E90F8DFu, 0x3E932B72u, 0x3E9562F6u, 0x3E979F6Fu, 0x3E99E0E0u, 0x3E9C274Cu, 0x3E9E72B6u,
	0x3EA0C321u, 0x3EA31890u, 0x3EA57307u, 0x3EA7D288u, 0x3EAA3716u, 0x3EACA0B6u, 0x3EAF0F68u, 0x3EB18332u,
	0x3EB3FC15u, 0x3EB67A14u, 0x3EB8FD34u, 0x3EBB8576u, 0x3EBE12DEu, 0x3EC0A56Eu, 0x3EC33D2Au, 0x3EC5DA14u,
	0x3EC87C30u, 0x3ECB2380u, 0x3ECDD008u, 0x3ED081CAu, 0x3ED338C9u, 0x3ED5F508u, 0x3ED8B68Au, 0x3EDB7D52u,
	0x3EDE4963u, 0x3EE11ABFu, 0x3EE3F169u, 0x3EE6CD65u, 0x3EE9AEB5u, 0x3EEC955Bu, 0x3EEF815Cu, 0x3EF272B8u,
	0x3EF56974u, 0x3EF86593u, 0x3EFB6716u, 0x3EFE6E00u, 0x3F00BD2Bu, 0x3F02460Cu, 0x3F03D1A5u, 0x3F055FF7u,
	0x3F06F104u, 0x3F0884CDu, 0x3F0A1B54u, 0x3F0BB499u, 0x3F0D509Fu, 0x3F0EEF65u, 0x3F1090EFu, 0x3F12353Du,
	0x3F13DC50u, 0x3F15862Au, 0x3F1732CCu, 0x3F18E237u, 0x3F1A946Eu, 0x3F1C4970u, 0x3F1E0140u, 0x3F1FBBDEu,
	0x3F21794Du, 0x3F23398Cu, 0x3F24FC9Fu, 0x3F26C285u, 0x3F288B41u, 0x3F2A56D2u, 0x3F2C253Cu, 0x3F2DF67Fu,
	0x3F2FCA9Cu, 0x3F31A194u, 0x3F337B6Au, 0x3F35581Du, 0x3F3737B0u, 0x3F391A24u, 0x3F3AFF7Au, 0x3F3CE7B2u,
	0x3F3ED2CFu, 0x3F40C0D2u, 0x3F42B1BCu, 0x3F44A58Eu, 0x3F469C49u, 0x3F4895EFu, 0x3F4A9280u, 0x3F4C91FFu,
	0x3F4E946Cu, 0x3F5099C9u, 0x3F52A216u, 0x3F54AD56u, 0x3F56BB88u, 0x3F58CCAFu, 0x3F5AE0CCu, 0x3F5CF7DFu,
	0x3F5F11EAu, 0x3F612EEFu, 0x3F634EEEu, 0x3F6571E9u, 0x3F6797E0u, 0x3F69C0D5u, 0x3F6BECCAu, 0x3F6E1BBFu,
	0x3F704DB5u, 0x3F7282AEu, 0x3F74BAABu, 0x3F76F5AEu, 0x3F7933B6u, 0x3F7B74C6u, 0x3F7DB8DEu, 0x3F800000u,
};

static uint32_t
fmt_small_float_to_f32(uint32_t v, uint32_t mant_bits)
{
	uint32_t exp = (v >> mant_bits) & 0x1Fu;
	uint32_t mant = v & ((1u << mant_bits) - 1u);
	uint32_t shift = 23u - mant_bits;

	if (exp == 0u) {
		uint32_t e = 127u - 15u + 1u;
		if (mant == 0u)
			return 0u;
		mant <<= shift;
		while ((mant & (1u << 23)) == 0u) {
			mant <<= 1;
			e--;
		}
		return (e << 23) | (mant & 0x7FFFFFu);
	}
	if (exp == 0x1Fu)
		return 0x7F800000u | (mant << shift);
	return ((exp + (127u - 15u)) << 23) | (mant << shift);
}

int
fw_format_unpack_color(
	uint32_t format,
	const uint32_t *raw,
	uint32_t *color)
{
	const struct fw_format *info;
	uint32_t c;

	info = fw_format_find(format);
	if (info == NULL || (info->flags & (FW_FMT_DEPTH | FW_FMT_STENCIL | FW_FMT_BLOCK)) != 0u)
		return -1;

	color[0] = 0u;
	color[1] = 0u;
	color[2] = 0u;
	color[3] = (info->type == FW_FMT_UINT || info->type == FW_FMT_SINT) ? 1u : 0x3F800000u;

	if (info->type == FW_FMT_E5) {
		uint32_t exp_sh = (raw[0] >> 27) & 0x1Fu;
		for (c = 0u; c < 3u; c++) {
			uint32_t m = (raw[0] >> (9u * c)) & 0x1FFu;
			int32_t e = (int32_t)exp_sh + 112;
			if (m == 0u) {
				color[c] = 0u;
				continue;
			}
			while ((m & (1u << 9)) == 0u) {
				m <<= 1;
				e--;
			}
			color[c] = ((uint32_t)e << 23) | ((m & 0x1FFu) << 14);
		}
		return 0;
	}

	for (c = 0u; c < info->components; c++) {
		uint32_t w = info->comp[c].width;
		uint32_t v = fmt_get(raw, info->comp[c].position, w);
		switch (info->type) {
		case FW_FMT_UNORM: {
			uint32_t maxv = (w < 32u) ? ((1u << w) - 1u) : 0xFFFFFFFFu;
			int32_t q16 = (maxv == 0u) ? 0 : (int32_t)(((uint64_t)v * 65536ull + (maxv >> 1)) / maxv);
			color[c] = fmt_q16_to_f32(q16);
			break;
		}
		case FW_FMT_SNORM: {
			uint32_t sign_bit = 1u << (w - 1u);
			int32_t sv = (v & sign_bit) ? (int32_t)(v | ~(sign_bit - 1u)) : (int32_t)v;
			int32_t maxv = (int32_t)(sign_bit - 1u);
			int32_t q16 = (sv <= -maxv) ? -65536 : ((sv * 65536) / maxv);
			color[c] = fmt_q16_to_f32(q16);
			break;
		}
		case FW_FMT_SRGB:
			if (c < 3u)
				color[c] = fmt_srgb_f32[v & 0xFFu];
			else
				color[c] = fmt_q16_to_f32((int32_t)((v * 65536u + 127u) / 255u));
			break;
		case FW_FMT_SFLOAT:
			color[c] = (w == 16u) ? fmt_f16_to_f32(v) : v;
			break;
		case FW_FMT_UFLOAT:
			color[c] = fmt_small_float_to_f32(v, w - 5u);
			break;
		case FW_FMT_SINT: {
			uint32_t sign_bit = 1u << (w - 1u);
			color[c] = (v & sign_bit) ? (v | ~(sign_bit - 1u)) : v;
			break;
		}
		default:
			color[c] = v;
			break;
		}
	}
	return 0;
}

/*
 * Gives the blitter's RESOLVE average mode for a colour format
 * (spec/ghci-v003.md / atg_blt_rsv.v).  Returns 2 (sample 0) for
 * unsupported widths or integer formats.
 */
uint32_t
fw_resolve_average(
	uint32_t format)
{
	const struct fw_format *info;

	if (format == FW_VK_FORMAT_R5G6B5_UNORM_PACK16)
		return 1u;
	if (format == 8u)	/* A1R5G5B5_UNORM_PACK16 */
		return 7u;
	if (format == 64u)	/* A2B10G10R10_UNORM_PACK32 */
		return 6u;

	info = fw_format_find(format);
	if (info == NULL)
		return 2u;
	if (info->type == FW_FMT_UNORM) {
		if (info->bytes <= 4u && info->comp[0].width == 8u)
			return 0u;
		return 2u;
	}
	if (info->type == FW_FMT_SRGB)
		return (info->bytes == 4u) ? 3u : 2u;
	if (info->type == FW_FMT_SFLOAT)
		return (info->comp[0].width == 16u) ? 4u : 5u;
	return 2u;
}
