// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// GhciFormat codes (ghci-1.1.md section 8.5.1) that a buffer can carry, and the
// facts about them that do not depend on the unit that reads them.

// Undefined format; as a vertex attribute, a disabled slot.
pub const NONE = u8:0x00;

pub const A2B10G10R10_UNORM_P32 = u8:0x04;
pub const B10G11R11_UFLOAT_P32 = u8:0x06;

pub const R8_UNORM = u8:0x10;
pub const R8_SNORM = u8:0x11;
pub const R8_UINT = u8:0x12;
pub const R8_SINT = u8:0x13;

pub const R8G8_UNORM = u8:0x18;
pub const R8G8_SNORM = u8:0x19;
pub const R8G8_UINT = u8:0x1a;
pub const R8G8_SINT = u8:0x1b;

pub const R8G8B8A8_UNORM = u8:0x20;
pub const R8G8B8A8_SNORM = u8:0x21;
pub const R8G8B8A8_UINT = u8:0x22;
pub const R8G8B8A8_SINT = u8:0x23;

pub const B8G8R8A8_UNORM = u8:0x28;

pub const R16_UNORM = u8:0x30;
pub const R16_SNORM = u8:0x31;
pub const R16_UINT = u8:0x32;
pub const R16_SINT = u8:0x33;
pub const R16_SFLOAT = u8:0x34;

pub const R16G16_UNORM = u8:0x38;
pub const R16G16_SNORM = u8:0x39;
pub const R16G16_UINT = u8:0x3a;
pub const R16G16_SINT = u8:0x3b;
pub const R16G16_SFLOAT = u8:0x3c;

pub const R16G16B16A16_UNORM = u8:0x40;
pub const R16G16B16A16_SNORM = u8:0x41;
pub const R16G16B16A16_UINT = u8:0x42;
pub const R16G16B16A16_SINT = u8:0x43;
pub const R16G16B16A16_SFLOAT = u8:0x44;

pub const R32_UINT = u8:0x52;
pub const R32_SINT = u8:0x53;
pub const R32_SFLOAT = u8:0x54;

pub const R32G32_UINT = u8:0x5a;
pub const R32G32_SINT = u8:0x5b;
pub const R32G32_SFLOAT = u8:0x5c;

pub const R32G32B32_UINT = u8:0x62;
pub const R32G32B32_SINT = u8:0x63;
pub const R32G32B32_SFLOAT = u8:0x64;

pub const R32G32B32A32_UINT = u8:0x6a;
pub const R32G32B32A32_SINT = u8:0x6b;
pub const R32G32B32A32_SFLOAT = u8:0x6c;

// How the bits of a component become a 32-bit register value.
pub enum NumericType : u3 {
    UNORM = 0,
    SNORM = 1,
    UINT = 2,
    SINT = 3,
    FLOAT = 4,
}

// Numeric type of an array format 0x10..0x6f: the low 3 bits of the code
// (section 8.5.1, "8-slot group stride").  Code 4 of an 8-bit group is SRGB,
// which no buffer format uses; the caller excludes it.
pub fn array_numeric_type(format: u8) -> NumericType {
    match format as u3 {
        u3:0 => NumericType::UNORM,
        u3:1 => NumericType::SNORM,
        u3:2 => NumericType::UINT,
        u3:3 => NumericType::SINT,
        _ => NumericType::FLOAT,
    }
}

#[test]
fn array_numeric_type_test() {
    assert_eq(array_numeric_type(R8_UNORM), NumericType::UNORM);
    assert_eq(array_numeric_type(B8G8R8A8_UNORM), NumericType::UNORM);
    assert_eq(array_numeric_type(R16G16_SNORM), NumericType::SNORM);
    assert_eq(array_numeric_type(R32G32B32_UINT), NumericType::UINT);
    assert_eq(array_numeric_type(R32G32B32A32_SINT), NumericType::SINT);
    assert_eq(array_numeric_type(R16_SFLOAT), NumericType::FLOAT);
    assert_eq(array_numeric_type(R32_SFLOAT), NumericType::FLOAT);
}
