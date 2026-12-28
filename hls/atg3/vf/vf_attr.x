// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Vertex attributes: decoding of the STATE words of a slot, and the address and
// range of each element.
//
// Element n of a slot is at base + stride * n, where n is the instance index for
// a per-instance slot and else the vertex index (ghci-1.1.md section 7.3,
// "Element Selection").  It is outside the binding when its last byte is, that
// is, when stride * n + element size > limit; this is computed without wrapping
// ("Out-of-Bounds Vertex Fetch").  The CP firmware has put the attribute offset
// into base and limit and has resolved the stride (atg3.md section 5.2, STATE).

import std;
import vf.vf_convert;
import vf.vf_types;

type AttrSlot = vf_types::AttrSlot;

// (2^32 - 1) * 4095 + 16 < 2^44.
pub const REL_W = u32:44;

// What to do for one element.
pub enum ElementSource : u2 {
    MEMORY = 0,
    OUT_OF_RANGE = 1,
    NOT_FETCHABLE = 2,  // The format has no VERTEX_BUFFER capability.
}

// `address` and `bytes` have meaning only for MEMORY.
pub struct ElementPlan { source: ElementSource, address: u64, bytes: u5 }

// Words ATTR_BASE_HI:ATTR_BASE, ATTR_DESC, ATTR_DST and ATTR_LIMIT.
pub fn decode_attribute(base: u64, desc: u32, dst: u32, limit: u32) -> AttrSlot {
    AttrSlot {
        enable: dst != u32:0,
        base,
        stride: desc[0:12],
        per_instance: desc[20:21],
        divisor: desc[24:32],
        first_reg: dst[0:6],
        components: (dst[6:8] as u3) + u3:1,
        format: dst[24:32],
        check: desc[21:22],
        limit,
    }
}

// Byte offset of element n from element 0.
pub fn element_offset(n: u32, stride: u12) -> uN[REL_W] { std::umul(n, stride) }

pub fn element_in_range(slot: AttrSlot, rel: uN[REL_W], bytes: u5) -> bool {
    slot.check == u1:0 || rel + (bytes as uN[REL_W]) <= (slot.limit as uN[REL_W])
}

// Element of a per-instance slot.  With divisor d it advances every d instances
// from that of first_instance, and with 0 it stays there.
pub fn instance_element(instance_index: u32, first_instance: u32, divisor: u8) -> u32 {
    let instance = instance_index - first_instance;
    first_instance +
    (if divisor == u8:0 { u32:0 } else { instance / (divisor as u32) })
}

pub fn plan_element
    (slot: AttrSlot, vertex_index: u32, instance_index: u32, first_instance: u32) -> ElementPlan {
    let n = if slot.per_instance == u1:1 {
        instance_element(instance_index, first_instance, slot.divisor)
    } else {
        vertex_index
    };
    let rel = element_offset(n, slot.stride);
    let info = vf_convert::vertex_format_info(slot.format);
    ElementPlan {
        source: if info.supported == u1:0 {
            ElementSource::NOT_FETCHABLE
        } else if element_in_range(slot, rel, info.bytes) {
            ElementSource::MEMORY
        } else {
            ElementSource::OUT_OF_RANGE
        },
        address: slot.base + (rel as u64),
        bytes: info.bytes,
    }
}

// Bit i is set when slot i loads registers.
pub fn enabled_slots(attrs: AttrSlot[vf_types::NUM_ATTRS]) -> u16 {
    for (i, mask) in u32:0..vf_types::NUM_ATTRS {
        mask | ((attrs[i].enable as u16) << i)
    }(u16:0)
}

#[test]
fn decode_attribute_test() {
    // Stride 4095, per instance, checked, divisor 1; format 0x64, 3 components
    // from r57; 2^32 - 1 bytes.
    let slot =
        decode_attribute(u64:0x12_3456_789a, u32:0x0130_0fff, u32:0x6400_00b9, u32:0xffff_ffff);
    assert_eq(
        slot,
        AttrSlot {
            enable: u1:1,
            base: u64:0x12_3456_789a,
            stride: u12:4095,
            per_instance: u1:1,
            divisor: u8:1,
            first_reg: u6:57,
            components: u3:3,
            format: u8:0x64,
            check: u1:1,
            limit: u32:0xffff_ffff,
        });
    // The word 0 disables; R8_UNORM into r0 does not look like it.
    assert_eq(decode_attribute(u64:0, u32:0, u32:0, u32:0).enable, u1:0);
    let first = decode_attribute(u64:0, u32:4, u32:0x1000_0000, u32:0);
    assert_eq((first.enable, first.components, first.check), (u1:1, u3:1, u1:0));
    let attrs = update(update(zero!<AttrSlot[16]>(), u32:0, first), u32:15, slot);
    assert_eq(enabled_slots(attrs), u16:0x8001);
}

#[test]
fn plan_element_test() {
    // A binding of 64 bytes, an attribute offset of 4: 60 bytes are left.
    let slot = decode_attribute(u64:0x1_0004, u32:0x20_0010, u32:0x6400_0080, u32:60);
    // 12 bytes at 3 * 16 = 48 end exactly at 60.
    assert_eq(
        plan_element(slot, u32:3, u32:77, u32:0),
        ElementPlan { source: ElementSource::MEMORY, address: u64:0x1_0034, bytes: u5:12 });
    // One byte less, or one element further, is out of range.
    assert_eq(
        plan_element(AttrSlot { limit: u32:59, ..slot }, u32:3, u32:0, u32:0).source,
        ElementSource::OUT_OF_RANGE);
    assert_eq(plan_element(slot, u32:4, u32:0, u32:0).source, ElementSource::OUT_OF_RANGE);
    // Without the check everything is read.
    assert_eq(
        plan_element(AttrSlot { check: u1:0, limit: u32:0, ..slot }, u32:4, u32:0, u32:0).source,
        ElementSource::MEMORY);
    // Per instance: the instance index selects the element.
    let instanced = AttrSlot { per_instance: u1:1, divisor: u8:1, ..slot };
    assert_eq(plan_element(instanced, u32:77, u32:2, u32:0).address, u64:0x1_0024);
    // Stride 0 reads the same element for every index.
    let fixed = AttrSlot { stride: u12:0, ..slot };
    assert_eq(plan_element(fixed, u32:0xffff_ffff, u32:0, u32:0).address, u64:0x1_0004);
    // Nothing is inside a binding of size 0, or past its end.
    assert_eq(
        plan_element(AttrSlot { limit: u32:0, ..slot }, u32:0, u32:0, u32:0).source,
        ElementSource::OUT_OF_RANGE);
    // R8G8B8A8_SRGB cannot be fetched, inside its binding or not.
    let srgb = AttrSlot { format: u8:0x24, ..slot };
    assert_eq(plan_element(srgb, u32:0, u32:0, u32:0).source, ElementSource::NOT_FETCHABLE);
    assert_eq(plan_element(srgb, u32:100, u32:0, u32:0).source, ElementSource::NOT_FETCHABLE);
}

#[test]
fn plan_element_extremes_test() {
    // 4294967295 * 4095 does not wrap.
    assert_eq(element_offset(u32:0xffff_ffff, u12:4095), uN[REL_W]:17587891073025);
    let slot = decode_attribute(u64:0, u32:0x20_0800, u32:0x6c00_00c0, u32:0xffff_ffff);
    // 2^21 * 2048 = 2^32: a 32-bit offset would be back at the start.
    assert_eq(plan_element(slot, u32:0x20_0000, u32:0, u32:0).source, ElementSource::OUT_OF_RANGE);
    // 2^32 - 2048 is the last element that starts below the largest limit.
    assert_eq(
        plan_element(slot, u32:0x1f_ffff, u32:0, u32:0),
        ElementPlan { source: ElementSource::MEMORY, address: u64:0xffff_f800, bytes: u5:16 });
    // An address above 4 GiB.
    let high = AttrSlot { base: u64:0xff_ffff_f000, ..slot };
    assert_eq(plan_element(high, u32:2, u32:0, u32:0).address, u64:0x100_0000_0000);
}

#[test]
fn instance_element_test() {
    // Instances 7, 8, 9, 10 of a draw with first_instance 7.
    assert_eq(instance_element(u32:9, u32:7, u8:1), u32:9);
    assert_eq(instance_element(u32:8, u32:7, u8:2), u32:7);
    assert_eq(instance_element(u32:9, u32:7, u8:2), u32:8);
    assert_eq(instance_element(u32:10, u32:7, u8:255), u32:7);
    assert_eq(instance_element(u32:10, u32:7, u8:0), u32:7);
    // The instance index wraps: this is instance number 3.
    assert_eq(instance_element(u32:1, u32:0xffff_fffe, u8:3), u32:0xffff_ffff);
}
