// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// The vertex indices of a draw: where each index is in memory, what it means,
// and which vertex and instance numbers it gives.
//
//   non-indexed: vertex_index = first_vertex + n
//   indexed:     vertex_index = index[first_index + n] + vertex_offset
//   instance_index = first_instance + i
//
// (ghci-1.1.md sections 7.3, 8.2 and 12.10.3).  The sums wrap at 32 bits.

import vf.vf_types;

type IndexFormat = vf_types::IndexFormat;

// Indices are read in aligned pieces of 16 bytes.
pub const CHUNK_BYTES = u5:16;

// One step of the walk over the index positions of an instance.
pub struct IndexStep {
    restart: u1,  // The position ends the strip and has no vertex.
    vertex_index: u32,
}

// Address of index number first + n.  Beyond 2^32 bytes the address is undefined
// (section 7.3, CMD_BIND_INDEX_BUFFER); here the sum simply goes on.
pub fn index_address(index_va: u64, format: IndexFormat, first: u32, n: u32) -> u64 {
    let position = (first as u64) + (n as u64);
    match format {
        IndexFormat::UINT16 => index_va + (position << u32:1),
        _ => index_va + (position << u32:2),
    }
}

// Address of the 16-byte piece that holds an index.  An index never crosses
// pieces, because the buffer is aligned to the index size.
pub fn chunk_address(address: u64) -> u64 { address & !u64:15 }

// Takes the index at `address` out of its piece, zero extended.
pub fn extract_index(chunk: uN[128], format: IndexFormat, address: u64) -> u32 {
    let word = (chunk >> ((address[2:4] as u32) << u32:5)) as u32;
    match format {
        IndexFormat::UINT16 =>
            if address[1:2] == u1:1 { word[16:32] as u32 } else { word[0:16] as u32 },
        _ => word,
    }
}

// The restart value is the largest value of the index type.  It is compared
// before vertex_offset is added (section 8.2, "Primitive Restart").
pub fn is_restart(format: IndexFormat, index: u32) -> u1 {
    match format {
        IndexFormat::UINT16 => index == u32:0xffff,
        _ => index == u32:0xffff_ffff,
    }
}

pub fn step_indexed
    (format: IndexFormat, restart_enable: u1, index: u32, vertex_offset: u32) -> IndexStep {
    let restart = restart_enable & is_restart(format, index);
    IndexStep { restart, vertex_index: if restart == u1:1 { u32:0 } else { index + vertex_offset } }
}

// A non-indexed draw has no restart.
pub fn step_linear(first_vertex: u32, n: u32) -> IndexStep {
    IndexStep { restart: u1:0, vertex_index: first_vertex + n }
}

pub fn instance_index(first_instance: u32, instance: u32) -> u32 { first_instance + instance }

#[test]
fn index_address_test() {
    assert_eq(
        index_address(u64:0x1002, IndexFormat::UINT16, u32:3, u32:5), u64:0x1002 + u64:16);
    assert_eq(
        index_address(u64:0x1004, IndexFormat::UINT32, u32:3, u32:5), u64:0x1004 + u64:32);
    // first_index + n past 2^32 goes on; it does not return to the start.
    assert_eq(
        index_address(u64:0, IndexFormat::UINT32, u32:0xffff_ffff, u32:1), u64:0x4_0000_0000);
}

#[test]
fn extract_index_test() {
    let chunk = uN[128]:0xffff_0007_8000_0005_0004_0003_0002_0001;
    assert_eq(chunk_address(u64:0x101e), u64:0x1010);
    assert_eq(extract_index(chunk, IndexFormat::UINT16, u64:0x1010), u32:1);
    assert_eq(extract_index(chunk, IndexFormat::UINT16, u64:0x1012), u32:2);
    assert_eq(extract_index(chunk, IndexFormat::UINT16, u64:0x101a), u32:0x8000);
    assert_eq(extract_index(chunk, IndexFormat::UINT16, u64:0x101e), u32:0xffff);
    assert_eq(extract_index(chunk, IndexFormat::UINT32, u64:0x1014), u32:0x0004_0003);
    assert_eq(extract_index(chunk, IndexFormat::UINT32, u64:0x101c), u32:0xffff_0007);
}

fn step(format: IndexFormat, enable: u1, index: u32) -> IndexStep {
    step_indexed(format, enable, index, u32:0)
}

#[test]
fn restart_test() {
    assert_eq(step(IndexFormat::UINT16, u1:1, u32:0xffff).restart, u1:1);
    assert_eq(step(IndexFormat::UINT32, u1:1, u32:0xffff_ffff).restart, u1:1);
    // 0xffff is an ordinary 32-bit index, and 0xfffe an ordinary 16-bit one.
    assert_eq(
        step(IndexFormat::UINT32, u1:1, u32:0xffff),
        IndexStep { restart: u1:0, vertex_index: u32:0xffff });
    assert_eq(step(IndexFormat::UINT16, u1:1, u32:0xfffe).restart, u1:0);
    // Without restart the value is an index.
    assert_eq(
        step(IndexFormat::UINT16, u1:0, u32:0xffff),
        IndexStep { restart: u1:0, vertex_index: u32:0xffff });
    // The offset does not take part in the comparison, in either direction.
    assert_eq(step_indexed(IndexFormat::UINT16, u1:1, u32:0xffff, u32:1).restart, u1:1);
    assert_eq(
        step_indexed(IndexFormat::UINT16, u1:1, u32:0xfffe, u32:1),
        IndexStep { restart: u1:0, vertex_index: u32:0xffff });
}

#[test]
fn vertex_index_test() {
    // A negative offset, and one that goes below 0.
    assert_eq(
        step_indexed(IndexFormat::UINT32, u1:0, u32:10, -u32:3).vertex_index, u32:7);
    assert_eq(
        step_indexed(IndexFormat::UINT32, u1:0, u32:2, -u32:3).vertex_index, u32:0xffff_ffff);
    assert_eq(step_linear(u32:100, u32:5).vertex_index, u32:105);
    assert_eq(step_linear(u32:0xffff_ffff, u32:1).vertex_index, u32:0);
    assert_eq(instance_index(u32:0xffff_fffe, u32:1), u32:0xffff_ffff);
    assert_eq(instance_index(u32:0xffff_fffe, u32:2), u32:0);
}
