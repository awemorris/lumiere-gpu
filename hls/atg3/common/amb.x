// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Records of the internal memory bus (AMB), atg3.md section 3.2.
//
// Request:  one line, read or write.  `line` is the byte address without its
//           low LINE_SHIFT bits.
// Response: one per request, always sent, on a working bus (ghci-1.1.md
//           section 10, "Quiesce").  `error` is set for a bus error and for an
//           access that the MMU or the protection check refused; the data of
//           such a response has no meaning.  A client matches responses by
//           `tag`.
//
// The signals that a bridge or the memory controller adds on the way
// (protected tag, no-cache, table and slot side bands) are not part of the
// record that a unit produces.

import common.atg_config;

pub enum AmbAccess : u2 {
    READ = 0,
    WRITE = 1,
    EXEC = 2,
}

pub struct AmbReq {
    write: u1,
    line: uN[atg_config::LINE_ADDR_W],
    be: uN[atg_config::LINE_BYTES],
    wdata: uN[atg_config::LINE_BITS],
    tag: u8,
    session: u4,
    access: AmbAccess,
}

pub struct AmbRsp { write: u1, tag: u8, rdata: uN[atg_config::LINE_BITS], error: u1 }

// A read of a whole line.
pub fn read_request(line: uN[atg_config::LINE_ADDR_W], tag: u8, session: u4) -> AmbReq {
    AmbReq {
        write: u1:0,
        line,
        be: !uN[atg_config::LINE_BYTES]:0,
        wdata: uN[atg_config::LINE_BITS]:0,
        tag,
        session,
        access: AmbAccess::READ,
    }
}

// Line number of a byte address.
pub fn line_of(addr: u64) -> uN[atg_config::LINE_ADDR_W] {
    (addr >> atg_config::LINE_SHIFT) as uN[atg_config::LINE_ADDR_W]
}

// Byte offset of an address inside its line.
pub fn offset_in_line(addr: u64) -> uN[atg_config::LINE_SHIFT] {
    addr as uN[atg_config::LINE_SHIFT]
}

// First byte address of a line.
pub fn address_of_line(line: uN[atg_config::LINE_ADDR_W]) -> u64 {
    (line as u64) << atg_config::LINE_SHIFT
}

#[test]
fn line_address_test() {
    let addr = u64:0x1_0000_0fff;
    assert_eq(address_of_line(line_of(addr)) + (offset_in_line(addr) as u64), addr);
    assert_eq(line_of(u64:0), uN[atg_config::LINE_ADDR_W]:0);
    let req = read_request(line_of(addr), u8:7, u4:3);
    assert_eq(req.write, u1:0);
    assert_eq(req.access, AmbAccess::READ);
    assert_eq(req.be, !uN[atg_config::LINE_BYTES]:0);
}
