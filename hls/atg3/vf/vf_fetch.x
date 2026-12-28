// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Reads up to 16 bytes at any byte address, through a small line cache.
//
// Requests are answered in order, one response each.  A request whose bytes
// cross a line boundary reads both lines.
//
// The cache has 4 streams of 8 lines (atg3.md section 5.2) and one more line for
// indices.  It is direct mapped inside a stream.  INVALIDATE empties it; the VF
// does that at the start of every draw, so a draw reads what memory held after
// the work that the CP waited for.
//
// When a memory response has its error bit set, the bytes of that line count as 0
// and the answer has `error` set (atg3.md section 5.2, "Memory Errors and
// Abort").  The line is not kept.

import common.amb;
import common.atg_config;

pub const NUM_STREAMS = u32:4;
pub const LINES_PER_STREAM = u32:8;
pub const INDEX_STREAM = u3:4;
const NUM_LINES = NUM_STREAMS * LINES_PER_STREAM + u32:1;

type LineAddr = uN[atg_config::LINE_ADDR_W];
type LineData = uN[atg_config::LINE_BITS];

pub enum FetchOp : u1 {
    READ = 0,
    INVALIDATE = 1,  // No response.
}

pub struct FetchRequest {
    op: FetchOp,
    stream: u3,  // 0..3 for attributes, INDEX_STREAM for indices.
    address: u64,
    bytes: u5,  // 1..16.
    session: u4,
}

// data[7:0] is the byte at the requested address.
pub struct FetchResponse { data: uN[128], error: u1 }

struct CacheLine { valid: u1, line: LineAddr, data: LineData }

enum FetchPhase : u2 {
    IDLE = 0,
    LOOKUP = 1,  // Look for the current line.
    MISS = 2,  // Wait for the current line from memory.
}

struct FetchState {
    phase: FetchPhase,
    request: FetchRequest,
    second: u1,  // The current line is the second one.
    first_data: LineData,
    error: u1,  // The first line had an error.
    cache: CacheLine[NUM_LINES],
}

fn cache_slot(stream: u3, line: LineAddr) -> u32 {
    if stream == INDEX_STREAM {
        NUM_STREAMS * LINES_PER_STREAM
    } else {
        (stream[0:2] ++ line[0:3]) as u32
    }
}

// The last line that a request touches.
pub fn last_line(address: u64, bytes: u5) -> LineAddr {
    amb::line_of(address + (bytes as u64) - u64:1)
}

// The 16 bytes that start at a byte offset of the pair {second, first}.
pub fn align_bytes(first: LineData, second: LineData, address: u64) -> uN[128] {
    let offset = amb::offset_in_line(address) as u32;
    ((second ++ first) >> (offset << u32:3)) as uN[128]
}

pub proc VfFetch {
    request_r: chan<FetchRequest> in;
    response_s: chan<FetchResponse> out;
    mem_req_s: chan<amb::AmbReq> out;
    mem_rsp_r: chan<amb::AmbRsp> in;

    config(request_r: chan<FetchRequest> in, response_s: chan<FetchResponse> out,
           mem_req_s: chan<amb::AmbReq> out, mem_rsp_r: chan<amb::AmbRsp> in) {
        (request_r, response_s, mem_req_s, mem_rsp_r)
    }

    init { zero!<FetchState>() }

    next(state: FetchState) {
        let tok = join();
        let (tok, request) =
            recv_if(tok, request_r, state.phase == FetchPhase::IDLE, state.request);

        let first_line = amb::line_of(request.address);
        let end_line = last_line(request.address, request.bytes);
        let line = if state.second == u1:1 { end_line } else { first_line };
        let slot = cache_slot(request.stream, line);
        let entry = state.cache[slot];
        let hit = entry.valid == u1:1 && entry.line == line;

        let looking = state.phase == FetchPhase::LOOKUP;
        let missing = state.phase == FetchPhase::MISS;
        let tok = send_if(
            tok, mem_req_s, looking && !hit, amb::read_request(line, u8:0, request.session));
        let (tok, reply) = recv_if(tok, mem_rsp_r, missing, zero!<amb::AmbRsp>());

        let failed = missing && reply.error == u1:1;
        let have_line = (looking && hit) || missing;
        let data = if failed {
            LineData:0
        } else if missing {
            reply.rdata
        } else {
            entry.data
        };
        let more = have_line && state.second == u1:0 && first_line != end_line;
        let complete = have_line && !more;

        let first_data = if state.second == u1:1 { state.first_data } else { data };
        send_if(
            tok, response_s, complete,
            FetchResponse {
                data: align_bytes(first_data, data, request.address),
                error: failed || state.error,
            });

        let cache = if missing && !failed {
            update(state.cache, slot, CacheLine { valid: u1:1, line, data: reply.rdata })
        } else if state.phase == FetchPhase::IDLE && request.op == FetchOp::INVALIDATE {
            zero!<CacheLine[NUM_LINES]>()
        } else {
            state.cache
        };
        let phase = match state.phase {
            FetchPhase::IDLE =>
                if request.op == FetchOp::READ { FetchPhase::LOOKUP } else { FetchPhase::IDLE },
            _ =>
                if complete {
                    FetchPhase::IDLE
                } else if more {
                    FetchPhase::LOOKUP
                } else {
                    FetchPhase::MISS
                },
        };
        FetchState {
            phase,
            request,
            second: more || (state.second == u1:1 && !complete),
            first_data,
            error: if more { failed } else { state.error && !complete },
            cache,
        }
    }
}

#[test]
fn align_bytes_test() {
    let first = LineData:0xaa << (atg_config::LINE_BITS - u32:8);
    let second = LineData:0xcc_bb;
    // The last byte of a line, then two bytes of the next.
    let address = u64:0x1000 + (atg_config::LINE_BYTES as u64) - u64:1;
    assert_eq(align_bytes(first, second, address), uN[128]:0xccbb_aa);
    assert_eq(align_bytes(second, first, u64:0x1000), uN[128]:0xccbb);
    // 16 bytes that end with the line stay in it; one byte later they do not.
    assert_eq(last_line(address - u64:15, u5:16), amb::line_of(address));
    assert_eq(last_line(address - u64:14, u5:16), amb::line_of(address + u64:1));
    assert_eq(last_line(address, u5:1), amb::line_of(address));
}

// Every 32-bit word of memory holds its own address; the lines from 0x8000 on
// give an error.
fn address_line(line: LineAddr) -> LineData {
    for (i, acc) in u32:0..atg_config::LINE_BYTES / u32:4 {
        bit_slice_update(
            acc, i * u32:32, (amb::address_of_line(line) as u32) + i * u32:4)
    }(LineData:0)
}

fn read_of(address: u64, bytes: u5) -> FetchRequest {
    FetchRequest { op: FetchOp::READ, stream: u3:1, address, bytes, session: u4:5 }
}

#[test_proc]
proc VfFetchTest {
    terminator: chan<bool> out;
    request_s: chan<FetchRequest> out;
    response_r: chan<FetchResponse> in;
    mem_req_r: chan<amb::AmbReq> in;
    mem_rsp_s: chan<amb::AmbRsp> out;

    config(terminator: chan<bool> out) {
        let (request_s, request_r) = chan<FetchRequest>("request");
        let (response_s, response_r) = chan<FetchResponse>("response");
        let (mem_req_s, mem_req_r) = chan<amb::AmbReq>("mem_req");
        let (mem_rsp_s, mem_rsp_r) = chan<amb::AmbRsp>("mem_rsp");
        spawn VfFetch(request_r, response_s, mem_req_s, mem_rsp_r);
        (terminator, request_s, response_r, mem_req_r, mem_rsp_s)
    }

    init { () }

    next(_: ()) {
        // Requests, in order, and the lines they must read.  The line at
        // 0x1000 is read once, and again after the invalidation.
        let line_bytes = atg_config::LINE_BYTES as u64;
        let next_line = u64:0x1000 + line_bytes;
        let requests = FetchRequest[6]:[
            read_of(u64:0x1004, u5:16),
            read_of(next_line - u64:2, u5:4),
            read_of(u64:0x1000, u5:4),
            FetchRequest { op: FetchOp::INVALIDATE, ..zero!<FetchRequest>() },
            read_of(u64:0x1000, u5:4),
            read_of(u64:0x7ffc, u5:12),
        ];
        let tok = for (i, tok) in u32:0..u32:6 {
            send(tok, request_s, requests[i])
        }(join());
        let lines = u64[5]:[0x1000, next_line, 0x1000, u64:0x8000 - line_bytes, 0x8000];
        let tok = for (i, tok) in u32:0..u32:5 {
            let (tok, req) = recv(tok, mem_req_r);
            assert_eq(req, amb::read_request(amb::line_of(lines[i]), u8:0, u4:5));
            let error = lines[i] >= u64:0x8000;
            send(
                tok, mem_rsp_s,
                amb::AmbRsp { write: u1:0, tag: req.tag, rdata: address_line(req.line), error })
        }(tok);
        let (tok, r) = recv(tok, response_r);
        assert_eq((r.data, r.error), (uN[128]:0x1010_0000_100c_0000_1008_0000_1004, u1:0));
        let (tok, r) = recv(tok, response_r);
        // The high half (0) of the last word of a line, and the low half of the
        // first word of the next.
        assert_eq((r.data as u32, r.error), ((next_line as u32) << u32:16, u1:0));
        let (tok, r) = recv(tok, response_r);
        assert_eq((r.data as u32, r.error), (u32:0x1000, u1:0));
        let (tok, r) = recv(tok, response_r);
        assert_eq((r.data as u32, r.error), (u32:0x1000, u1:0));
        let (tok, r) = recv(tok, response_r);
        // The first word is in a good line, the other two are not.
        assert_eq((r.data, r.error), (uN[128]:0x7ffc, u1:1));
        // The error does not stick: this line is still in the cache.
        let tok = send(tok, request_s, read_of(u64:0x1000, u5:4));
        let (tok, r) = recv(tok, response_r);
        assert_eq((r.data as u32, r.error), (u32:0x1000, u1:0));
        send(tok, terminator, true);
    }
}
