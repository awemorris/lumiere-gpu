// ATG1 (Lumiere GPU) — Memory Controller & Ring Interconnect (atg_mc)
// Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

pub const NUM_RING_CLIENTS: u32 = u32:9;           // Clients 0..8 on atg_mc_ring

// ============================================================================
// Structs
// ============================================================================

// Bundled Ring Client Request (prevents req/client_id desync)
pub struct RingReq {
  client_id: u4,                                   // Client ID 1..8
  req: gpu_types::AmbReq,                          // AMB request payload
}

// Bundled Ring Client Response (carries client_id for demux)
pub struct RingRsp {
  client_id: u4,                                   // Target client ID 1..8
  rsp: gpu_types::AmbRsp,                          // AMB response payload
}

// AXI4 Master Request (m_* 512-bit, ID=0 local DDR4, ID=1 host PCIe)
pub struct AxiMemReq {
  id: u1,                                          // 0=local DDR4, 1=host PCIe
  write: u1,                                       // 1=write, 0=read
  addr: u64,                                       // 64B-aligned byte address
  wstrb: u64,                                      // Write byte strobes
  wdata: bits[512],                                // 512-bit beat
  client_id: u4,                                   // Originating AMB client
  tag: u8,                                         // Originating AMB tag
  nocache: u1,                                     // Preserved nocache flag
}

// AXI4 Master Response
pub struct AxiMemRsp {
  id: u1,                                          // Matching AXI ID
  write: u1,                                       // 1=write resp, 0=read beat
  rdata: bits[512],                                // 512-bit read data
  error: u1,                                       // AXI SLVERR/DECERR
  client_id: u4,                                   // Routing client ID
  tag: u8,                                         // Matching AMB tag
  nocache: u1,                                     // Echoed nocache flag
}

// MC Status & Quiesce Control
pub struct McCtrl {
  quiesce: u1,                                     // Hold non-CP/non-DC clients
  flush: u1,                                       // Reset ring pointers
  dc_urgent: u1,                                   // DC urgent preemption
  dc_panic: u1,                                    // DC panic preemption
}

// Internal MC arbitration state
struct McState {
  ctrl: McCtrl,                                    // Persistent MC control
  rr_ptr: u4,                                      // Ring round-robin pointer 1..8
  inflight_non_dc: u8,                             // Active non-DC transactions
}

// ============================================================================
// Functions
// ============================================================================

// Checks aperture bounds (Host < HOST_LIMIT or Local [LOCAL_BASE, LOCAL_END))
pub fn is_valid_pa(pa: u40) -> bool {
  (pa < gpu_types::HOST_LIMIT) || gpu_types::is_local_pa(pa)
}

// Determines AXI destination ID: 0=Local DDR4, 1=Host PCIe
pub fn axi_dest_id(line: u34) -> u1 {
  let pa = (line as u40) << 6;
  if gpu_types::is_local_pa(pa) { u1:0 } else { u1:1 }
}

// Converts AmbReq + client ID to AxiMemReq
pub fn amb_to_axi_req(req: gpu_types::AmbReq, client_id: u4) -> AxiMemReq {
  AxiMemReq {
    id: axi_dest_id(req.line),
    write: req.write,
    addr: ((req.line as u64) << 6),
    wstrb: req.be,
    wdata: req.wdata,
    client_id: client_id,
    tag: req.tag,
    nocache: req.nocache,
  }
}

// Checks whether a ring client is permitted to arbitrate given quiesce/DC QoS
pub fn client_allowed(client_id: u4, ctrl: McCtrl) -> bool {
  if ctrl.dc_panic == u1:1 {
    false
  } else if (ctrl.dc_urgent == u1:1 || ctrl.quiesce == u1:1) && (client_id != gpu_types::CLIENT_CP) {
    false
  } else {
    true
  }
}

// ============================================================================
// Procedures
// ============================================================================

// Top-level Memory Controller proc (atg_mc_ring + DC ROOT_CLIENT, HAS_L2=0)
pub proc atg_mc_top {
  ctrl_r: chan<McCtrl> in;
  dc_req_r: chan<gpu_types::AmbReq> in;
  dc_rsp_s: chan<gpu_types::AmbRsp> out;
  cp_req_r: chan<gpu_types::AmbReq> in;
  cp_rsp_s: chan<gpu_types::AmbRsp> out;
  ring_req_r: chan<RingReq> in;
  unit_rsp_s: chan<RingRsp> out;
  axi_req_s: chan<AxiMemReq> out;
  axi_rsp_r: chan<AxiMemRsp> in;
  mc_idle_s: chan<bool> out;

  init { zero!<McState>() }

  config(
    ctrl_r: chan<McCtrl> in,
    dc_req_r: chan<gpu_types::AmbReq> in,
    dc_rsp_s: chan<gpu_types::AmbRsp> out,
    cp_req_r: chan<gpu_types::AmbReq> in,
    cp_rsp_s: chan<gpu_types::AmbRsp> out,
    ring_req_r: chan<RingReq> in,
    unit_rsp_s: chan<RingRsp> out,
    axi_req_s: chan<AxiMemReq> out,
    axi_rsp_r: chan<AxiMemRsp> in,
    mc_idle_s: chan<bool> out,
  ) {
    (ctrl_r, dc_req_r, dc_rsp_s, cp_req_r, cp_rsp_s, ring_req_r,
     unit_rsp_s, axi_req_s, axi_rsp_r, mc_idle_s)
  }

  next(state: McState) {
    // 1. Drain control (persistent, except 1-cycle flush pulse) and AXI responses first
    let (tok, new_ctrl, ctrl_v) = recv_non_blocking(join(), ctrl_r, state.ctrl);
    let eff_ctrl = if ctrl_v { new_ctrl } else { state.ctrl };
    let do_flush = ctrl_v && (new_ctrl.flush == u1:1);
    let base_rr = if do_flush { u4:1 } else { state.rr_ptr };
    let stored_ctrl = McCtrl { flush: u1:0, ..eff_ctrl };

    let (tok, axir, axir_v) = recv_non_blocking(tok, axi_rsp_r, zero!<AxiMemRsp>());
    let inflight_after_rsp = if axir_v && (axir.client_id != gpu_types::CLIENT_DC) && (state.inflight_non_dc > u8:0) {
      state.inflight_non_dc - u8:1
    } else {
      state.inflight_non_dc
    };

    if axir_v {
      let rsp = gpu_types::AmbRsp {
        write: axir.write,
        tag: axir.tag,
        rdata: axir.rdata,
        error: axir.error,
        nocache: axir.nocache,
      };
      if axir.client_id == gpu_types::CLIENT_DC {
        send(tok, dc_rsp_s, rsp);
      } else if axir.client_id == gpu_types::CLIENT_CP {
        send(tok, cp_rsp_s, rsp);
      } else {
        send(tok, unit_rsp_s, RingRsp { client_id: axir.client_id, rsp: rsp });
      };
      let next_idle = inflight_after_rsp == u8:0;
      let prev_idle = state.inflight_non_dc == u8:0;
      send_if(tok, mc_idle_s, next_idle != prev_idle, next_idle);
      McState { ctrl: stored_ctrl, rr_ptr: base_rr, inflight_non_dc: inflight_after_rsp }
    } else {
      // 2. Arbitrate WITHOUT dequeuing blocked channels (prevents request loss)
      let (tok, dc_req, dc_v) = recv_non_blocking(tok, dc_req_r, zero!<gpu_types::AmbReq>());
      if dc_v {
        let pa = (dc_req.line as u40) << 6;
        if is_valid_pa(pa) {
          send(tok, axi_req_s, amb_to_axi_req(dc_req, gpu_types::CLIENT_DC));
        } else {
          send(tok, dc_rsp_s, gpu_types::AmbRsp {
            write: dc_req.write, tag: dc_req.tag, rdata: bits[512]:0, error: u1:1, nocache: dc_req.nocache,
          });
        };
        send_if(tok, mc_idle_s, (inflight_after_rsp == u8:0) != (state.inflight_non_dc == u8:0), inflight_after_rsp == u8:0);
        McState { ctrl: stored_ctrl, rr_ptr: base_rr, inflight_non_dc: inflight_after_rsp }
      } else {
        let cp_ok = client_allowed(gpu_types::CLIENT_CP, eff_ctrl);
        let (tok, cp_req, cp_v) = if cp_ok {
          recv_non_blocking(tok, cp_req_r, zero!<gpu_types::AmbReq>())
        } else {
          (tok, zero!<gpu_types::AmbReq>(), false)
        };
        if cp_v {
          let pa = (cp_req.line as u40) << 6;
          let next_inflight = if is_valid_pa(pa) {
            send(tok, axi_req_s, amb_to_axi_req(cp_req, gpu_types::CLIENT_CP));
            inflight_after_rsp + u8:1
          } else {
            send(tok, cp_rsp_s, gpu_types::AmbRsp {
              write: cp_req.write, tag: cp_req.tag, rdata: bits[512]:0, error: u1:1, nocache: cp_req.nocache,
            });
            inflight_after_rsp
          };
          send_if(tok, mc_idle_s, (next_inflight == u8:0) != (state.inflight_non_dc == u8:0), next_inflight == u8:0);
          McState { ctrl: stored_ctrl, rr_ptr: base_rr, inflight_non_dc: next_inflight }
        } else {
          let unit_ok = client_allowed(gpu_types::CLIENT_BLT, eff_ctrl);
          let (tok, rreq, r_v) = if unit_ok {
            recv_non_blocking(tok, ring_req_r, zero!<RingReq>())
          } else {
            (tok, zero!<RingReq>(), false)
          };
          if r_v {
            let pa = (rreq.req.line as u40) << 6;
            let cid = if (rreq.client_id == gpu_types::CLIENT_DC) || (rreq.client_id == gpu_types::CLIENT_CP) {
              gpu_types::CLIENT_BLT
            } else {
              rreq.client_id
            };
            let next_inflight = if is_valid_pa(pa) {
              send(tok, axi_req_s, amb_to_axi_req(rreq.req, cid));
              inflight_after_rsp + u8:1
            } else {
              send(tok, unit_rsp_s, RingRsp {
                client_id: cid,
                rsp: gpu_types::AmbRsp {
                  write: rreq.req.write, tag: rreq.req.tag, rdata: bits[512]:0, error: u1:1, nocache: rreq.req.nocache,
                },
              });
              inflight_after_rsp
            };
            let next_rr = if base_rr >= u4:8 { u4:1 } else { base_rr + u4:1 };
            let next_idle = next_inflight == u8:0;
            let prev_idle = state.inflight_non_dc == u8:0;
            send_if(tok, mc_idle_s, next_idle != prev_idle, next_idle);
            McState { ctrl: stored_ctrl, rr_ptr: next_rr, inflight_non_dc: next_inflight }
          } else {
            let next_idle = inflight_after_rsp == u8:0;
            let prev_idle = state.inflight_non_dc == u8:0;
            send_if(tok, mc_idle_s, next_idle != prev_idle, next_idle);
            McState { ctrl: stored_ctrl, rr_ptr: base_rr, inflight_non_dc: inflight_after_rsp }
          }
        }
      }
    }
  }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_mc_routing_aperture_and_qos() {
  assert_eq(axi_dest_id(u34:0x00_2000_000), u1:0); // 0x8000_0000 -> local DDR4
  assert_eq(axi_dest_id(u34:0x00_1000_000), u1:1); // 0x4000_0000 -> host PCIe
  assert_eq(is_valid_pa(u40:0x00_BFFF_FFC0), true);
  assert_eq(is_valid_pa(u40:0x00_C000_0000), false); // Out of aperture
  let urgent_ctrl = McCtrl { quiesce: u1:0, flush: u1:0, dc_urgent: u1:1, dc_panic: u1:0 };
  assert_eq(client_allowed(gpu_types::CLIENT_CP, urgent_ctrl), true);
  assert_eq(client_allowed(gpu_types::CLIENT_BLT, urgent_ctrl), false);
  let panic_ctrl = McCtrl { quiesce: u1:0, flush: u1:0, dc_urgent: u1:1, dc_panic: u1:1 };
  assert_eq(client_allowed(gpu_types::CLIENT_CP, panic_ctrl), false);
}

#[test_proc]
proc test_mc_quiesce_preserves_req_and_aperture_err {
  terminator: chan<bool> out;
  ctrl_s: chan<McCtrl> out;
  dc_req_s: chan<gpu_types::AmbReq> out;
  dc_rsp_r: chan<gpu_types::AmbRsp> in;
  cp_req_s: chan<gpu_types::AmbReq> out;
  cp_rsp_r: chan<gpu_types::AmbRsp> in;
  ring_req_s: chan<RingReq> out;
  unit_rsp_r: chan<RingRsp> in;
  axi_req_r: chan<AxiMemReq> in;
  axi_rsp_s: chan<AxiMemRsp> out;
  mc_idle_r: chan<bool> in;

  init { () }

  config(terminator: chan<bool> out) {
    let (ctrl_s, ctrl_r) = chan<McCtrl>("ctrl");
    let (dc_req_s, dc_req_r) = chan<gpu_types::AmbReq>("dc_req");
    let (dc_rsp_s, dc_rsp_r) = chan<gpu_types::AmbRsp>("dc_rsp");
    let (cp_req_s, cp_req_r) = chan<gpu_types::AmbReq>("cp_req");
    let (cp_rsp_s, cp_rsp_r) = chan<gpu_types::AmbRsp>("cp_rsp");
    let (ring_req_s, ring_req_r) = chan<RingReq>("ring_req");
    let (unit_rsp_s, unit_rsp_r) = chan<RingRsp>("u_rsp");
    let (axi_req_s, axi_req_r) = chan<AxiMemReq>("axi_req");
    let (axi_rsp_s, axi_rsp_r) = chan<AxiMemRsp>("axi_rsp");
    let (mc_idle_s, mc_idle_r) = chan<bool>("mc_idle");
    spawn atg_mc_top(ctrl_r, dc_req_r, dc_rsp_s, cp_req_r, cp_rsp_s, ring_req_r,
                     unit_rsp_s, axi_req_s, axi_rsp_r, mc_idle_s);
    (terminator, ctrl_s, dc_req_s, dc_rsp_r, cp_req_s, cp_rsp_r, ring_req_s,
     unit_rsp_r, axi_req_r, axi_rsp_s, mc_idle_r)
  }

  next(state: ()) {
    // 1. Assert quiesce=1, send ring request -> must be held, NOT dropped
    let tok = send(join(), ctrl_s, McCtrl { quiesce: u1:1, flush: u1:0, dc_urgent: u1:0, dc_panic: u1:0 });
    let tok = send(tok, ring_req_s, RingReq {
      client_id: gpu_types::CLIENT_BLT,
      req: gpu_types::AmbReq {
        write: u1:0, line: u34:0x00_2000_000, be: u64:0, wdata: bits[512]:0, tag: u8:9, nocache: u1:0,
      },
    });
    // Release quiesce -> held ring request is now serviced!
    let tok = send(tok, ctrl_s, McCtrl { quiesce: u1:0, flush: u1:0, dc_urgent: u1:0, dc_panic: u1:0 });
    let (tok, axir) = recv(tok, axi_req_r);
    assert_eq(axir.client_id, gpu_types::CLIENT_BLT);
    assert_eq(axir.tag, u8:9);
    let tok = send(tok, axi_rsp_s, AxiMemRsp {
      id: u1:0, write: u1:0, rdata: bits[512]:0x1234, error: u1:0,
      client_id: gpu_types::CLIENT_BLT, tag: u8:9, nocache: u1:0,
    });
    let (tok, ursp) = recv(tok, unit_rsp_r);
    assert_eq(ursp.client_id, gpu_types::CLIENT_BLT);
    assert_eq(ursp.rsp.tag, u8:9);

    // 2. Out-of-aperture PA -> immediate error without AXI
    let tok = send(tok, dc_req_s, gpu_types::AmbReq {
      write: u1:0, line: u34:0x00_3000_000, be: u64:0, wdata: bits[512]:0, tag: u8:3, nocache: u1:1,
    });
    let (tok, d_err) = recv(tok, dc_rsp_r);
    assert_eq(d_err.error, u1:1);

    // 3. Flush pulse resets rr_ptr for one cycle only, then ring traffic advances it
    let tok = send(tok, ctrl_s, McCtrl { quiesce: u1:0, flush: u1:1, dc_urgent: u1:0, dc_panic: u1:0 });
    let tok = send(tok, ring_req_s, RingReq {
      client_id: gpu_types::CLIENT_VF,
      req: gpu_types::AmbReq {
        write: u1:0, line: u34:0x00_2000_001, be: u64:0, wdata: bits[512]:0, tag: u8:10, nocache: u1:0,
      },
    });
    let (tok, axir2) = recv(tok, axi_req_r);
    assert_eq(axir2.client_id, gpu_types::CLIENT_VF);
    let tok = send(tok, axi_rsp_s, AxiMemRsp {
      id: u1:0, write: u1:0, rdata: bits[512]:0x5678, error: u1:0,
      client_id: gpu_types::CLIENT_VF, tag: u8:10, nocache: u1:0,
    });
    let (tok, ursp2) = recv(tok, unit_rsp_r);
    assert_eq(ursp2.rsp.tag, u8:10);

    send(tok, terminator, true);
  }
}
