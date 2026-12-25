// ============================================================================
// Micro L1-TLB (8 Entries, Fully Associative CAM) (Verilog 2005)
// Complies with design-rule.md
// 1-cycle latency virtual-to-physical address translation per thread
// Word-aligned interface (bits [1:0] omitted)
// Supports Bare Mode and RISC-V Sv39 Paging with 4KB, 2MB, and 1GB pages
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_l1_tlb #(
  parameter NUM_ENTRIES = `L1_TLB_ENTRIES,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH
)(
  input  wire                   clk_i,
  input  wire                   rst_ni,

  // SATP & Privilege Mode
  input  wire [3:0]             satp_mode_i,      // 0: Bare, 8: Sv39
  input  wire [15:0]            satp_asid_i,      // Current ASID
  input  wire [1:0]             priv_mode_i,      // Current hart privilege level

  // Pipeline Translation Interface (Word-aligned: bits [1:0] omitted)
  input  wire                   lookup_valid_i,
  input  wire [VADDR_WIDTH-1:2] vaddr_w_i,
  output wire                   hit_o,
  output wire [PADDR_WIDTH-1:2] paddr_w_o,
  output wire                   page_fault_o,

  // L2-TLB Refill Interface (on L1 miss)
  output wire                   refill_req_o,
  output wire [VADDR_WIDTH-1:2] refill_vaddr_w_o,
  input  wire                   refill_resp_valid_i,
  input  wire [PADDR_WIDTH-1:2] refill_paddr_w_i,
  input  wire                   refill_fault_i,

  // Flush Interface (SFENCE.VMA)
  input  wire                   flush_i
);

  // --------------------------------------------------------------------------
  // CAM Entry Storage (8 Entries, instantiated via am_reg_wide macro)
  // --------------------------------------------------------------------------
  reg [NUM_ENTRIES-1:0]      entry_valid_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [NUM_ENTRIES-1:0]      entry_fault_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  localparam CAM_ENTRY_WIDTH = 27 + (PADDR_WIDTH-12) + 16;
  wire [CAM_ENTRY_WIDTH-1:0] cam_entry_rdata [0:NUM_ENTRIES-1];
  wire [NUM_ENTRIES-1:0]     cam_entry_wen;
  wire [CAM_ENTRY_WIDTH-1:0] cam_entry_wdata = {pending_vaddr_w_q[38:12], refill_paddr_w_i[PADDR_WIDTH-1:12], satp_asid_i};

  wire [26:0]                 entry_vpn_q   [0:NUM_ENTRIES-1];
  wire [PADDR_WIDTH-13:0]     entry_ppn_q   [0:NUM_ENTRIES-1];
  wire [15:0]                 entry_asid_q  [0:NUM_ENTRIES-1];

  localparam PTR_BITS = (NUM_ENTRIES <= 2) ? 1 :
                        (NUM_ENTRIES <= 4) ? 2 : 3;

  genvar ge;
  generate
    for (ge = 0; ge < NUM_ENTRIES; ge = ge + 1) begin : gen_cam_entries
      assign cam_entry_wen[ge] = refill_resp_valid_i && refill_busy_q && (repl_ptr_q == ge[PTR_BITS-1:0]);
      am_reg_wide #(
        .W       (CAM_ENTRY_WIDTH),
        .RST_DATA(1)
      ) u_cam_entry_ram (
        .clk  (clk_i),
        .rst_n(rst_ni),
        .en   (cam_entry_wen[ge]),
        .d    (cam_entry_wdata),
        .q    (cam_entry_rdata[ge])
      );

      assign entry_vpn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-1 : CAM_ENTRY_WIDTH-27];
      assign entry_ppn_q[ge]   = cam_entry_rdata[ge][CAM_ENTRY_WIDTH-28 : 16];
      assign entry_asid_q[ge]  = cam_entry_rdata[ge][15:0];
    end
  endgenerate

  // Round-robin / FIFO replacement pointer
  reg [PTR_BITS-1:0]         repl_ptr_q;        /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // Latch refill request address so refill matches the missed address
  reg [VADDR_WIDTH-1:2]      pending_vaddr_w_q; /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                        refill_busy_q;     /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg                        refill_req_q;      /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */
  reg [VADDR_WIDTH-1:2]      refill_vaddr_w_q;  /* synthesis syn_ramstyle = "registers", syn_srlstyle = "registers" */

  // --------------------------------------------------------------------------
  // Address & Mode Decode
  // --------------------------------------------------------------------------
  // Sv39 requires virtual address bits [63:38] to be sign-extended from bit 38
  wire [63:0] vaddr_full = {vaddr_w_i, 2'b00};
  wire        canonical_ok = (vaddr_full[63:38] == {26{vaddr_full[38]}});
  wire        is_bare = (satp_mode_i == 4'd0) || (priv_mode_i == 2'b11); // Bare mode or M-mode passthrough
  wire        canonical_fault = lookup_valid_i && !is_bare && !canonical_ok;

  // --------------------------------------------------------------------------
  // Parallel Matching (CAM): 1-CARRY8 (24-bit) + parallel 3-bit LUT6 VPN compare
  // (PTW/L2-TLB always materialize 4KB-aligned PPNs for 1GB/2MB/4KB Sv39 pages)
  // --------------------------------------------------------------------------
  (* max_fanout = 8 *) wire [NUM_ENTRIES-1:0]  match_vec;
  wire [PADDR_WIDTH-13:0] entry_paddr_hi [0:NUM_ENTRIES-1];
  genvar i;
  generate
    for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : gen_cam
      // ASID match: Global mapping (G=1 encoded as 16'h0000) or exact ASID match
      wire asid_match = (entry_asid_q[i] == 16'h0000) || (entry_asid_q[i] == satp_asid_i);
      wire vpn_lo_eq  = (entry_vpn_q[i][23:0]  == vaddr_full[35:12]);
      wire vpn_hi_eq  = (entry_vpn_q[i][26:24] == vaddr_full[38:36]);

      assign match_vec[i]      = entry_valid_q[i] && asid_match && vpn_hi_eq && vpn_lo_eq;
      assign entry_paddr_hi[i] = entry_ppn_q[i];
    end
  endgenerate

  wire tlb_hit = |match_vec;

  // Parallel 2-level tree + is_bare merge for 4-entry CAM (2 LUT4 levels instead of 3 serial LUTs!)
  wire [PADDR_WIDTH-13:0] final_paddr_hi;
  wire                    hit_entry_fault;
  generate
    if (NUM_ENTRIES == 4) begin : gen_ppn_4e
      wire [PADDR_WIDTH-13:0] ppn_pair01 = ({(PADDR_WIDTH-12){match_vec[0]}} & entry_paddr_hi[0]) |
                                           ({(PADDR_WIDTH-12){match_vec[1]}} & entry_paddr_hi[1]);
      wire [PADDR_WIDTH-13:0] ppn_pair23 = ({(PADDR_WIDTH-12){match_vec[2]}} & entry_paddr_hi[2]) |
                                           ({(PADDR_WIDTH-12){match_vec[3]}} & entry_paddr_hi[3]);
      assign final_paddr_hi  = is_bare ? vaddr_w_i[PADDR_WIDTH-1:12] : (ppn_pair01 | ppn_pair23);
      assign hit_entry_fault = |(match_vec & entry_fault_q);
    end else begin : gen_ppn_ne
      reg [PADDR_WIDTH-13:0] hit_paddr_hi_r;
      reg                    hit_entry_fault_r;
      integer k;
      always @(*) begin
        hit_paddr_hi_r    = {(PADDR_WIDTH-12){1'b0}};
        hit_entry_fault_r = 1'b0;
        for (k = 0; k < NUM_ENTRIES; k = k + 1) begin
          if (match_vec[k]) begin
            hit_paddr_hi_r    = hit_paddr_hi_r | entry_paddr_hi[k];
            hit_entry_fault_r = hit_entry_fault_r | entry_fault_q[k];
          end
        end
      end
      assign final_paddr_hi  = is_bare ? vaddr_w_i[PADDR_WIDTH-1:12] : hit_paddr_hi_r;
      assign hit_entry_fault = hit_entry_fault_r;
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Output Assignments
  // --------------------------------------------------------------------------
  // Hit: in Bare mode, always hit; in Sv39 mode, CAM hit or immediate canonical fault
  assign hit_o = lookup_valid_i && (is_bare || tlb_hit || canonical_fault);

  // PADDR: Page offset [11:2] is always vaddr_w_i[11:2]
  assign paddr_w_o = {final_paddr_hi, vaddr_w_i[11:2]};

  // Page Fault: canonical address error or entry marked as fault
  assign page_fault_o = lookup_valid_i && !is_bare && (canonical_fault || (tlb_hit && hit_entry_fault));

  // Refill request to L2-TLB on Sv39 miss (Registered to break cross-stage combinational paths)
  assign refill_req_o     = refill_req_q;
  assign refill_vaddr_w_o = refill_vaddr_w_q;

  // --------------------------------------------------------------------------
  // Sequential State & Entry Refill / Flush Management
  // --------------------------------------------------------------------------
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      entry_valid_q     <= {NUM_ENTRIES{1'b0}};
      entry_fault_q     <= {NUM_ENTRIES{1'b0}};
      repl_ptr_q        <= {PTR_BITS{1'b0}};
      pending_vaddr_w_q <= {(VADDR_WIDTH-2){1'b0}};
      refill_busy_q     <= 1'b0;
      refill_req_q      <= 1'b0;
      refill_vaddr_w_q  <= {(VADDR_WIDTH-2){1'b0}};
    end else begin
      // SFENCE.VMA Flush
      if (flush_i) begin
        entry_valid_q    <= {NUM_ENTRIES{1'b0}};
        entry_fault_q    <= {NUM_ENTRIES{1'b0}};
        refill_busy_q    <= 1'b0;
        refill_req_q     <= 1'b0;
      end else begin
        // Capture vaddr whenever not busy (decouples 124-bit datapath CE from CAM lookup_valid_i/tlb_hit!)
        if (!refill_busy_q) begin
          pending_vaddr_w_q <= vaddr_w_i;
          refill_vaddr_w_q  <= vaddr_w_i;
        end

        // Track outstanding refill (Registered request)
        if (lookup_valid_i && !is_bare && !tlb_hit && !canonical_fault && !refill_busy_q) begin
          refill_req_q      <= 1'b1;
          refill_busy_q     <= 1'b1;
        end else begin
          refill_req_q      <= 1'b0;
        end

        // Refill Response Arrival
        if (refill_resp_valid_i && refill_busy_q) begin
          refill_busy_q               <= 1'b0;
          entry_valid_q[repl_ptr_q]   <= 1'b1;
          entry_fault_q[repl_ptr_q]   <= refill_fault_i;
          repl_ptr_q                  <= repl_ptr_q + 1'b1;
        end
      end
    end
  end

endmodule
