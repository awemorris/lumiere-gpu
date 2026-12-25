// ============================================================================
// MMU Subsystem Top-Level (Verilog 2005)
// Parameterized for NUM_HARTS >= 1 (1, 2, 3, ...)
// Contains per-thread micro L1-ITLBs, L1-DTLBs, Shared L2-TLB, and Hardware PTW
// ============================================================================

`include "sukuna_defines.vh"

module sukuna_mmu #(
  parameter NUM_HARTS   = `NUM_HARTS,
  parameter VADDR_WIDTH = `VADDR_WIDTH,
  parameter PADDR_WIDTH = `PADDR_WIDTH,
  parameter XLEN        = `XLEN
)(
  input  wire                                 clk_i,
  input  wire                                 rst_ni,

  // L1-ITLB Lookup interfaces (word-aligned: bits [1:0] omitted)
  input  wire [NUM_HARTS-1:0]                 itlb_lookup_valid_i,
  input  wire [NUM_HARTS*(VADDR_WIDTH-2)-1:0] itlb_vaddr_w_i,
  output wire [NUM_HARTS-1:0]                 itlb_hit_o,
  output wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] itlb_paddr_w_o,
  output wire [NUM_HARTS-1:0]                 itlb_page_fault_o,

  // L1-DTLB Lookup interfaces (word-aligned: bits [1:0] omitted)
  input  wire [NUM_HARTS-1:0]                 dtlb_lookup_valid_i,
  input  wire [NUM_HARTS*(VADDR_WIDTH-2)-1:0] dtlb_vaddr_w_i,
  output wire [NUM_HARTS-1:0]                 dtlb_hit_o,
  output wire [NUM_HARTS*(PADDR_WIDTH-2)-1:0] dtlb_paddr_w_o,
  output wire [NUM_HARTS-1:0]                 dtlb_page_fault_o,

  // Flattened CSR satp registers for all Harts
  input  wire [NUM_HARTS*XLEN-1:0]            satp_i,

  // SFENCE.VMA flush per Hart
  input  wire [NUM_HARTS-1:0]                 sfence_flush_i,

  // Memory interface to L2 Arbiter for Page Table Walker PTE reads (word-aligned)
  output wire                                 ptw_mem_req_valid_o,
  output wire [PADDR_WIDTH-1:2]               ptw_mem_req_paddr_w_o,
  input  wire                                 ptw_mem_req_ready_i,
  input  wire                                 ptw_mem_resp_valid_i,
  input  wire [XLEN-1:0]                      ptw_mem_resp_data_i
);

  localparam integer NUM_CLIENTS = NUM_HARTS * 2; // 0..NUM_HARTS-1: ITLB, NUM_HARTS..2*NUM_HARTS-1: DTLB

  wire [3:0]  satp_mode [0:NUM_HARTS-1];
  wire [15:0] satp_asid [0:NUM_HARTS-1];

  genvar h;
  generate
    for (h = 0; h < NUM_HARTS; h = h + 1) begin : gen_satp_unpack
      assign satp_mode[h] = satp_i[h*XLEN + 60 +: 4];
      assign satp_asid[h] = satp_i[h*XLEN + 44 +: 16];
    end
  endgenerate

  wire [NUM_CLIENTS-1:0]                    refill_req;
  wire [NUM_CLIENTS*(VADDR_WIDTH-2)-1:0]    refill_vaddr_flat;
  reg  [NUM_CLIENTS-1:0]                    refill_resp_valid;
  reg  [NUM_CLIENTS*(PADDR_WIDTH-2)-1:0]    refill_paddr_flat;
  reg  [NUM_CLIENTS-1:0]                    refill_fault;

  // Register sfence_flush_i (SFENCE.VMA flushes IF1 on T+1; TLB clears on T+1 before refetch on T+2!)
  reg  [NUM_HARTS-1:0]                      sfence_flush_q;
  (* max_fanout = 32 *) reg                 l2_sfence_flush_q;
  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      sfence_flush_q    <= {NUM_HARTS{1'b0}};
      l2_sfence_flush_q <= 1'b0;
    end else begin
      sfence_flush_q    <= sfence_flush_i;
      l2_sfence_flush_q <= |sfence_flush_i;
    end
  end

  generate
    for (h = 0; h < NUM_HARTS; h = h + 1) begin : gen_tlb_instances
      sukuna_l1_tlb #(
        .NUM_ENTRIES(`L1_TLB_ENTRIES),
        .VADDR_WIDTH(VADDR_WIDTH),
        .PADDR_WIDTH(PADDR_WIDTH)
      ) u_itlb (
        .clk_i              (clk_i),
        .rst_ni             (rst_ni),
        .satp_mode_i        (satp_mode[h]),
        .satp_asid_i        (satp_asid[h]),
        .priv_mode_i        (2'b00),
        .lookup_valid_i     (itlb_lookup_valid_i[h]),
        .vaddr_w_i          (itlb_vaddr_w_i[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .hit_o              (itlb_hit_o[h]),
        .paddr_w_o          (itlb_paddr_w_o[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .page_fault_o       (itlb_page_fault_o[h]),
        .refill_req_o       (refill_req[h]),
        .refill_vaddr_w_o   (refill_vaddr_flat[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .refill_resp_valid_i(refill_resp_valid[h]),
        .refill_paddr_w_i   (refill_paddr_flat[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .refill_fault_i     (refill_fault[h]),
        .flush_i            (sfence_flush_q[h])
      );

      sukuna_l1_tlb #(
        .NUM_ENTRIES(`L1_TLB_ENTRIES),
        .VADDR_WIDTH(VADDR_WIDTH),
        .PADDR_WIDTH(PADDR_WIDTH)
      ) u_dtlb (
        .clk_i              (clk_i),
        .rst_ni             (rst_ni),
        .satp_mode_i        (satp_mode[h]),
        .satp_asid_i        (satp_asid[h]),
        .priv_mode_i        (2'b00),
        .lookup_valid_i     (dtlb_lookup_valid_i[h]),
        .vaddr_w_i          (dtlb_vaddr_w_i[h*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .hit_o              (dtlb_hit_o[h]),
        .paddr_w_o          (dtlb_paddr_w_o[h*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .page_fault_o       (dtlb_page_fault_o[h]),
        .refill_req_o       (refill_req[NUM_HARTS + h]),
        .refill_vaddr_w_o   (refill_vaddr_flat[(NUM_HARTS + h)*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)]),
        .refill_resp_valid_i(refill_resp_valid[NUM_HARTS + h]),
        .refill_paddr_w_i   (refill_paddr_flat[(NUM_HARTS + h)*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)]),
        .refill_fault_i     (refill_fault[NUM_HARTS + h]),
        .flush_i            (sfence_flush_q[h])
      );
    end
  endgenerate

  // --------------------------------------------------------------------------
  // Arbiter for 2*NUM_HARTS L1-TLBs requesting Shared L2-TLB
  // --------------------------------------------------------------------------
  reg [2:0]              arb_winner_q;
  reg                    arb_busy_q;

  wire                   l2_tlb_req_ready;
  reg                    l2_tlb_req_valid_q;
  reg [1:0]              l2_tlb_req_hart_id_q;
  reg [VADDR_WIDTH-1:0]  l2_tlb_req_vaddr_q;

  reg [2:0] next_grant;
  integer c;
  always @(*) begin
    next_grant = arb_winner_q;
    for (c = 0; c < NUM_CLIENTS; c = c + 1) begin
      if (refill_req[c]) next_grant = c[2:0];
    end
  end

  wire [1:0] next_grant_hart = (next_grant >= NUM_HARTS[2:0]) ?
                               (next_grant[1:0] - NUM_HARTS[1:0]) : next_grant[1:0];

  // --------------------------------------------------------------------------
  // Shared L2-TLB
  // --------------------------------------------------------------------------
  wire                   l2_resp_valid;
  wire [1:0]             l2_resp_hart_id;
  wire [PADDR_WIDTH-1:0] l2_resp_paddr;
  wire                   l2_resp_fault;

  wire                   l2_ptw_req_valid;
  wire [1:0]             l2_ptw_req_hart_id;
  wire [VADDR_WIDTH-1:0] l2_ptw_req_vaddr;
  wire                   ptw_req_ready;

  wire                   ptw_resp_valid;
  wire [1:0]             ptw_resp_hart_id;
  wire [PADDR_WIDTH-1:0] ptw_resp_paddr;
  wire                   ptw_resp_fault;

  sukuna_l2_tlb #(
    .NUM_ENTRIES(`L2_TLB_ENTRIES),
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH)
  ) u_l2_tlb (
    .clk_i              (clk_i),
    .rst_ni             (rst_ni),
    .req_valid_i        (l2_tlb_req_valid_q),
    .req_hart_id_i      (l2_tlb_req_hart_id_q),
    .req_vaddr_i        (l2_tlb_req_vaddr_q),
    .req_ready_o        (l2_tlb_req_ready),
    .resp_valid_o       (l2_resp_valid),
    .resp_hart_id_o     (l2_resp_hart_id),
    .resp_paddr_o       (l2_resp_paddr),
    .resp_fault_o       (l2_resp_fault),
    .ptw_req_valid_o    (l2_ptw_req_valid),
    .ptw_req_hart_id_o  (l2_ptw_req_hart_id),
    .ptw_req_vaddr_o    (l2_ptw_req_vaddr),
    .ptw_req_ready_i    (ptw_req_ready),
    .ptw_resp_valid_i   (ptw_resp_valid),
    .ptw_resp_hart_id_i (ptw_resp_hart_id),
    .ptw_resp_paddr_i   (ptw_resp_paddr),
    .ptw_resp_fault_i   (ptw_resp_fault),
    .flush_i            (l2_sfence_flush_q)
  );

  // --------------------------------------------------------------------------
  // Hardware Page Table Walker (PTW)
  // --------------------------------------------------------------------------
  sukuna_ptw #(
    .NUM_HARTS  (NUM_HARTS),
    .VADDR_WIDTH(VADDR_WIDTH),
    .PADDR_WIDTH(PADDR_WIDTH),
    .XLEN       (XLEN)
  ) u_ptw (
    .clk_i            (clk_i),
    .rst_ni           (rst_ni),
    .req_valid_i      (l2_ptw_req_valid),
    .req_hart_id_i    (l2_ptw_req_hart_id),
    .req_vaddr_i      (l2_ptw_req_vaddr),
    .req_ready_o      (ptw_req_ready),
    .resp_valid_o     (ptw_resp_valid),
    .resp_hart_id_o   (ptw_resp_hart_id),
    .resp_paddr_o     (ptw_resp_paddr),
    .resp_fault_o     (ptw_resp_fault),
    .satp_i           (satp_i),
    .mem_req_valid_o  (ptw_mem_req_valid_o),
    .mem_req_paddr_w_o(ptw_mem_req_paddr_w_o),
    .mem_req_ready_i  (ptw_mem_req_ready_i),
    .mem_resp_valid_i (ptw_mem_resp_valid_i),
    .mem_resp_data_i  (ptw_mem_resp_data_i)
  );

  // --------------------------------------------------------------------------
  // Arbiter Tracking and Response Demultiplexing
  // --------------------------------------------------------------------------
  integer ri;
  always @(*) begin
    refill_resp_valid = {NUM_CLIENTS{1'b0}};
    refill_paddr_flat = {NUM_CLIENTS*(PADDR_WIDTH-2){1'b0}};
    refill_fault      = {NUM_CLIENTS{1'b0}};

    if (l2_resp_valid) begin
      for (ri = 0; ri < NUM_CLIENTS; ri = ri + 1) begin
        if (arb_winner_q == ri[2:0]) begin
          refill_resp_valid[ri] = 1'b1;
          refill_paddr_flat[ri*(PADDR_WIDTH-2) +: (PADDR_WIDTH-2)] = l2_resp_paddr[PADDR_WIDTH-1:2];
          refill_fault[ri]      = l2_resp_fault;
        end
      end
    end
  end

  always @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      arb_winner_q         <= 3'd0;
      arb_busy_q           <= 1'b0;
      l2_tlb_req_valid_q   <= 1'b0;
      l2_tlb_req_hart_id_q <= 2'd0;
      l2_tlb_req_vaddr_q   <= {VADDR_WIDTH{1'b0}};
    end else begin
      if (!arb_busy_q && (|refill_req)) begin
        arb_winner_q         <= next_grant;
        arb_busy_q           <= 1'b1;
        l2_tlb_req_valid_q   <= 1'b1;
        l2_tlb_req_hart_id_q <= next_grant_hart;
        l2_tlb_req_vaddr_q   <= {refill_vaddr_flat[next_grant*(VADDR_WIDTH-2) +: (VADDR_WIDTH-2)], 2'b00};
      end else begin
        l2_tlb_req_valid_q   <= 1'b0;
        if (arb_busy_q && l2_resp_valid) begin
          arb_busy_q <= 1'b0;
        end
      end
    end
  end

  wire _unused_mmu = &{1'b0, l2_tlb_req_ready, l2_resp_hart_id, 1'b0};

endmodule
