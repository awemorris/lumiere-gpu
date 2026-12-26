/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie4_uscale_plus_rp_stub.v: Lint-only stub for Vivado IP
 * xilinx.com:ip:pcie4_uscale_plus:1.3 (Root Port Gen3 x4, 128-bit @ 250 MHz).
 * Port names and widths match Vivado 2026.1 generated pcie4_uscale_plus HDL.
 * Never used for synthesis or hardware builds.
 */

`timescale 1ns / 1ps
`default_nettype none

/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDPARAM */
module mp_pcie4_uscale_plus_rp (
	output wire [3:0]   pci_exp_txp,
	output wire [3:0]   pci_exp_txn,
	input  wire [3:0]   pci_exp_rxp,
	input  wire [3:0]   pci_exp_rxn,
	input  wire         sys_clk,
	input  wire         sys_clk_gt,
	input  wire         sys_reset,
	output wire         user_clk,
	output wire         user_reset,
	output wire         user_lnk_up,
	input  wire [127:0] s_axis_rq_tdata,
	input  wire [3:0]   s_axis_rq_tkeep,
	input  wire [61:0]  s_axis_rq_tuser,
	input  wire         s_axis_rq_tlast,
	input  wire         s_axis_rq_tvalid,
	output wire [3:0]   s_axis_rq_tready,
	output wire [127:0] m_axis_rc_tdata,
	output wire [3:0]   m_axis_rc_tkeep,
	output wire [74:0]  m_axis_rc_tuser,
	output wire         m_axis_rc_tlast,
	output wire         m_axis_rc_tvalid,
	input  wire         m_axis_rc_tready,
	output wire [127:0] m_axis_cq_tdata,
	output wire [3:0]   m_axis_cq_tkeep,
	output wire [87:0]  m_axis_cq_tuser,
	output wire         m_axis_cq_tlast,
	output wire         m_axis_cq_tvalid,
	input  wire         m_axis_cq_tready,
	input  wire [1:0]   pcie_cq_np_req,
	input  wire [127:0] s_axis_cc_tdata,
	input  wire [3:0]   s_axis_cc_tkeep,
	input  wire [32:0]  s_axis_cc_tuser,
	input  wire         s_axis_cc_tlast,
	input  wire         s_axis_cc_tvalid,
	output wire [3:0]   s_axis_cc_tready,
	output wire [5:0]   cfg_ltssm_state,
	output wire [1:0]   cfg_current_speed,
	output wire [2:0]   cfg_negotiated_width,
	output wire [1:0]   cfg_max_payload,
	output wire [2:0]   cfg_max_read_req,
	input  wire         cfg_link_training_enable,
	input  wire         cfg_config_space_enable,
	input  wire         cfg_hot_reset_in,
	input  wire         cfg_req_pm_transition_l23_ready,
	input  wire [7:0]   cfg_ds_port_number,
	input  wire [7:0]   cfg_ds_bus_number,
	input  wire [4:0]   cfg_ds_device_number,
	input  wire [63:0]  cfg_dsn,
	input  wire         cfg_power_state_change_ack,
	input  wire         cfg_err_cor_in,
	input  wire         cfg_err_uncor_in,
	input  wire [3:0]   cfg_flr_done,
	input  wire [7:0]   cfg_vf_flr_func_num,
	input  wire [0:0]   cfg_vf_flr_done,
	input  wire         cfg_msg_transmit,
	input  wire [2:0]   cfg_msg_transmit_type,
	input  wire [31:0]  cfg_msg_transmit_data,
	input  wire [2:0]   cfg_fc_sel,
	input  wire [3:0]   cfg_interrupt_int,
	input  wire [3:0]   cfg_interrupt_pending,
	input  wire [1:0]   cfg_interrupt_msi_select,
	input  wire [31:0]  cfg_interrupt_msi_int,
	input  wire [31:0]  cfg_interrupt_msi_pending_status,
	input  wire         cfg_interrupt_msi_pending_status_data_enable,
	input  wire [1:0]   cfg_interrupt_msi_pending_status_function_num,
	input  wire [2:0]   cfg_interrupt_msi_attr,
	input  wire         cfg_interrupt_msi_tph_present,
	input  wire [1:0]   cfg_interrupt_msi_tph_type,
	input  wire [7:0]   cfg_interrupt_msi_tph_st_tag,
	input  wire [7:0]   cfg_interrupt_msi_function_number,
	input  wire         cfg_pm_aspm_l1_entry_reject,
	input  wire         cfg_pm_aspm_tx_l0s_entry_disable
);
	assign pci_exp_txp          = 4'd0;
	assign pci_exp_txn          = 4'd0;
	assign user_clk             = sys_clk;
	assign user_reset           = 1'b0;
	assign user_lnk_up          = 1'b0;
	assign s_axis_rq_tready     = 4'd0;
	assign m_axis_rc_tdata      = 128'd0;
	assign m_axis_rc_tkeep      = 4'd0;
	assign m_axis_rc_tuser      = 75'd0;
	assign m_axis_rc_tlast      = 1'b0;
	assign m_axis_rc_tvalid     = 1'b0;
	assign m_axis_cq_tdata      = 128'd0;
	assign m_axis_cq_tkeep      = 4'd0;
	assign m_axis_cq_tuser      = 88'd0;
	assign m_axis_cq_tlast      = 1'b0;
	assign m_axis_cq_tvalid     = 1'b0;
	assign s_axis_cc_tready     = 4'd0;
	assign cfg_ltssm_state      = 6'd0;
	assign cfg_current_speed    = 2'd0;
	assign cfg_negotiated_width = 3'd0;
	assign cfg_max_payload      = 2'd0;
	assign cfg_max_read_req     = 3'd0;
endmodule
/* verilator lint_on UNUSEDPARAM */
/* verilator lint_on DECLFILENAME */
/* verilator lint_on UNUSEDSIGNAL */

`default_nettype wire
