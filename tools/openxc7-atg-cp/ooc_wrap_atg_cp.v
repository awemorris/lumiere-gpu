`timescale 1ns / 1ps
`default_nettype none
// Auto-generated OOC benchmark wrapper for atg_cp
// Bare DUT ports: IN=1322 bits, OUT_CLK=1461 bits, OUT_PCLK=0 bits
module ooc_wrap_atg_cp (
    input wire clk,
    input wire rst_n,
    input wire i_data,
    output reg o_parity
);

    reg [1321:0] in_sr;
    always @(posedge clk) begin
        in_sr <= {in_sr[1320:0], i_data};
    end

    wire [15:0] dut_o_active_sess_id;
    wire [3:0] dut_o_active_session;
    wire [31:0] dut_o_aperture_base;
    wire [31:0] dut_o_aperture_limit;
    wire [31:0] dut_o_bind_epoch;
    wire dut_o_blt_kick;
    wire [31:0] dut_o_boot_caps;
    wire dut_o_core_rst_n;
    wire dut_o_cp_fence_ev;
    wire [31:0] dut_o_cp_fence_last;
    wire dut_o_cp_halt;
    wire dut_o_cp_idle;
    wire dut_o_cp_open;
    wire [31:0] dut_o_cpu_st_rdata;
    wire dut_o_cs_kick;
    wire dut_o_cs_mesh;
    wire [5:0] dut_o_d_idx;
    wire [5:0] dut_o_d_ridx;
    wire [31:0] dut_o_d_wdata;
    wire dut_o_d_we;
    wire [31:0] dut_o_d_wmask;
    wire [1:0] dut_o_dc_err;
    wire dut_o_desc_bind_cs;
    wire dut_o_desc_bind_kind;
    wire [2:0] dut_o_desc_bind_set;
    wire [15:0] dut_o_desc_bind_size;
    wire [63:0] dut_o_desc_bind_va;
    wire dut_o_desc_bind_valid;
    wire dut_o_desc_inval;
    wire [31:0] dut_o_done_epoch;
    wire dut_o_draw_kick;
    wire dut_o_fault_session_clear;
    wire [7:0] dut_o_fault_session_tag;
    wire [31:0] dut_o_flip_base;
    wire dut_o_flip_plane;
    wire dut_o_flip_valid;
    wire dut_o_fw_ready;
    wire [9:0] dut_o_hcr_ridx;
    wire [31:0] dut_o_hcr_wdata;
    wire dut_o_hcr_we;
    wire [9:0] dut_o_hcr_widx;
    wire [31:0] dut_o_hcr_wmask;
    wire [3:0] dut_o_inv;
    wire dut_o_irq;
    wire dut_o_l2_flush;
    wire dut_o_lc_kick;
    wire dut_o_mc_flush;
    wire [3:0] dut_o_mc_flush_rep;
    wire dut_o_mc_quiesce;
    wire dut_o_occ_clear;
    wire dut_o_raw_kick;
    wire [31:0] dut_o_reg_rdata;
    wire [63:0] dut_o_req_be;
    wire dut_o_req_chk;
    wire [25:0] dut_o_req_line;
    wire [5:0] dut_o_req_slot;
    wire [7:0] dut_o_req_tag;
    wire dut_o_req_valid;
    wire [511:0] dut_o_req_wdata;
    wire dut_o_req_write;
    wire [31:0] dut_o_sb_rdata;
    wire [9:0] dut_o_st_idx;
    wire [31:0] dut_o_st_wdata;
    wire dut_o_st_we;
    wire [31:0] dut_o_submit_epoch;
    wire dut_o_u_fw;
    wire [1:0] dut_o_u_req;
    wire [6:0] dut_o_u_side;
    wire [7:0] dut_o_u_tag;
    wire [31:0] dut_o_v_addr;
    wire [31:0] dut_o_v_addr_hi;
    wire [15:0] dut_o_v_dwords;
    wire [31:0] dut_o_v_hdr;
    wire [7:0] dut_o_v_tag;
    wire dut_o_v_valid;
    wire dut_o_win_en;

    atg_cp u_dut (
        .clk(clk),
        .rst_n(rst_n),
        .active_sess_id_ext(in_sr[15:0]),
        .blt_busy(in_sr[16]),
        .blt_error(in_sr[17]),
        .blt_error_kind(in_sr[21:18]),
        .busy_ext(in_sr[29:22]),
        .cpu_fault(in_sr[30]),
        .cpu_fault_addr(in_sr[62:31]),
        .cpu_result(in_sr[63]),
        .cpu_st_ridx(in_sr[73:64]),
        .cpu_stall(in_sr[74]),
        .d_rdata(in_sr[106:75]),
        .dc_ev(in_sr[109:107]),
        .dc_idle(in_sr[110]),
        .dc_irq_display(in_sr[111]),
        .dc_pending(in_sr[113:112]),
        .diag_cp_pc(in_sr[145:114]),
        .diag_cp_status(in_sr[177:146]),
        .diag_pipe_fsm(in_sr[209:178]),
        .f_chk(in_sr[210]),
        .f_slot(in_sr[216:211]),
        .frame_count(in_sr[248:217]),
        .fw_active(in_sr[249]),
        .fw_data(in_sr[281:250]),
        .fw_last(in_sr[282]),
        .fw_side(in_sr[289:283]),
        .fw_valid(in_sr[290]),
        .l2_flush_done(in_sr[291]),
        .l2_idle(in_sr[292]),
        .mc_fault(in_sr[293]),
        .mc_fault_addr(in_sr[325:294]),
        .mc_fault_client(in_sr[333:326]),
        .mc_fault_mem(in_sr[334]),
        .mc_fault_prot(in_sr[335]),
        .mc_fault_req_tag(in_sr[343:336]),
        .mc_fault_sess_id(in_sr[359:344]),
        .mc_fault_tag(in_sr[367:360]),
        .mc_fault_write(in_sr[368]),
        .mc_idle(in_sr[369]),
        .mem_ready(in_sr[370]),
        .mmu_fault(in_sr[371]),
        .mmu_fault_addr(in_sr[403:372]),
        .mmu_fault_client(in_sr[411:404]),
        .mmu_fault_kind(in_sr[415:412]),
        .mmu_fault_sess_id(in_sr[431:416]),
        .mmu_fault_session(in_sr[435:432]),
        .mmu_fault_write(in_sr[436]),
        .occ_count(in_sr[476:437]),
        .prot_sess_open(in_sr[477]),
        .reg_raddr(in_sr[494:478]),
        .reg_rd(in_sr[495]),
        .reg_waddr(in_sr[512:496]),
        .reg_wdata(in_sr[544:513]),
        .reg_wr(in_sr[545]),
        .reg_wstrb(in_sr[549:546]),
        .req_ready(in_sr[550]),
        .rsp_error(in_sr[551]),
        .rsp_rdata(in_sr[1063:552]),
        .rsp_tag(in_sr[1071:1064]),
        .rsp_valid(in_sr[1072]),
        .rsp_write(in_sr[1073]),
        .sb_idx(in_sr[1079:1074]),
        .sb_re(in_sr[1080]),
        .sb_wdata(in_sr[1112:1081]),
        .sb_we(in_sr[1113]),
        .su_fault_stage(in_sr[1117:1114]),
        .taken(in_sr[1119:1118]),
        .taken_cancel(in_sr[1121:1120]),
        .u_active(in_sr[1122]),
        .u_ok(in_sr[1123]),
        .v_done(in_sr[1124]),
        .vsync(in_sr[1125]),
        .wdt_tag(in_sr[1133:1126]),
        .x_fault(in_sr[1135:1134]),
        .x_fault_addr(in_sr[1199:1136]),
        .x_fault_addr1(in_sr[1263:1200]),
        .x_fault_kind(in_sr[1271:1264]),
        .x_fault_tag(in_sr[1287:1272]),
        .x_fault_wr(in_sr[1289:1288]),
        .x_rdata(in_sr[1321:1290]),
        .active_sess_id(dut_o_active_sess_id),
        .active_session(dut_o_active_session),
        .aperture_base(dut_o_aperture_base),
        .aperture_limit(dut_o_aperture_limit),
        .bind_epoch(dut_o_bind_epoch),
        .blt_kick(dut_o_blt_kick),
        .boot_caps(dut_o_boot_caps),
        .core_rst_n(dut_o_core_rst_n),
        .cp_fence_ev(dut_o_cp_fence_ev),
        .cp_fence_last(dut_o_cp_fence_last),
        .cp_halt(dut_o_cp_halt),
        .cp_idle(dut_o_cp_idle),
        .cp_open(dut_o_cp_open),
        .cpu_st_rdata(dut_o_cpu_st_rdata),
        .cs_kick(dut_o_cs_kick),
        .cs_mesh(dut_o_cs_mesh),
        .d_idx(dut_o_d_idx),
        .d_ridx(dut_o_d_ridx),
        .d_wdata(dut_o_d_wdata),
        .d_we(dut_o_d_we),
        .d_wmask(dut_o_d_wmask),
        .dc_err(dut_o_dc_err),
        .desc_bind_cs(dut_o_desc_bind_cs),
        .desc_bind_kind(dut_o_desc_bind_kind),
        .desc_bind_set(dut_o_desc_bind_set),
        .desc_bind_size(dut_o_desc_bind_size),
        .desc_bind_va(dut_o_desc_bind_va),
        .desc_bind_valid(dut_o_desc_bind_valid),
        .desc_inval(dut_o_desc_inval),
        .done_epoch(dut_o_done_epoch),
        .draw_kick(dut_o_draw_kick),
        .fault_session_clear(dut_o_fault_session_clear),
        .fault_session_tag(dut_o_fault_session_tag),
        .flip_base(dut_o_flip_base),
        .flip_plane(dut_o_flip_plane),
        .flip_valid(dut_o_flip_valid),
        .fw_ready(dut_o_fw_ready),
        .hcr_ridx(dut_o_hcr_ridx),
        .hcr_wdata(dut_o_hcr_wdata),
        .hcr_we(dut_o_hcr_we),
        .hcr_widx(dut_o_hcr_widx),
        .hcr_wmask(dut_o_hcr_wmask),
        .inv(dut_o_inv),
        .irq(dut_o_irq),
        .l2_flush(dut_o_l2_flush),
        .lc_kick(dut_o_lc_kick),
        .mc_flush(dut_o_mc_flush),
        .mc_flush_rep(dut_o_mc_flush_rep),
        .mc_quiesce(dut_o_mc_quiesce),
        .occ_clear(dut_o_occ_clear),
        .raw_kick(dut_o_raw_kick),
        .reg_rdata(dut_o_reg_rdata),
        .req_be(dut_o_req_be),
        .req_chk(dut_o_req_chk),
        .req_line(dut_o_req_line),
        .req_slot(dut_o_req_slot),
        .req_tag(dut_o_req_tag),
        .req_valid(dut_o_req_valid),
        .req_wdata(dut_o_req_wdata),
        .req_write(dut_o_req_write),
        .sb_rdata(dut_o_sb_rdata),
        .st_idx(dut_o_st_idx),
        .st_wdata(dut_o_st_wdata),
        .st_we(dut_o_st_we),
        .submit_epoch(dut_o_submit_epoch),
        .u_fw(dut_o_u_fw),
        .u_req(dut_o_u_req),
        .u_side(dut_o_u_side),
        .u_tag(dut_o_u_tag),
        .v_addr(dut_o_v_addr),
        .v_addr_hi(dut_o_v_addr_hi),
        .v_dwords(dut_o_v_dwords),
        .v_hdr(dut_o_v_hdr),
        .v_tag(dut_o_v_tag),
        .v_valid(dut_o_v_valid),
        .win_en(dut_o_win_en)
    );

    reg [1460:0] oclk_s0;
    always @(posedge clk) oclk_s0 <= {dut_o_active_sess_id, dut_o_active_session, dut_o_aperture_base, dut_o_aperture_limit, dut_o_bind_epoch, dut_o_blt_kick, dut_o_boot_caps, dut_o_core_rst_n, dut_o_cp_fence_ev, dut_o_cp_fence_last, dut_o_cp_halt, dut_o_cp_idle, dut_o_cp_open, dut_o_cpu_st_rdata, dut_o_cs_kick, dut_o_cs_mesh, dut_o_d_idx, dut_o_d_ridx, dut_o_d_wdata, dut_o_d_we, dut_o_d_wmask, dut_o_dc_err, dut_o_desc_bind_cs, dut_o_desc_bind_kind, dut_o_desc_bind_set, dut_o_desc_bind_size, dut_o_desc_bind_va, dut_o_desc_bind_valid, dut_o_desc_inval, dut_o_done_epoch, dut_o_draw_kick, dut_o_fault_session_clear, dut_o_fault_session_tag, dut_o_flip_base, dut_o_flip_plane, dut_o_flip_valid, dut_o_fw_ready, dut_o_hcr_ridx, dut_o_hcr_wdata, dut_o_hcr_we, dut_o_hcr_widx, dut_o_hcr_wmask, dut_o_inv, dut_o_irq, dut_o_l2_flush, dut_o_lc_kick, dut_o_mc_flush, dut_o_mc_flush_rep, dut_o_mc_quiesce, dut_o_occ_clear, dut_o_raw_kick, dut_o_reg_rdata, dut_o_req_be, dut_o_req_chk, dut_o_req_line, dut_o_req_slot, dut_o_req_tag, dut_o_req_valid, dut_o_req_wdata, dut_o_req_write, dut_o_sb_rdata, dut_o_st_idx, dut_o_st_wdata, dut_o_st_we, dut_o_submit_epoch, dut_o_u_fw, dut_o_u_req, dut_o_u_side, dut_o_u_tag, dut_o_v_addr, dut_o_v_addr_hi, dut_o_v_dwords, dut_o_v_hdr, dut_o_v_tag, dut_o_v_valid, dut_o_win_en};
    reg [243:0] oclk_s1;
    always @(posedge clk) begin
        oclk_s1[0] <= ^oclk_s0[5:0];
        oclk_s1[1] <= ^oclk_s0[11:6];
        oclk_s1[2] <= ^oclk_s0[17:12];
        oclk_s1[3] <= ^oclk_s0[23:18];
        oclk_s1[4] <= ^oclk_s0[29:24];
        oclk_s1[5] <= ^oclk_s0[35:30];
        oclk_s1[6] <= ^oclk_s0[41:36];
        oclk_s1[7] <= ^oclk_s0[47:42];
        oclk_s1[8] <= ^oclk_s0[53:48];
        oclk_s1[9] <= ^oclk_s0[59:54];
        oclk_s1[10] <= ^oclk_s0[65:60];
        oclk_s1[11] <= ^oclk_s0[71:66];
        oclk_s1[12] <= ^oclk_s0[77:72];
        oclk_s1[13] <= ^oclk_s0[83:78];
        oclk_s1[14] <= ^oclk_s0[89:84];
        oclk_s1[15] <= ^oclk_s0[95:90];
        oclk_s1[16] <= ^oclk_s0[101:96];
        oclk_s1[17] <= ^oclk_s0[107:102];
        oclk_s1[18] <= ^oclk_s0[113:108];
        oclk_s1[19] <= ^oclk_s0[119:114];
        oclk_s1[20] <= ^oclk_s0[125:120];
        oclk_s1[21] <= ^oclk_s0[131:126];
        oclk_s1[22] <= ^oclk_s0[137:132];
        oclk_s1[23] <= ^oclk_s0[143:138];
        oclk_s1[24] <= ^oclk_s0[149:144];
        oclk_s1[25] <= ^oclk_s0[155:150];
        oclk_s1[26] <= ^oclk_s0[161:156];
        oclk_s1[27] <= ^oclk_s0[167:162];
        oclk_s1[28] <= ^oclk_s0[173:168];
        oclk_s1[29] <= ^oclk_s0[179:174];
        oclk_s1[30] <= ^oclk_s0[185:180];
        oclk_s1[31] <= ^oclk_s0[191:186];
        oclk_s1[32] <= ^oclk_s0[197:192];
        oclk_s1[33] <= ^oclk_s0[203:198];
        oclk_s1[34] <= ^oclk_s0[209:204];
        oclk_s1[35] <= ^oclk_s0[215:210];
        oclk_s1[36] <= ^oclk_s0[221:216];
        oclk_s1[37] <= ^oclk_s0[227:222];
        oclk_s1[38] <= ^oclk_s0[233:228];
        oclk_s1[39] <= ^oclk_s0[239:234];
        oclk_s1[40] <= ^oclk_s0[245:240];
        oclk_s1[41] <= ^oclk_s0[251:246];
        oclk_s1[42] <= ^oclk_s0[257:252];
        oclk_s1[43] <= ^oclk_s0[263:258];
        oclk_s1[44] <= ^oclk_s0[269:264];
        oclk_s1[45] <= ^oclk_s0[275:270];
        oclk_s1[46] <= ^oclk_s0[281:276];
        oclk_s1[47] <= ^oclk_s0[287:282];
        oclk_s1[48] <= ^oclk_s0[293:288];
        oclk_s1[49] <= ^oclk_s0[299:294];
        oclk_s1[50] <= ^oclk_s0[305:300];
        oclk_s1[51] <= ^oclk_s0[311:306];
        oclk_s1[52] <= ^oclk_s0[317:312];
        oclk_s1[53] <= ^oclk_s0[323:318];
        oclk_s1[54] <= ^oclk_s0[329:324];
        oclk_s1[55] <= ^oclk_s0[335:330];
        oclk_s1[56] <= ^oclk_s0[341:336];
        oclk_s1[57] <= ^oclk_s0[347:342];
        oclk_s1[58] <= ^oclk_s0[353:348];
        oclk_s1[59] <= ^oclk_s0[359:354];
        oclk_s1[60] <= ^oclk_s0[365:360];
        oclk_s1[61] <= ^oclk_s0[371:366];
        oclk_s1[62] <= ^oclk_s0[377:372];
        oclk_s1[63] <= ^oclk_s0[383:378];
        oclk_s1[64] <= ^oclk_s0[389:384];
        oclk_s1[65] <= ^oclk_s0[395:390];
        oclk_s1[66] <= ^oclk_s0[401:396];
        oclk_s1[67] <= ^oclk_s0[407:402];
        oclk_s1[68] <= ^oclk_s0[413:408];
        oclk_s1[69] <= ^oclk_s0[419:414];
        oclk_s1[70] <= ^oclk_s0[425:420];
        oclk_s1[71] <= ^oclk_s0[431:426];
        oclk_s1[72] <= ^oclk_s0[437:432];
        oclk_s1[73] <= ^oclk_s0[443:438];
        oclk_s1[74] <= ^oclk_s0[449:444];
        oclk_s1[75] <= ^oclk_s0[455:450];
        oclk_s1[76] <= ^oclk_s0[461:456];
        oclk_s1[77] <= ^oclk_s0[467:462];
        oclk_s1[78] <= ^oclk_s0[473:468];
        oclk_s1[79] <= ^oclk_s0[479:474];
        oclk_s1[80] <= ^oclk_s0[485:480];
        oclk_s1[81] <= ^oclk_s0[491:486];
        oclk_s1[82] <= ^oclk_s0[497:492];
        oclk_s1[83] <= ^oclk_s0[503:498];
        oclk_s1[84] <= ^oclk_s0[509:504];
        oclk_s1[85] <= ^oclk_s0[515:510];
        oclk_s1[86] <= ^oclk_s0[521:516];
        oclk_s1[87] <= ^oclk_s0[527:522];
        oclk_s1[88] <= ^oclk_s0[533:528];
        oclk_s1[89] <= ^oclk_s0[539:534];
        oclk_s1[90] <= ^oclk_s0[545:540];
        oclk_s1[91] <= ^oclk_s0[551:546];
        oclk_s1[92] <= ^oclk_s0[557:552];
        oclk_s1[93] <= ^oclk_s0[563:558];
        oclk_s1[94] <= ^oclk_s0[569:564];
        oclk_s1[95] <= ^oclk_s0[575:570];
        oclk_s1[96] <= ^oclk_s0[581:576];
        oclk_s1[97] <= ^oclk_s0[587:582];
        oclk_s1[98] <= ^oclk_s0[593:588];
        oclk_s1[99] <= ^oclk_s0[599:594];
        oclk_s1[100] <= ^oclk_s0[605:600];
        oclk_s1[101] <= ^oclk_s0[611:606];
        oclk_s1[102] <= ^oclk_s0[617:612];
        oclk_s1[103] <= ^oclk_s0[623:618];
        oclk_s1[104] <= ^oclk_s0[629:624];
        oclk_s1[105] <= ^oclk_s0[635:630];
        oclk_s1[106] <= ^oclk_s0[641:636];
        oclk_s1[107] <= ^oclk_s0[647:642];
        oclk_s1[108] <= ^oclk_s0[653:648];
        oclk_s1[109] <= ^oclk_s0[659:654];
        oclk_s1[110] <= ^oclk_s0[665:660];
        oclk_s1[111] <= ^oclk_s0[671:666];
        oclk_s1[112] <= ^oclk_s0[677:672];
        oclk_s1[113] <= ^oclk_s0[683:678];
        oclk_s1[114] <= ^oclk_s0[689:684];
        oclk_s1[115] <= ^oclk_s0[695:690];
        oclk_s1[116] <= ^oclk_s0[701:696];
        oclk_s1[117] <= ^oclk_s0[707:702];
        oclk_s1[118] <= ^oclk_s0[713:708];
        oclk_s1[119] <= ^oclk_s0[719:714];
        oclk_s1[120] <= ^oclk_s0[725:720];
        oclk_s1[121] <= ^oclk_s0[731:726];
        oclk_s1[122] <= ^oclk_s0[737:732];
        oclk_s1[123] <= ^oclk_s0[743:738];
        oclk_s1[124] <= ^oclk_s0[749:744];
        oclk_s1[125] <= ^oclk_s0[755:750];
        oclk_s1[126] <= ^oclk_s0[761:756];
        oclk_s1[127] <= ^oclk_s0[767:762];
        oclk_s1[128] <= ^oclk_s0[773:768];
        oclk_s1[129] <= ^oclk_s0[779:774];
        oclk_s1[130] <= ^oclk_s0[785:780];
        oclk_s1[131] <= ^oclk_s0[791:786];
        oclk_s1[132] <= ^oclk_s0[797:792];
        oclk_s1[133] <= ^oclk_s0[803:798];
        oclk_s1[134] <= ^oclk_s0[809:804];
        oclk_s1[135] <= ^oclk_s0[815:810];
        oclk_s1[136] <= ^oclk_s0[821:816];
        oclk_s1[137] <= ^oclk_s0[827:822];
        oclk_s1[138] <= ^oclk_s0[833:828];
        oclk_s1[139] <= ^oclk_s0[839:834];
        oclk_s1[140] <= ^oclk_s0[845:840];
        oclk_s1[141] <= ^oclk_s0[851:846];
        oclk_s1[142] <= ^oclk_s0[857:852];
        oclk_s1[143] <= ^oclk_s0[863:858];
        oclk_s1[144] <= ^oclk_s0[869:864];
        oclk_s1[145] <= ^oclk_s0[875:870];
        oclk_s1[146] <= ^oclk_s0[881:876];
        oclk_s1[147] <= ^oclk_s0[887:882];
        oclk_s1[148] <= ^oclk_s0[893:888];
        oclk_s1[149] <= ^oclk_s0[899:894];
        oclk_s1[150] <= ^oclk_s0[905:900];
        oclk_s1[151] <= ^oclk_s0[911:906];
        oclk_s1[152] <= ^oclk_s0[917:912];
        oclk_s1[153] <= ^oclk_s0[923:918];
        oclk_s1[154] <= ^oclk_s0[929:924];
        oclk_s1[155] <= ^oclk_s0[935:930];
        oclk_s1[156] <= ^oclk_s0[941:936];
        oclk_s1[157] <= ^oclk_s0[947:942];
        oclk_s1[158] <= ^oclk_s0[953:948];
        oclk_s1[159] <= ^oclk_s0[959:954];
        oclk_s1[160] <= ^oclk_s0[965:960];
        oclk_s1[161] <= ^oclk_s0[971:966];
        oclk_s1[162] <= ^oclk_s0[977:972];
        oclk_s1[163] <= ^oclk_s0[983:978];
        oclk_s1[164] <= ^oclk_s0[989:984];
        oclk_s1[165] <= ^oclk_s0[995:990];
        oclk_s1[166] <= ^oclk_s0[1001:996];
        oclk_s1[167] <= ^oclk_s0[1007:1002];
        oclk_s1[168] <= ^oclk_s0[1013:1008];
        oclk_s1[169] <= ^oclk_s0[1019:1014];
        oclk_s1[170] <= ^oclk_s0[1025:1020];
        oclk_s1[171] <= ^oclk_s0[1031:1026];
        oclk_s1[172] <= ^oclk_s0[1037:1032];
        oclk_s1[173] <= ^oclk_s0[1043:1038];
        oclk_s1[174] <= ^oclk_s0[1049:1044];
        oclk_s1[175] <= ^oclk_s0[1055:1050];
        oclk_s1[176] <= ^oclk_s0[1061:1056];
        oclk_s1[177] <= ^oclk_s0[1067:1062];
        oclk_s1[178] <= ^oclk_s0[1073:1068];
        oclk_s1[179] <= ^oclk_s0[1079:1074];
        oclk_s1[180] <= ^oclk_s0[1085:1080];
        oclk_s1[181] <= ^oclk_s0[1091:1086];
        oclk_s1[182] <= ^oclk_s0[1097:1092];
        oclk_s1[183] <= ^oclk_s0[1103:1098];
        oclk_s1[184] <= ^oclk_s0[1109:1104];
        oclk_s1[185] <= ^oclk_s0[1115:1110];
        oclk_s1[186] <= ^oclk_s0[1121:1116];
        oclk_s1[187] <= ^oclk_s0[1127:1122];
        oclk_s1[188] <= ^oclk_s0[1133:1128];
        oclk_s1[189] <= ^oclk_s0[1139:1134];
        oclk_s1[190] <= ^oclk_s0[1145:1140];
        oclk_s1[191] <= ^oclk_s0[1151:1146];
        oclk_s1[192] <= ^oclk_s0[1157:1152];
        oclk_s1[193] <= ^oclk_s0[1163:1158];
        oclk_s1[194] <= ^oclk_s0[1169:1164];
        oclk_s1[195] <= ^oclk_s0[1175:1170];
        oclk_s1[196] <= ^oclk_s0[1181:1176];
        oclk_s1[197] <= ^oclk_s0[1187:1182];
        oclk_s1[198] <= ^oclk_s0[1193:1188];
        oclk_s1[199] <= ^oclk_s0[1199:1194];
        oclk_s1[200] <= ^oclk_s0[1205:1200];
        oclk_s1[201] <= ^oclk_s0[1211:1206];
        oclk_s1[202] <= ^oclk_s0[1217:1212];
        oclk_s1[203] <= ^oclk_s0[1223:1218];
        oclk_s1[204] <= ^oclk_s0[1229:1224];
        oclk_s1[205] <= ^oclk_s0[1235:1230];
        oclk_s1[206] <= ^oclk_s0[1241:1236];
        oclk_s1[207] <= ^oclk_s0[1247:1242];
        oclk_s1[208] <= ^oclk_s0[1253:1248];
        oclk_s1[209] <= ^oclk_s0[1259:1254];
        oclk_s1[210] <= ^oclk_s0[1265:1260];
        oclk_s1[211] <= ^oclk_s0[1271:1266];
        oclk_s1[212] <= ^oclk_s0[1277:1272];
        oclk_s1[213] <= ^oclk_s0[1283:1278];
        oclk_s1[214] <= ^oclk_s0[1289:1284];
        oclk_s1[215] <= ^oclk_s0[1295:1290];
        oclk_s1[216] <= ^oclk_s0[1301:1296];
        oclk_s1[217] <= ^oclk_s0[1307:1302];
        oclk_s1[218] <= ^oclk_s0[1313:1308];
        oclk_s1[219] <= ^oclk_s0[1319:1314];
        oclk_s1[220] <= ^oclk_s0[1325:1320];
        oclk_s1[221] <= ^oclk_s0[1331:1326];
        oclk_s1[222] <= ^oclk_s0[1337:1332];
        oclk_s1[223] <= ^oclk_s0[1343:1338];
        oclk_s1[224] <= ^oclk_s0[1349:1344];
        oclk_s1[225] <= ^oclk_s0[1355:1350];
        oclk_s1[226] <= ^oclk_s0[1361:1356];
        oclk_s1[227] <= ^oclk_s0[1367:1362];
        oclk_s1[228] <= ^oclk_s0[1373:1368];
        oclk_s1[229] <= ^oclk_s0[1379:1374];
        oclk_s1[230] <= ^oclk_s0[1385:1380];
        oclk_s1[231] <= ^oclk_s0[1391:1386];
        oclk_s1[232] <= ^oclk_s0[1397:1392];
        oclk_s1[233] <= ^oclk_s0[1403:1398];
        oclk_s1[234] <= ^oclk_s0[1409:1404];
        oclk_s1[235] <= ^oclk_s0[1415:1410];
        oclk_s1[236] <= ^oclk_s0[1421:1416];
        oclk_s1[237] <= ^oclk_s0[1427:1422];
        oclk_s1[238] <= ^oclk_s0[1433:1428];
        oclk_s1[239] <= ^oclk_s0[1439:1434];
        oclk_s1[240] <= ^oclk_s0[1445:1440];
        oclk_s1[241] <= ^oclk_s0[1451:1446];
        oclk_s1[242] <= ^oclk_s0[1457:1452];
        oclk_s1[243] <= ^oclk_s0[1460:1458];
    end
    reg [40:0] oclk_s2;
    always @(posedge clk) begin
        oclk_s2[0] <= ^oclk_s1[5:0];
        oclk_s2[1] <= ^oclk_s1[11:6];
        oclk_s2[2] <= ^oclk_s1[17:12];
        oclk_s2[3] <= ^oclk_s1[23:18];
        oclk_s2[4] <= ^oclk_s1[29:24];
        oclk_s2[5] <= ^oclk_s1[35:30];
        oclk_s2[6] <= ^oclk_s1[41:36];
        oclk_s2[7] <= ^oclk_s1[47:42];
        oclk_s2[8] <= ^oclk_s1[53:48];
        oclk_s2[9] <= ^oclk_s1[59:54];
        oclk_s2[10] <= ^oclk_s1[65:60];
        oclk_s2[11] <= ^oclk_s1[71:66];
        oclk_s2[12] <= ^oclk_s1[77:72];
        oclk_s2[13] <= ^oclk_s1[83:78];
        oclk_s2[14] <= ^oclk_s1[89:84];
        oclk_s2[15] <= ^oclk_s1[95:90];
        oclk_s2[16] <= ^oclk_s1[101:96];
        oclk_s2[17] <= ^oclk_s1[107:102];
        oclk_s2[18] <= ^oclk_s1[113:108];
        oclk_s2[19] <= ^oclk_s1[119:114];
        oclk_s2[20] <= ^oclk_s1[125:120];
        oclk_s2[21] <= ^oclk_s1[131:126];
        oclk_s2[22] <= ^oclk_s1[137:132];
        oclk_s2[23] <= ^oclk_s1[143:138];
        oclk_s2[24] <= ^oclk_s1[149:144];
        oclk_s2[25] <= ^oclk_s1[155:150];
        oclk_s2[26] <= ^oclk_s1[161:156];
        oclk_s2[27] <= ^oclk_s1[167:162];
        oclk_s2[28] <= ^oclk_s1[173:168];
        oclk_s2[29] <= ^oclk_s1[179:174];
        oclk_s2[30] <= ^oclk_s1[185:180];
        oclk_s2[31] <= ^oclk_s1[191:186];
        oclk_s2[32] <= ^oclk_s1[197:192];
        oclk_s2[33] <= ^oclk_s1[203:198];
        oclk_s2[34] <= ^oclk_s1[209:204];
        oclk_s2[35] <= ^oclk_s1[215:210];
        oclk_s2[36] <= ^oclk_s1[221:216];
        oclk_s2[37] <= ^oclk_s1[227:222];
        oclk_s2[38] <= ^oclk_s1[233:228];
        oclk_s2[39] <= ^oclk_s1[239:234];
        oclk_s2[40] <= ^oclk_s1[243:240];
    end
    reg [6:0] oclk_s3;
    always @(posedge clk) begin
        oclk_s3[0] <= ^oclk_s2[5:0];
        oclk_s3[1] <= ^oclk_s2[11:6];
        oclk_s3[2] <= ^oclk_s2[17:12];
        oclk_s3[3] <= ^oclk_s2[23:18];
        oclk_s3[4] <= ^oclk_s2[29:24];
        oclk_s3[5] <= ^oclk_s2[35:30];
        oclk_s3[6] <= ^oclk_s2[40:36];
    end
    reg [1:0] oclk_s4;
    always @(posedge clk) begin
        oclk_s4[0] <= ^oclk_s3[5:0];
        oclk_s4[1] <= oclk_s3[6];
    end
    always @(posedge clk) o_parity <= ^oclk_s4;

endmodule
`default_nettype wire
