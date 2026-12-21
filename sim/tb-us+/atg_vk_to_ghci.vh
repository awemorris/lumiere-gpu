/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vk_to_ghci.vh: translates legacy VkFormat IDs (used in pre-generated
 * sim/vec text vectors) into GhciFormat IDs (ghci.md 8.5) for testbenches
 * driving GhciFormat RTL ports.  0 stays 0 (legacy/none); A8B8G8R8_PACK32
 * aliases R8G8B8A8; unsupported VkFormats map to 8'hFF (GHCI_FMT_INVALID).
 */

function [7:0] vk_to_ghci;
	input [7:0] vk;
	case (vk)
	8'd0:   vk_to_ghci = 8'h00;
	8'd3:   vk_to_ghci = 8'h01;
	8'd4:   vk_to_ghci = 8'h02;
	8'd8:   vk_to_ghci = 8'h03;
	8'd9:   vk_to_ghci = 8'h10;
	8'd10:  vk_to_ghci = 8'h11;
	8'd13:  vk_to_ghci = 8'h12;
	8'd14:  vk_to_ghci = 8'h13;
	8'd16:  vk_to_ghci = 8'h18;
	8'd17:  vk_to_ghci = 8'h19;
	8'd20:  vk_to_ghci = 8'h1A;
	8'd21:  vk_to_ghci = 8'h1B;
	8'd37:  vk_to_ghci = 8'h20;
	8'd38:  vk_to_ghci = 8'h21;
	8'd41:  vk_to_ghci = 8'h22;
	8'd42:  vk_to_ghci = 8'h23;
	8'd43:  vk_to_ghci = 8'h24;
	8'd44:  vk_to_ghci = 8'h28;
	8'd50:  vk_to_ghci = 8'h2C;
	8'd51:  vk_to_ghci = 8'h20;
	8'd52:  vk_to_ghci = 8'h21;
	8'd55:  vk_to_ghci = 8'h22;
	8'd56:  vk_to_ghci = 8'h23;
	8'd57:  vk_to_ghci = 8'h24;
	8'd64:  vk_to_ghci = 8'h04;
	8'd68:  vk_to_ghci = 8'h05;
	8'd70:  vk_to_ghci = 8'h30;
	8'd71:  vk_to_ghci = 8'h31;
	8'd74:  vk_to_ghci = 8'h32;
	8'd75:  vk_to_ghci = 8'h33;
	8'd76:  vk_to_ghci = 8'h34;
	8'd77:  vk_to_ghci = 8'h38;
	8'd78:  vk_to_ghci = 8'h39;
	8'd81:  vk_to_ghci = 8'h3A;
	8'd82:  vk_to_ghci = 8'h3B;
	8'd83:  vk_to_ghci = 8'h3C;
	8'd91:  vk_to_ghci = 8'h40;
	8'd92:  vk_to_ghci = 8'h41;
	8'd95:  vk_to_ghci = 8'h42;
	8'd96:  vk_to_ghci = 8'h43;
	8'd97:  vk_to_ghci = 8'h44;
	8'd98:  vk_to_ghci = 8'h52;
	8'd99:  vk_to_ghci = 8'h53;
	8'd100: vk_to_ghci = 8'h54;
	8'd101: vk_to_ghci = 8'h5A;
	8'd102: vk_to_ghci = 8'h5B;
	8'd103: vk_to_ghci = 8'h5C;
	8'd104: vk_to_ghci = 8'h62;
	8'd105: vk_to_ghci = 8'h63;
	8'd106: vk_to_ghci = 8'h64;
	8'd107: vk_to_ghci = 8'h6A;
	8'd108: vk_to_ghci = 8'h6B;
	8'd109: vk_to_ghci = 8'h6C;
	8'd122: vk_to_ghci = 8'h06;
	8'd123: vk_to_ghci = 8'h07;
	8'd124: vk_to_ghci = 8'h70;
	8'd125: vk_to_ghci = 8'h71;
	8'd126: vk_to_ghci = 8'h72;
	8'd129: vk_to_ghci = 8'h74;
	8'd147: vk_to_ghci = 8'h90;
	8'd148: vk_to_ghci = 8'h91;
	8'd149: vk_to_ghci = 8'h92;
	8'd150: vk_to_ghci = 8'h93;
	8'd151: vk_to_ghci = 8'h94;
	8'd152: vk_to_ghci = 8'h95;
	8'd153: vk_to_ghci = 8'h96;
	8'd154: vk_to_ghci = 8'h97;
	8'd155: vk_to_ghci = 8'h98;
	8'd156: vk_to_ghci = 8'h99;
	default: vk_to_ghci = 8'hFF;
	endcase
endfunction
