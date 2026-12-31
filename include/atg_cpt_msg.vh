/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cpt_msg.vh: Shared bit-field definitions for G-CPT <-> R-CPT control
 * messages (spec/atg4.md §8.5, §8.9).
 */

localparam integer CPT_BASE_W       = 147;
localparam integer CPT_CHUNK_W      = 64;
localparam integer CPT_MSG_W        = 212;

localparam integer CPT_BIT_CS_MESH    = 46;
localparam integer CPT_BIT_SESS_ABORT = 145;
localparam integer CPT_CHUNK_LSB      = 147;
localparam integer CPT_BIT_IS_CHUNK   = 211;
