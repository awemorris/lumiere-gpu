/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * cmd.c: structured GHCI 1.0/1.1 ring command table and dispatcher.
 */

#include "fw.h"
#include "ghci_cmd.h"
#include "ghci_v003.h"

typedef void (*cmd_handler)(struct fw_command *command);

struct cmd_entry {
	uint8_t number;
	cmd_handler handler;
};

static const struct cmd_entry cmd_table[] = {
	{ GHCI_CMD_VM_MAP, fw_cmd_vm_map_packet },
	{ GHCI_CMD_VM_UNMAP, fw_cmd_vm_unmap_packet },
	{ GHCI_CMD_SESSION_OPEN, fw_cmd_session_open_packet },
	{ GHCI_CMD_SESSION_CLOSE, fw_cmd_session_close_packet },
	{ GHCI_CMD_BIND_SESSION, fw_cmd_bind_session_packet },
	{ GHCI_CMD_FAULT_LOG_SETUP, fw_cmd_fault_log_setup_packet },
	{ GHCI_CMD_VM_QUERY_PT_MEM, fw_cmd_vm_query_pt_mem_packet },
	{ GHCI_CMD_MMU_ENABLE, fw_cmd_mmu_enable_packet },
	{ GHCI_CMD_BIND_PIPELINE, fw_cmd_bind_pipeline_pso },
	{ GHCI_CMD_BIND_VERTEX_BUFFERS, fw_cmd_bind_vertex_buffers_packet },
	{ GHCI_CMD_BIND_INDEX_BUFFER, fw_cmd_bind_index_buffer_packet },
	{ GHCI_CMD_SET_VIEWPORT, fw_cmd_set_viewport_packet },
	{ GHCI_CMD_SET_SCISSOR, fw_cmd_set_scissor_packet },
	{ GHCI_CMD_SET_DYNAMIC_STATE, fw_cmd_set_dynamic_state_packet },
	{ GHCI_CMD_DRAW, fw_cmd_draw_packet },
	{ GHCI_CMD_DRAW_INDEXED, fw_cmd_draw_indexed_packet },
	{ GHCI_CMD_DRAW_INDIRECT, fw_cmd_draw_indirect_packet },
	{ GHCI_CMD_BEGIN_RENDER_PASS, fw_cmd_begin_render_pass_packet },
	{ GHCI_CMD_END_RENDER_PASS, fw_cmd_end_render_pass_packet },
	{ GHCI_CMD_DISPATCH_INDIRECT, fw_cmd_dispatch_indirect_packet },
	{ GHCI_CMD_DISPATCH_BASE, fw_cmd_dispatch_base_packet },
	{ GHCI_CMD_DISPATCH, fw_cmd_dispatch_packet },
	{ GHCI_CMD_BARRIER, fw_cmd_barrier_packet },
	{ GHCI_CMD_BARRIER2, fw_cmd_barrier2_packet },
	{ GHCI_CMD_BIND_DESCRIPTOR_TABLE, fw_cmd_bind_descriptor_table_packet },
	{ GHCI_CMD_DRAW_MESH_TASKS, fw_cmd_draw_mesh_tasks_packet },
	{ GHCI_CMD_LOAD_CONST, fw_cmd_load_const_packet },
	{ GHCI_CMD_EXECUTE_COMMANDS, fw_cmd_execute_commands_packet },
	{ GHCI_CMD_COPY_BUFFER, fw_cmd_copy_buffer_packet },
	{ GHCI_CMD_COPY_IMAGE, fw_cmd_copy_image_packet },
	{ GHCI_CMD_BLIT, fw_cmd_blit_packet },
	{ GHCI_CMD_FILL_BUFFER, fw_cmd_fill_buffer_packet },
	{ GHCI_CMD_RESOLVE_IMAGE, fw_cmd_resolve_image_packet },
	{ GHCI_CMD_COPY_BUFFER_TO_IMAGE, fw_cmd_copy_buffer_to_image_packet },
	{ GHCI_CMD_COPY_IMAGE_TO_BUFFER, fw_cmd_copy_image_to_buffer_packet },
	{ GHCI_CMD_WRITE_TIMESTAMP, fw_cmd_write_timestamp_packet },
	{ GHCI_CMD_BEGIN_QUERY, fw_cmd_begin_query_packet },
	{ GHCI_CMD_END_QUERY, fw_cmd_end_query_packet },
	{ GHCI_CMD_WRITE_MEM, fw_cmd_write_mem_packet },
};

void
fw_command_decode(
	struct fw_command *command)
{
	uint32_t index;
	uint32_t count = (uint32_t)(sizeof(cmd_table) / sizeof(cmd_table[0]));

	command->status = FW_VK_SUCCESS;
	command->aux = 0;
	command->stop = 0;

	for (index = 0; index < count; index++) {
		if ((uint32_t)cmd_table[index].number == command->number)
			break;
	}

	if (index == count) {
		command->status = FW_VK_ERROR_UNKNOWN;
		command->stop = 1;
		return;
	}

	cmd_table[index].handler(command);

	if (command->reader->error && command->status == FW_VK_SUCCESS) {
		command->status = FW_VK_ERROR_FORMAT_NOT_SUPPORTED;
		command->stop = 1;
	}
}
