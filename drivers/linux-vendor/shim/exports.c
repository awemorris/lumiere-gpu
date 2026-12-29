/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Symbol exports from ikvf.ko for backend driver modules.
 *
 * The mirrored core symbols below are declared with dummy void(void)
 * prototypes solely to take their addresses for EXPORT_SYMBOL_GPL(); they
 * are never called from the Linux compilation world.  All kapi and shim
 * coordination exports use their authoritative prototypes from ikvf-abi.h.
 */

#include <linux/export.h>

#include "ikvf-abi.h"

/*
 * Mirrored IKVF core and Vulkan wire-codec symbols required by ikvf_ghci.ko.
 * Only their addresses are exported; Linux-world code never calls them.
 */
extern void drv_gpu_boot_framebuffer(void);
extern void drv_gpu_capacity_changed(void);
extern void drv_gpu_complete(void);
extern void drv_gpu_console_within(void);
extern void drv_gpu_display_changed(void);
extern void drv_gpu_register(void);
extern void drv_gpu_report_error(void);
extern void drv_gpu_report_session_error(void);
extern void drv_gpu_shader_ir_bind_view(void);
extern void drv_gpu_shader_ir_free(void);
extern void drv_gpu_shader_optimize(void);
extern void drv_gpu_shader_parse_features(void);
extern void drv_gpu_unregister(void);
extern void drv_i915_wire_read_array(void);
extern void drv_i915_wire_read_u32(void);
extern void drv_i915_wire_read_u64(void);
extern void drv_i915_wire_reply_bytes(void);
extern void drv_i915_wire_reply_u32(void);
extern void drv_i915_wire_reply_u64(void);
extern void i915_vkc_array(void);
extern void i915_vkc_core11_check_device(void);
extern void i915_vkc_core11_defaults(void);
extern void i915_vkc_core12_check_device(void);
extern void i915_vkc_core12_defaults(void);
extern void i915_vkc_depth_resolve(void);
extern void i915_vkc_read_bytes(void);
extern void i915_vkc_read_device_chain(void);
extern void i915_vkc_read_features2(void);
extern void i915_vkc_read_float(void);
extern void i915_vkc_read_properties2(void);
extern void i915_vkc_read_render_pass2(void);
extern void i915_vkc_read_render_pass_chain(void);
extern void i915_vkc_read_string(void);
extern void i915_vkc_render_pass_multiview(void);
extern void i915_vkc_reply_bytes(void);
extern void i915_vkc_reply_core11_features(void);
extern void i915_vkc_reply_core11_properties(void);
extern void i915_vkc_reply_core12_features(void);
extern void i915_vkc_reply_core12_properties(void);
extern void i915_vkc_reply_float(void);
extern void i915_vkc_skip_external_chain(void);

/* Mirrored IKVF core and codec exports (41 symbols). */
EXPORT_SYMBOL_GPL(drv_gpu_boot_framebuffer);
EXPORT_SYMBOL_GPL(drv_gpu_capacity_changed);
EXPORT_SYMBOL_GPL(drv_gpu_complete);
EXPORT_SYMBOL_GPL(drv_gpu_console_within);
EXPORT_SYMBOL_GPL(drv_gpu_display_changed);
EXPORT_SYMBOL_GPL(drv_gpu_register);
EXPORT_SYMBOL_GPL(drv_gpu_report_error);
EXPORT_SYMBOL_GPL(drv_gpu_report_session_error);
EXPORT_SYMBOL_GPL(drv_gpu_shader_ir_bind_view);
EXPORT_SYMBOL_GPL(drv_gpu_shader_ir_free);
EXPORT_SYMBOL_GPL(drv_gpu_shader_optimize);
EXPORT_SYMBOL_GPL(drv_gpu_shader_parse_features);
EXPORT_SYMBOL_GPL(drv_gpu_unregister);
EXPORT_SYMBOL_GPL(drv_i915_wire_read_array);
EXPORT_SYMBOL_GPL(drv_i915_wire_read_u32);
EXPORT_SYMBOL_GPL(drv_i915_wire_read_u64);
EXPORT_SYMBOL_GPL(drv_i915_wire_reply_bytes);
EXPORT_SYMBOL_GPL(drv_i915_wire_reply_u32);
EXPORT_SYMBOL_GPL(drv_i915_wire_reply_u64);
EXPORT_SYMBOL_GPL(i915_vkc_array);
EXPORT_SYMBOL_GPL(i915_vkc_core11_check_device);
EXPORT_SYMBOL_GPL(i915_vkc_core11_defaults);
EXPORT_SYMBOL_GPL(i915_vkc_core12_check_device);
EXPORT_SYMBOL_GPL(i915_vkc_core12_defaults);
EXPORT_SYMBOL_GPL(i915_vkc_depth_resolve);
EXPORT_SYMBOL_GPL(i915_vkc_read_bytes);
EXPORT_SYMBOL_GPL(i915_vkc_read_device_chain);
EXPORT_SYMBOL_GPL(i915_vkc_read_features2);
EXPORT_SYMBOL_GPL(i915_vkc_read_float);
EXPORT_SYMBOL_GPL(i915_vkc_read_properties2);
EXPORT_SYMBOL_GPL(i915_vkc_read_render_pass2);
EXPORT_SYMBOL_GPL(i915_vkc_read_render_pass_chain);
EXPORT_SYMBOL_GPL(i915_vkc_read_string);
EXPORT_SYMBOL_GPL(i915_vkc_render_pass_multiview);
EXPORT_SYMBOL_GPL(i915_vkc_reply_bytes);
EXPORT_SYMBOL_GPL(i915_vkc_reply_core11_features);
EXPORT_SYMBOL_GPL(i915_vkc_reply_core11_properties);
EXPORT_SYMBOL_GPL(i915_vkc_reply_core12_features);
EXPORT_SYMBOL_GPL(i915_vkc_reply_core12_properties);
EXPORT_SYMBOL_GPL(i915_vkc_reply_float);
EXPORT_SYMBOL_GPL(i915_vkc_skip_external_chain);

/* String runtime exports. */
EXPORT_SYMBOL_GPL(ikvf_kern_memcmp);
EXPORT_SYMBOL_GPL(ikvf_kern_strlen);
EXPORT_SYMBOL_GPL(ikvf_kern_snprintf);

/* Heap allocation exports. */
EXPORT_SYMBOL_GPL(ikvf_kern_malloc);
EXPORT_SYMBOL_GPL(ikvf_kern_calloc);
EXPORT_SYMBOL_GPL(ikvf_kern_free);

/* Log and refcount diagnostic exports. */
EXPORT_SYMBOL_GPL(ikvf_kern_logf);
EXPORT_SYMBOL_GPL(ikvf_refcount_bug);

/* Clock exports. */
EXPORT_SYMBOL_GPL(ikvf_clock_ticks);
EXPORT_SYMBOL_GPL(ikvf_kern_ms_to_ticks);
EXPORT_SYMBOL_GPL(ikvf_kern_ns_to_ticks);
EXPORT_SYMBOL_GPL(ikvf_kern_ticks_to_ms);
EXPORT_SYMBOL_GPL(ikvf_kern_ticks_to_ns);

/* MMIO and barrier exports. */
EXPORT_SYMBOL_GPL(ikvf_kern_mmio_read32);
EXPORT_SYMBOL_GPL(ikvf_kern_mmio_write32);
EXPORT_SYMBOL_GPL(ikvf_kern_io_read_barrier);
EXPORT_SYMBOL_GPL(ikvf_kern_io_write_barrier);

/* Lock exports. */
EXPORT_SYMBOL_GPL(ikvf_spin_init);
EXPORT_SYMBOL_GPL(ikvf_spin_lock_irqsave);
EXPORT_SYMBOL_GPL(ikvf_spin_unlock_irqrestore);
EXPORT_SYMBOL_GPL(ikvf_mutex_init);
EXPORT_SYMBOL_GPL(ikvf_mutex_lock);
EXPORT_SYMBOL_GPL(ikvf_mutex_trylock);
EXPORT_SYMBOL_GPL(ikvf_mutex_unlock);

/* Console handover exports. */
EXPORT_SYMBOL_GPL(ikvf_kern_boot_framebuffer);
EXPORT_SYMBOL_GPL(ikvf_kern_text_end);
EXPORT_SYMBOL_GPL(ikvf_kern_text_leave);
EXPORT_SYMBOL_GPL(ikvf_kern_text_restart);
EXPORT_SYMBOL_GPL(ikvf_kern_text_progress_end);
EXPORT_SYMBOL_GPL(ikvf_kern_text_set_return);
EXPORT_SYMBOL_GPL(ikvf_tty_console_input_hold);
EXPORT_SYMBOL_GPL(ikvf_tty_console_input_unhold);

/* Wait-queue and thread exports (implemented in todo-wait.c for now). */
EXPORT_SYMBOL_GPL(ikvf_waitq_init);
EXPORT_SYMBOL_GPL(ikvf_waitq_sequence);
EXPORT_SYMBOL_GPL(ikvf_waitq_sleep);
EXPORT_SYMBOL_GPL(ikvf_waitq_wake_all);
EXPORT_SYMBOL_GPL(ikvf_kern_thread_sleep_until);
EXPORT_SYMBOL_GPL(ikvf_syscall_restart_deadline_after);
EXPORT_SYMBOL_GPL(ikvf_kthread_create);
EXPORT_SYMBOL_GPL(ikvf_thread_start);
EXPORT_SYMBOL_GPL(ikvf_thread_wait);
EXPORT_SYMBOL_GPL(ikvf_kern_thread_start_detached);
EXPORT_SYMBOL_GPL(ikvf_thread_current);
EXPORT_SYMBOL_GPL(ikvf_kern_thread_pid);
EXPORT_SYMBOL_GPL(ikvf_kern_thread_tid);

/* Node, handle, poll, VM, and physical memory exports (todo-node.c for now). */
EXPORT_SYMBOL_GPL(ikvf_cdev_register_managed);
EXPORT_SYMBOL_GPL(ikvf_cdev_unregister);
EXPORT_SYMBOL_GPL(ikvf_cdev_release);
EXPORT_SYMBOL_GPL(ikvf_cdev_file_private);
EXPORT_SYMBOL_GPL(ikvf_cdev_file_set_private);
EXPORT_SYMBOL_GPL(ikvf_cdev_file_status_flags);
EXPORT_SYMBOL_GPL(ikvf_cdev_caller_access);
EXPORT_SYMBOL_GPL(ikvf_kern_caller_is_superuser);
EXPORT_SYMBOL_GPL(ikvf_copyin);
EXPORT_SYMBOL_GPL(ikvf_copyout);
EXPORT_SYMBOL_GPL(ikvf_handle_create);
EXPORT_SYMBOL_GPL(ikvf_handle_get);
EXPORT_SYMBOL_GPL(ikvf_handle_put);
EXPORT_SYMBOL_GPL(ikvf_handle_fd_get);
EXPORT_SYMBOL_GPL(ikvf_handle_fd_install);
EXPORT_SYMBOL_GPL(ikvf_poll_notify);
EXPORT_SYMBOL_GPL(ikvf_poll_notify_object);
EXPORT_SYMBOL_GPL(ikvf_poll_wait_object);
EXPORT_SYMBOL_GPL(ikvf_vm_device_create);
EXPORT_SYMBOL_GPL(ikvf_kern_pmem_alloc_limited);
EXPORT_SYMBOL_GPL(ikvf_kern_pmem_free);
EXPORT_SYMBOL_GPL(ikvf_kern_pmem_to_kernel);
EXPORT_SYMBOL_GPL(ikvf_kern_pmem_map_uncached);
EXPORT_SYMBOL_GPL(ikvf_kern_pmem_unmap_uncached);

/* Linux-world driver coordination and call-tracking exports. */
EXPORT_SYMBOL_GPL(ikvf_driver_attach);
EXPORT_SYMBOL_GPL(ikvf_driver_detach);
EXPORT_SYMBOL_GPL(ikvf_driver_withdraw);
EXPORT_SYMBOL_GPL(ikvf_driver_keep);
EXPORT_SYMBOL_GPL(ikvf_driver_device);
EXPORT_SYMBOL_GPL(ikvf_driver_coherent);
EXPORT_SYMBOL_GPL(ikvf_driver_get);
EXPORT_SYMBOL_GPL(ikvf_driver_put);
EXPORT_SYMBOL_GPL(ikvf_mmio_block);
EXPORT_SYMBOL_GPL(ikvf_pmem_live);
EXPORT_SYMBOL_GPL(ikvf_pmem_abandon);
EXPORT_SYMBOL_GPL(ikvf_node_revoke);
EXPORT_SYMBOL_GPL(ikvf_thread_begin);
EXPORT_SYMBOL_GPL(ikvf_thread_end);
EXPORT_SYMBOL_GPL(ikvf_driver_wait_threads);
EXPORT_SYMBOL_GPL(ikvf_call_begin);
EXPORT_SYMBOL_GPL(ikvf_call_end);
EXPORT_SYMBOL_GPL(ikvf_call_find);
