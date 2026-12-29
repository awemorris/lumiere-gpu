/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Two-world bridge interface between the mirrored-world software test backend
 * (backend.c) and the Linux-world module wrapper (module.c) of ikvf_test.ko.
 *
 * Uses only basic C types so both compilation worlds can include this header
 * without pulling in either Linux kernel headers or mirrored kapi headers.
 */

#ifndef IKVF_TEST_BACKEND_BRIDGE_H
#define IKVF_TEST_BACKEND_BRIDGE_H

/* Starts the software GPU test backend and registers /dev/gpu0. */
int ikvf_test_backend_start(unsigned long long dma_max_address);

/* Unregisters the software GPU test backend and stops its worker thread. */
int ikvf_test_backend_stop(void);

/* Reports a device-wide error through drv_gpu_report_error(). */
void ikvf_test_backend_report_error(int error);

/* Sets the simulated job completion delay in milliseconds. */
void ikvf_test_backend_set_job_delay_ms(unsigned int milliseconds);

/* Holds (nonzero) or releases (zero) queued job completions. */
void ikvf_test_backend_set_job_hold(int hold);

/* Returns the total number of times display->events() has been called. */
unsigned long long ikvf_test_backend_display_events_count(void);

/* Advances the display topology sequence and notifies listeners; returns new seq. */
unsigned long long ikvf_test_backend_bump_display_seq(void);

#endif /* IKVF_TEST_BACKEND_BRIDGE_H */
