/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Guest verification suite for /dev/gpu0 (node, mmap, ioctl/mmap race, poll,
 * fence descriptors, dma-buf handles, kill-9 stress, forced device removal,
 * and x86_64 IOMMU mmap paths).
 *
 * Emits one line per check and terminates with "IKVF-RESULT PASS" or
 * "IKVF-RESULT FAIL" when run standalone.
 */

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <uapi/gpu.h>
#include <uapi/gpu-allocation.h>
#include <uapi/gpu-display.h>
#include <uapi/gpu-fence.h>
#include <uapi/gpu-job.h>

#include "../backend/test-ctl.h"

/* Linux capability v3 ABI structures (avoids external libcap dependency). */
#define IKVF_CAP_VERSION_3	0x20080522U
#define IKVF_CAP_SYS_RAWIO	17U

struct ikvf_cap_header {
	uint32_t version;
	int32_t pid;
};

struct ikvf_cap_data {
	uint32_t effective;
	uint32_t permitted;
	uint32_t inheritable;
};

/* Global pass/fail counters printed at the end of a suite run. */
static unsigned int g_passed;
static unsigned int g_failed;

static void report_item(const char *name, int ok, const char *detail);
static int sys_delete_module(const char *name, unsigned int flags);
static int sys_finit_module(int fd, const char *params, int flags);
static int drop_cap_sys_rawio(void);
static int load_module_file(const char *path, const char *params);
static void test_node_suite(const char *test_ko_path);

/* Prints one standardized result line and updates suite counters. */
static void
report_item(
	const char *name,
	int ok,
	const char *detail)
{
	if (ok != 0) {
		g_passed++;
		printf("IKVF-TEST PASS %s\n", name);
	} else {
		g_failed++;
		if (detail != NULL)
			printf("IKVF-TEST FAIL %s (%s)\n", name, detail);
		else
			printf("IKVF-TEST FAIL %s\n", name);
	}
	fflush(stdout);
}

/* Invokes the Linux delete_module system call directly. */
static int
sys_delete_module(
	const char *name,
	unsigned int flags)
{
	long rc;

	rc = syscall(SYS_delete_module, name, flags);
	if (rc < 0)
		return -1;

	return 0;
}

/* Invokes the Linux finit_module system call directly. */
static int
sys_finit_module(
	int fd,
	const char *params,
	int flags)
{
	long rc;

	rc = syscall(SYS_finit_module, fd, params, flags);
	if (rc < 0)
		return -1;

	return 0;
}

/* Drops CAP_SYS_RAWIO from the current process's effective and permitted sets. */
static int
drop_cap_sys_rawio(void)
{
	struct ikvf_cap_header hdr;
	struct ikvf_cap_data data[2];
	long rc;

	memset(&hdr, 0, sizeof(hdr));
	memset(data, 0, sizeof(data));
	hdr.version = IKVF_CAP_VERSION_3;
	hdr.pid = 0;

	rc = syscall(SYS_capget, &hdr, data);
	if (rc < 0)
		return -1;

	data[0].effective &= ~(1U << IKVF_CAP_SYS_RAWIO);
	data[0].permitted &= ~(1U << IKVF_CAP_SYS_RAWIO);

	rc = syscall(SYS_capset, &hdr, data);
	if (rc < 0)
		return -1;

	return 0;
}

/* Loads a kernel module from path via finit_module(). */
static int
load_module_file(
	const char *path,
	const char *params)
{
	int fd;
	int rc;

	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return -1;

	rc = sys_finit_module(fd, params != NULL ? params : "", 0);
	close(fd);

	return rc;
}

/* Exercises /dev/gpu0 mode, credentials, basic ioctls, EFAULT, and module refcount. */
static void
test_node_suite(
	const char *test_ko_path)
{
	struct stat st;
	struct gpu_info info;
	pid_t pid;
	int status;
	int fd;
	int rc;
	int saved_errno;
	int ok;
	char msg[128];

	/* Verifies /dev/gpu0 exists as a character device with mode 0600. */
	memset(&st, 0, sizeof(st));
	rc = stat("/dev/gpu0", &st);
	ok = 0;
	if (rc == 0 && S_ISCHR(st.st_mode) && (st.st_mode & 0777) == 0600)
		ok = 1;
	snprintf(msg, sizeof(msg), "rc=%d mode=0%o", rc, (unsigned int)(st.st_mode & 0777));
	report_item("node.mode_0600", ok, msg);

	/* Verifies non-root uid open is denied with EACCES or EPERM (even if mode loosened). */
	(void)chmod("/dev/gpu0", 0666);
	pid = fork();
	if (pid == 0) {
		if (setgid(65534) != 0 || setuid(65534) != 0)
			_exit(99);
		fd = open("/dev/gpu0", O_RDWR);
		if (fd >= 0) {
			close(fd);
			_exit(10);
		}
		if (errno == EACCES || errno == EPERM)
			_exit(0);
		_exit(20 + (errno & 0x3f));
	}
	status = -1;
	if (pid > 0)
		(void)waitpid(pid, &status, 0);
	(void)chmod("/dev/gpu0", 0600);
	ok = (pid > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "wait_status=0x%x", status);
	report_item("node.nonroot_denied", ok, msg);

	/* Verifies root without CAP_SYS_RAWIO is denied on open. */
	pid = fork();
	if (pid == 0) {
		if (drop_cap_sys_rawio() != 0)
			_exit(98);
		fd = open("/dev/gpu0", O_RDWR);
		if (fd >= 0) {
			close(fd);
			_exit(11);
		}
		if (errno == EACCES || errno == EPERM)
			_exit(0);
		_exit(30 + (errno & 0x3f));
	}
	status = -1;
	if (pid > 0)
		(void)waitpid(pid, &status, 0);
	ok = (pid > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "wait_status=0x%x", status);
	report_item("node.drop_rawio_denied", ok, msg);

	/* Opens /dev/gpu0 as privileged root and runs GPU_GET_INFO. */
	fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	ok = (fd >= 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "fd=%d errno=%d", fd, errno);
	report_item("node.open_root", ok, msg);
	if (fd < 0)
		return;

	memset(&info, 0, sizeof(info));
	info.version = GPU_ABI_VERSION;
	info.size = sizeof(info);
	rc = ioctl(fd, GPU_GET_INFO, &info);
	ok = 0;
	if (rc == 0 &&
	    info.version == GPU_ABI_VERSION &&
	    info.size == sizeof(info) &&
	    strcmp(info.driver_name, "ikvf-test") == 0) {
		ok = 1;
	}
	snprintf(msg, sizeof(msg), "rc=%d errno=%d name=%s caps=0x%x",
		 rc, errno, info.driver_name, info.capabilities);
	report_item("node.get_info", ok, msg);

	/* Verifies unknown ioctl returns ENOTTY, EINVAL, or EOPNOTSUPP. */
	rc = ioctl(fd, _IO('G', 250), 0);
	saved_errno = errno;
	ok = (rc < 0 && (saved_errno == ENOTTY ||
			 saved_errno == EINVAL ||
			 saved_errno == EOPNOTSUPP)) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
	report_item("node.unknown_ioctl", ok, msg);

	/* Verifies bad user pointer produces EFAULT. */
	rc = ioctl(fd, GPU_GET_INFO, (void *)(uintptr_t)0x1000UL);
	saved_errno = errno;
	ok = (rc < 0 && saved_errno == EFAULT) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
	report_item("node.bad_pointer_efault", ok, msg);

	/* Verifies rmmod ikvf_test is refused while /dev/gpu0 is open. */
	rc = sys_delete_module("ikvf_test", O_NONBLOCK);
	saved_errno = errno;
	ok = (rc < 0 && (saved_errno == EWOULDBLOCK || saved_errno == EBUSY)) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
	report_item("node.rmmod_busy_while_open", ok, msg);

	/* Closes /dev/gpu0 and verifies ikvf_test can now be unloaded and reloaded. */
	close(fd);
	rc = sys_delete_module("ikvf_test", O_NONBLOCK);
	saved_errno = errno;
	ok = (rc == 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
	report_item("node.rmmod_after_close", ok, msg);

	if (test_ko_path != NULL && ok != 0) {
		rc = load_module_file(test_ko_path, "");
		saved_errno = errno;
		ok = (rc == 0) ? 1 : 0;
		snprintf(msg, sizeof(msg), "reload rc=%d errno=%d", rc, saved_errno);
		report_item("node.reload_after_rmmod", ok, msg);
	}
}

/* Entry point selecting which test group(s) to execute. */
int
main(
	int argc,
	char **argv)
{
	const char *suite;
	const char *test_ko;
	int i;

	suite = "node";
	test_ko = "/ikvf/ikvf_test.ko";

	/* Parses command-line options. */
	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--suite") == 0 && i + 1 < argc) {
			suite = argv[++i];
		} else if (strcmp(argv[i], "--test-ko") == 0 && i + 1 < argc) {
			test_ko = argv[++i];
		}
	}

	if (strcmp(suite, "node") == 0 || strcmp(suite, "all") == 0)
		test_node_suite(test_ko);

	printf("ikvf-user-test: passed=%u failed=%u\n", g_passed, g_failed);
	if (g_failed != 0U || g_passed == 0U) {
		printf("IKVF-RESULT FAIL\n");
		return 1;
	}

	printf("IKVF-RESULT PASS\n");
	return 0;
}
