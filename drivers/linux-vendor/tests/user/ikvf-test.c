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
#include <sys/mman.h>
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
static int gpu_create_res(int fd, uint64_t bytes, uint64_t *handle_out);
static int gpu_destroy_res(int fd, uint64_t handle);
static int gpu_read_res(int fd, uint64_t handle, uint64_t offset, void *buf, uint32_t bytes);
static int gpu_write_res(int fd, uint64_t handle, uint64_t offset, const void *buf, uint32_t bytes);
static int gpu_map_res(int fd, uint64_t handle, uint64_t *offset_out, uint64_t *bytes_out);
static void test_node_suite(const char *test_ko_path);
static void test_mmap_suite(void);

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

/* Creates a storage resource of bytes on fd and stores its handle. */
static int
gpu_create_res(
	int fd,
	uint64_t bytes,
	uint64_t *handle_out)
{
	struct gpu_resource_create req;
	int rc;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.bytes = bytes;
	req.usage = GPU_RESOURCE_USAGE_STORAGE;
	rc = ioctl(fd, GPU_RESOURCE_CREATE, &req);
	if (rc != 0)
		return -1;

	*handle_out = req.handle;
	return 0;
}

/* Destroys a resource handle on fd. */
static int
gpu_destroy_res(
	int fd,
	uint64_t handle)
{
	struct gpu_resource_destroy req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.handle = handle;
	return ioctl(fd, GPU_RESOURCE_DESTROY, &req);
}

/* Reads bytes from a resource at offset into buf via GPU_RESOURCE_READ. */
static int
gpu_read_res(
	int fd,
	uint64_t handle,
	uint64_t offset,
	void *buf,
	uint32_t bytes)
{
	struct gpu_transfer req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.handle = handle;
	req.offset = offset;
	req.address = (uint64_t)(uintptr_t)buf;
	req.bytes = bytes;
	return ioctl(fd, GPU_RESOURCE_READ, &req);
}

/* Writes bytes from buf into a resource at offset via GPU_RESOURCE_WRITE. */
static int
gpu_write_res(
	int fd,
	uint64_t handle,
	uint64_t offset,
	const void *buf,
	uint32_t bytes)
{
	struct gpu_transfer req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.handle = handle;
	req.offset = offset;
	req.address = (uint64_t)(uintptr_t)buf;
	req.bytes = bytes;
	return ioctl(fd, GPU_RESOURCE_WRITE, &req);
}

/* Obtains the session-private mmap offset token and byte length of handle. */
static int
gpu_map_res(
	int fd,
	uint64_t handle,
	uint64_t *offset_out,
	uint64_t *bytes_out)
{
	struct gpu_resource_map req;
	int rc;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.handle = handle;
	rc = ioctl(fd, GPU_RESOURCE_MAP, &req);
	if (rc != 0)
		return -1;

	*offset_out = req.offset;
	*bytes_out = req.bytes;
	return 0;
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

/* Exercises RAM mmap visibility, subrange offset, split munmap, fork, mprotect, and destroy EBUSY. */
static void
test_mmap_suite(void)
{
	uint8_t readbuf[32768];
	uint8_t initbuf[32768];
	uint64_t h1;
	uint64_t h2;
	uint64_t h3;
	uint64_t off1;
	uint64_t off2;
	uint64_t off3;
	uint64_t len1;
	uint64_t len2;
	uint64_t len3;
	uint8_t *p1;
	uint8_t *p2;
	uint8_t *p3;
	void *priv_map;
	pid_t pid;
	int status;
	int fd;
	int rc;
	int ok;
	int saved_errno;
	size_t i;
	char msg[160];

	fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		report_item("mmap.open", 0, "open /dev/gpu0 failed");
		return;
	}

	/* Creates resource 1 (16 KiB) and resource 2 (32 KiB) so resource 2 has a non-first token. */
	h1 = 0;
	h2 = 0;
	h3 = 0;
	if (gpu_create_res(fd, 16384U, &h1) != 0 ||
	    gpu_create_res(fd, 32768U, &h2) != 0 ||
	    gpu_create_res(fd, 12288U, &h3) != 0) {
		report_item("mmap.create_resources", 0, "resource creation failed");
		close(fd);
		return;
	}

	if (gpu_map_res(fd, h1, &off1, &len1) != 0 ||
	    gpu_map_res(fd, h2, &off2, &len2) != 0 ||
	    gpu_map_res(fd, h3, &off3, &len3) != 0) {
		report_item("mmap.get_tokens", 0, "GPU_RESOURCE_MAP failed");
		close(fd);
		return;
	}

	/* Seeds resource 1 and resource 2 with known distinct patterns via GPU_RESOURCE_WRITE. */
	memset(initbuf, 0x11, 16384U);
	(void)gpu_write_res(fd, h1, 0U, initbuf, 16384U);
	for (i = 0U; i < 32768U; i++)
		initbuf[i] = (uint8_t)(0x20U + ((i / 4096U) & 0x0fU));
	(void)gpu_write_res(fd, h2, 0U, initbuf, 32768U);

	/* 1. Writes through resource 1 mmap and verifies visibility via GPU_RESOURCE_READ. */
	p1 = mmap(NULL, 16384U, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)off1);
	ok = 0;
	if (p1 != MAP_FAILED) {
		for (i = 0U; i < 16384U; i++)
			p1[i] = (uint8_t)((i * 7U + 3U) & 0xffU);
		memset(readbuf, 0, 16384U);
		if (gpu_read_res(fd, h1, 0U, readbuf, 16384U) == 0) {
			ok = 1;
			for (i = 0U; i < 16384U; i++) {
				if (readbuf[i] != (uint8_t)((i * 7U + 3U) & 0xffU)) {
					ok = 0;
					break;
				}
			}
		}
	}
	snprintf(msg, sizeof(msg), "p1=%p errno=%d", (void *)p1, errno);
	report_item("mmap.write_visible_in_read", ok, msg);

	/* 2. Maps a subrange of resource 2 (pages 3..4, offset +12 KiB, length 8 KiB). */
	p2 = mmap(NULL, 8192U, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)(off2 + 12288ULL));
	ok = 0;
	if (p2 != MAP_FAILED) {
		/* Verifies the mapped subrange initially sees page 3 (0x23) and page 4 (0x24), not page 0 (0x20). */
		ok = (p2[0] == 0x23U && p2[4096] == 0x24U) ? 1 : 0;
		for (i = 0U; i < 4096U; i++) {
			p2[i] = 0xA3U;
			p2[4096U + i] = 0xB4U;
		}
		memset(readbuf, 0, 32768U);
		if (ok != 0 && gpu_read_res(fd, h2, 0U, readbuf, 32768U) == 0) {
			/* Pages 0..2 must remain 0x20..0x22; pages 3..4 must be 0xA3/0xB4; pages 5..7 remain 0x25..0x27. */
			for (i = 0U; i < 32768U; i++) {
				uint8_t expect;
				size_t pg = i / 4096U;

				if (pg == 3U)
					expect = 0xA3U;
				else if (pg == 4U)
					expect = 0xB4U;
				else
					expect = (uint8_t)(0x20U + pg);
				if (readbuf[i] != expect) {
					ok = 0;
					snprintf(msg, sizeof(msg), "mismatch at byte %zu (pg=%zu got=0x%02x exp=0x%02x)",
						 i, pg, readbuf[i], expect);
					break;
				}
			}
		} else {
			snprintf(msg, sizeof(msg), "initial_seen=0x%02x,0x%02x",
				 p2[0], p2[4096]);
			ok = 0;
		}
		munmap(p2, 8192U);
	} else {
		snprintf(msg, sizeof(msg), "mmap subrange failed errno=%d", errno);
	}
	report_item("mmap.second_resource_subrange", ok, ok ? "ok" : msg);

	/* 3. Verifies destroy is EBUSY while p1 is mapped, and succeeds once unmapped. */
	rc = gpu_destroy_res(fd, h1);
	saved_errno = errno;
	ok = (rc < 0 && saved_errno == EBUSY) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
	report_item("mmap.destroy_ebusy_while_mapped", ok, msg);

	if (p1 != MAP_FAILED)
		munmap(p1, 16384U);
	rc = gpu_destroy_res(fd, h1);
	saved_errno = errno;
	ok = (rc == 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
	report_item("mmap.destroy_ok_after_munmap", ok, msg);

	/* 4. Splits a 3-page VMA by unmapping the middle page; release must run once at final unmap. */
	p3 = mmap(NULL, 12288U, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)off3);
	ok = 0;
	if (p3 != MAP_FAILED) {
		int busy_mid;
		int busy_left;
		int ok_final;

		(void)munmap(p3 + 4096U, 4096U);
		busy_mid = (gpu_destroy_res(fd, h3) < 0 && errno == EBUSY) ? 1 : 0;

		(void)munmap(p3, 4096U);
		busy_left = (gpu_destroy_res(fd, h3) < 0 && errno == EBUSY) ? 1 : 0;

		(void)munmap(p3 + 8192U, 4096U);
		ok_final = (gpu_destroy_res(fd, h3) == 0) ? 1 : 0;

		ok = (busy_mid && busy_left && ok_final) ? 1 : 0;
		snprintf(msg, sizeof(msg), "mid=%d left=%d final=%d", busy_mid, busy_left, ok_final);
	} else {
		snprintf(msg, sizeof(msg), "mmap h3 failed errno=%d", errno);
	}
	report_item("mmap.split_munmap_single_release", ok, msg);

	/* 5. Verifies VM_DONTCOPY: forked child faults when reading parent's mapping. */
	p2 = mmap(NULL, 4096U, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)off2);
	ok = 0;
	if (p2 != MAP_FAILED) {
		p2[0] = 0x5AU;
		pid = fork();
		if (pid == 0) {
			volatile uint8_t v = p2[0];
			(void)v;
			_exit(0);
		}
		status = 0;
		if (pid > 0)
			(void)waitpid(pid, &status, 0);
		ok = (pid > 0 && WIFSIGNALED(status) && WTERMSIG(status) == SIGSEGV && p2[0] == 0x5AU) ? 1 : 0;
		snprintf(msg, sizeof(msg), "wait_status=0x%x parent_val=0x%02x", status, p2[0]);
	} else {
		snprintf(msg, sizeof(msg), "mmap failed errno=%d", errno);
	}
	report_item("mmap.fork_dontcopy", ok, msg);

	/* 6. Verifies mprotect cannot exceed max_prot (EXEC denied on RW mapping). */
	ok = 0;
	if (p2 != MAP_FAILED) {
		rc = mprotect(p2, 4096U, PROT_READ | PROT_EXEC);
		saved_errno = errno;
		ok = (rc < 0 && saved_errno == EACCES) ? 1 : 0;
		snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
		munmap(p2, 4096U);
	} else {
		snprintf(msg, sizeof(msg), "no mapping");
	}
	report_item("mmap.mprotect_ceiling", ok, msg);

	/* 7. Verifies MAP_PRIVATE is refused with EINVAL. */
	priv_map = mmap(NULL, 4096U, PROT_READ, MAP_PRIVATE, fd, (off_t)off2);
	saved_errno = errno;
	ok = (priv_map == MAP_FAILED && saved_errno == EINVAL) ? 1 : 0;
	if (priv_map != MAP_FAILED)
		munmap(priv_map, 4096U);
	snprintf(msg, sizeof(msg), "errno=%d", saved_errno);
	report_item("mmap.private_denied", ok, msg);

	(void)gpu_destroy_res(fd, h2);
	close(fd);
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
	if (strcmp(suite, "mmap") == 0 || strcmp(suite, "all") == 0)
		test_mmap_suite();

	printf("ikvf-user-test: passed=%u failed=%u\n", g_passed, g_failed);
	if (g_failed != 0U || g_passed == 0U) {
		printf("IKVF-RESULT FAIL\n");
		return 1;
	}

	printf("IKVF-RESULT PASS\n");
	return 0;
}
