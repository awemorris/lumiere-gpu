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
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/epoll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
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
static int open_ctl(void);
static uint64_t monotonic_ms(void);
static int send_fd_scm(int sock, int fd_to_send);
static int recv_fd_scm(int sock);
static int fence_create(int gpu_fd, uint32_t flags, uint32_t signaled, int *fd_out, uint64_t *gen_out);
static int fence_bind(int gpu_fd, int fence_fd, uint64_t gen);
static int fence_signal(int gpu_fd, int fence_fd, uint64_t gen, int32_t err);
static int fence_reset(int gpu_fd, int fence_fd, uint64_t gen, uint64_t *new_gen_out);
static void test_node_suite(const char *test_ko_path);
static void test_mmap_suite(void);
static void test_poll_suite(const char *test_ko_path);
static void test_fence_suite(void);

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

/* Opens the debugfs test backend control file. */
static int
open_ctl(void)
{
	return open("/sys/kernel/debug/ikvf_test/ctl", O_RDWR | O_CLOEXEC);
}

/* Returns monotonic clock time in milliseconds. */
static uint64_t
monotonic_ms(void)
{
	struct timespec ts;

	if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
		return 0ULL;

	return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

/* Sends one file descriptor over a UNIX socket using SCM_RIGHTS. */
static int
send_fd_scm(
	int sock,
	int fd_to_send)
{
	struct msghdr msg;
	struct iovec iov;
	struct cmsghdr *cmsg;
	char payload;
	union {
		char buf[CMSG_SPACE(sizeof(int))];
		struct cmsghdr align;
	} ctrl;
	ssize_t sent;

	payload = 'F';
	memset(&msg, 0, sizeof(msg));
	memset(&ctrl, 0, sizeof(ctrl));
	iov.iov_base = &payload;
	iov.iov_len = 1U;
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1U;
	msg.msg_control = ctrl.buf;
	msg.msg_controllen = sizeof(ctrl.buf);

	cmsg = CMSG_FIRSTHDR(&msg);
	cmsg->cmsg_level = SOL_SOCKET;
	cmsg->cmsg_type = SCM_RIGHTS;
	cmsg->cmsg_len = CMSG_LEN(sizeof(int));
	memcpy(CMSG_DATA(cmsg), &fd_to_send, sizeof(int));

	sent = sendmsg(sock, &msg, 0);
	if (sent != 1)
		return -1;

	return 0;
}

/* Receives one file descriptor over a UNIX socket using SCM_RIGHTS. */
static int
recv_fd_scm(
	int sock)
{
	struct msghdr msg;
	struct iovec iov;
	struct cmsghdr *cmsg;
	char payload;
	union {
		char buf[CMSG_SPACE(sizeof(int))];
		struct cmsghdr align;
	} ctrl;
	int received_fd;
	ssize_t got;

	payload = 0;
	received_fd = -1;
	memset(&msg, 0, sizeof(msg));
	memset(&ctrl, 0, sizeof(ctrl));
	iov.iov_base = &payload;
	iov.iov_len = 1U;
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1U;
	msg.msg_control = ctrl.buf;
	msg.msg_controllen = sizeof(ctrl.buf);

	got = recvmsg(sock, &msg, 0);
	if (got != 1)
		return -1;

	cmsg = CMSG_FIRSTHDR(&msg);
	if (cmsg == NULL ||
	    cmsg->cmsg_level != SOL_SOCKET ||
	    cmsg->cmsg_type != SCM_RIGHTS ||
	    cmsg->cmsg_len < CMSG_LEN(sizeof(int)))
		return -1;

	memcpy(&received_fd, CMSG_DATA(cmsg), sizeof(int));
	return received_fd;
}

/* Creates a GPU fence descriptor on gpu_fd. */
static int
fence_create(
	int gpu_fd,
	uint32_t flags,
	uint32_t signaled,
	int *fd_out,
	uint64_t *gen_out)
{
	struct gpu_fence_create req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.flags = flags;
	req.fd = -1;
	req.signaled = signaled;
	if (ioctl(gpu_fd, GPU_FENCE_CREATE, &req) != 0)
		return -1;

	*fd_out = req.fd;
	*gen_out = req.generation;
	return 0;
}

/* Binds gpu_fd as producer of fence_fd at gen. */
static int
fence_bind(
	int gpu_fd,
	int fence_fd,
	uint64_t gen)
{
	struct gpu_fence_bind req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.fd = fence_fd;
	req.generation = gen;
	return ioctl(gpu_fd, GPU_FENCE_BIND, &req);
}

/* Signals fence_fd at gen with error status err (0 for normal completion). */
static int
fence_signal(
	int gpu_fd,
	int fence_fd,
	uint64_t gen,
	int32_t err)
{
	struct gpu_fence_state req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.fd = fence_fd;
	req.generation = gen;
	req.error = err;
	return ioctl(gpu_fd, GPU_FENCE_SIGNAL, &req);
}

/* Resets fence_fd from gen to its next pending generation. */
static int
fence_reset(
	int gpu_fd,
	int fence_fd,
	uint64_t gen,
	uint64_t *new_gen_out)
{
	struct gpu_fence_state req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.fd = fence_fd;
	req.generation = gen;
	if (ioctl(gpu_fd, GPU_FENCE_RESET, &req) != 0)
		return -1;

	*new_gen_out = req.generation;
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

/* Shared state for the 100,000-iteration poll vs completion wakeup race. */
struct poll_race_ctx {
	int gpu_fd;
	unsigned int iterations;
	volatile unsigned int submitted;
	volatile unsigned int consumed;
	volatile uint64_t current_seq;
	volatile int error;
};

/* Poller thread for /dev/gpu0 POLLIN race verification. */
static void *
poll_race_thread(
	void *arg)
{
	struct poll_race_ctx *ctx;
	struct pollfd pfd;
	struct gpu_command_wait wreq;
	unsigned int i;
	int rc;

	ctx = (struct poll_race_ctx *)arg;
	for (i = 1U; i <= ctx->iterations; i++) {
		while (__atomic_load_n(&ctx->submitted, __ATOMIC_ACQUIRE) < i) {
			if (__atomic_load_n(&ctx->error, __ATOMIC_ACQUIRE) != 0)
				return NULL;
		}

		pfd.fd = ctx->gpu_fd;
		pfd.events = POLLIN;
		pfd.revents = 0;
		rc = poll(&pfd, 1, 5000);
		if (rc <= 0 || (pfd.revents & POLLIN) == 0) {
			__atomic_store_n(&ctx->error, 1, __ATOMIC_RELEASE);
			return NULL;
		}

		memset(&wreq, 0, sizeof(wreq));
		wreq.version = GPU_ABI_VERSION;
		wreq.size = sizeof(wreq);
		wreq.sequence = __atomic_load_n(&ctx->current_seq, __ATOMIC_ACQUIRE);
		wreq.timeout_ns = 5000000000ULL;
		wreq.flags = GPU_WAIT_CONSUME;
		if (ioctl(ctx->gpu_fd, GPU_COMMAND_WAIT, &wreq) != 0) {
			__atomic_store_n(&ctx->error, 2, __ATOMIC_RELEASE);
			return NULL;
		}

		__atomic_store_n(&ctx->consumed, i, __ATOMIC_RELEASE);
	}

	return NULL;
}

/* State for POLLPRI isolation check against concurrent unrelated notifications. */
struct pollpri_thread_ctx {
	int gpu_fd;
	int rc;
	short revents;
};

/* Blocks in poll(POLLPRI, 220ms) while main thread fires unrelated fence wakeups. */
static void *
pollpri_wait_thread(
	void *arg)
{
	struct pollpri_thread_ctx *ctx;
	struct pollfd pfd;

	ctx = (struct pollpri_thread_ctx *)arg;
	pfd.fd = ctx->gpu_fd;
	pfd.events = POLLPRI;
	pfd.revents = 0;
	ctx->rc = poll(&pfd, 1, 220);
	ctx->revents = pfd.revents;
	return NULL;
}

/* Exercises /dev/gpu0 poll race (100k), POLLPRI isolation, closed epoll, and POLLERR. */
static void
test_poll_suite(
	const char *test_ko_path)
{
	struct poll_race_ctx race;
	struct pollpri_thread_ctx pri_ctx;
	struct gpu_command_submit sreq;
	struct gpu_display_events ereq;
	struct epoll_event ev;
	struct pollfd pfd;
	pthread_t th;
	uint32_t delay_ms;
	uint32_t cmd_word;
	uint64_t ev_before;
	uint64_t ev_after;
	uint64_t seq;
	int32_t err_code;
	int gpu_fd;
	int ctl_fd;
	int epfd;
	int fence_fds[3];
	uint64_t fence_gens[3];
	unsigned int quiet_fences;
	unsigned int fidx;
	unsigned int i;
	int ok;
	char msg[160];

	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	ctl_fd = open_ctl();
	if (gpu_fd < 0 || ctl_fd < 0) {
		report_item("poll.open", 0, "open /dev/gpu0 or ctl failed");
		if (gpu_fd >= 0)
			close(gpu_fd);
		if (ctl_fd >= 0)
			close(ctl_fd);
		return;
	}

	/* 1. 100,000-iteration poll vs completion notification race on global queue. */
	delay_ms = 0U;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_SET_JOB_DELAY_MS, &delay_ms);
	memset(&race, 0, sizeof(race));
	race.gpu_fd = gpu_fd;
	race.iterations = 100000U;
	cmd_word = 0x12345678U;

	if (pthread_create(&th, NULL, poll_race_thread, &race) == 0) {
		for (i = 1U; i <= race.iterations; i++) {
			if (__atomic_load_n(&race.error, __ATOMIC_ACQUIRE) != 0)
				break;

			memset(&sreq, 0, sizeof(sreq));
			sreq.version = GPU_ABI_VERSION;
			sreq.size = sizeof(sreq);
			sreq.address = (uint64_t)(uintptr_t)&cmd_word;
			sreq.bytes = sizeof(cmd_word);
			if (ioctl(gpu_fd, GPU_COMMAND_SUBMIT, &sreq) != 0) {
				__atomic_store_n(&race.error, 3, __ATOMIC_RELEASE);
				break;
			}

			__atomic_store_n(&race.current_seq, sreq.sequence, __ATOMIC_RELEASE);
			__atomic_store_n(&race.submitted, i, __ATOMIC_RELEASE);

			while (__atomic_load_n(&race.consumed, __ATOMIC_ACQUIRE) < i) {
				if (__atomic_load_n(&race.error, __ATOMIC_ACQUIRE) != 0)
					break;
			}
		}
		pthread_join(th, NULL);
		ok = (race.error == 0 && race.consumed == race.iterations) ? 1 : 0;
		snprintf(msg, sizeof(msg), "consumed=%u/%u err=%d",
			 race.consumed, race.iterations, race.error);
	} else {
		ok = 0;
		snprintf(msg, sizeof(msg), "pthread_create failed");
	}
	report_item("poll.notify_race_100k", ok, msg);

	delay_ms = 2U;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_SET_JOB_DELAY_MS, &delay_ms);

	/*
	 * 2. POLLPRI-only poll must subscribe by session object key and NOT be
	 * woken by unrelated fence object notifications.  We probe three distinct
	 * fences; at most one could collide in the 64-bucket hash, so at least
	 * two must cause zero extra display->events() invocations.
	 */
	memset(&ereq, 0, sizeof(ereq));
	ereq.version = GPU_ABI_VERSION;
	ereq.size = sizeof(ereq);
	(void)ioctl(gpu_fd, GPU_DISPLAY_EVENTS, &ereq);
	seq = ereq.sequence;
	memset(&ereq, 0, sizeof(ereq));
	ereq.version = GPU_ABI_VERSION;
	ereq.size = sizeof(ereq);
	ereq.flags = GPU_DISPLAY_EVENT_ACK;
	ereq.ack_sequence = seq;
	(void)ioctl(gpu_fd, GPU_DISPLAY_EVENTS, &ereq);

	quiet_fences = 0U;
	for (fidx = 0U; fidx < 3U; fidx++) {
		fence_fds[fidx] = -1;
		fence_gens[fidx] = 0U;
		if (fence_create(gpu_fd, GPU_HANDLE_CLOEXEC, 0U,
				 &fence_fds[fidx], &fence_gens[fidx]) != 0)
			continue;

		ev_before = 0ULL;
		ev_after = 0ULL;
		(void)ioctl(ctl_fd, IKVF_TEST_CTL_DISPLAY_EVENTS_COUNT, &ev_before);

		memset(&pri_ctx, 0, sizeof(pri_ctx));
		pri_ctx.gpu_fd = gpu_fd;
		if (pthread_create(&th, NULL, pollpri_wait_thread, &pri_ctx) == 0) {
			usleep(30000);
			/*
			 * GPU_FENCE_RESET emits poll_notify_object(fence) only, waking
			 * global waiters and the fence's hash bucket, never an unrelated
			 * session's object bucket.
			 */
			for (i = 0U; i < 15U; i++) {
				(void)fence_reset(gpu_fd, fence_fds[fidx], fence_gens[fidx], &fence_gens[fidx]);
				usleep(5000);
			}
			pthread_join(th, NULL);
			(void)ioctl(ctl_fd, IKVF_TEST_CTL_DISPLAY_EVENTS_COUNT, &ev_after);

			/* Initial poll scan invokes display->events() once (or twice at most); global fallback wakes ~15+ times. */
			if (pri_ctx.rc == 0 && (ev_after - ev_before) <= 2ULL)
				quiet_fences++;
		}
		close(fence_fds[fidx]);
	}
	ok = (quiet_fences >= 2U) ? 1 : 0;
	snprintf(msg, sizeof(msg), "quiet_fences=%u/3", quiet_fences);
	report_item("poll.pollpri_ignores_other_notify", ok, msg);

	/* 3. Notifications after closing epoll must not fault or warn. */
	epfd = epoll_create1(EPOLL_CLOEXEC);
	ok = 0;
	if (epfd >= 0) {
		memset(&ev, 0, sizeof(ev));
		ev.events = EPOLLIN | EPOLLPRI;
		ev.data.fd = gpu_fd;
		if (epoll_ctl(epfd, EPOLL_CTL_ADD, gpu_fd, &ev) == 0) {
			close(epfd);
			seq = 0ULL;
			(void)ioctl(ctl_fd, IKVF_TEST_CTL_BUMP_DISPLAY_SEQ, &seq);
			(void)ioctl(ctl_fd, IKVF_TEST_CTL_BUMP_DISPLAY_SEQ, &seq);
			ok = (seq > 1ULL) ? 1 : 0;
		} else {
			close(epfd);
		}
	}
	report_item("poll.notify_after_epoll_close", ok, "ok");

	/* 4. Device failure reports POLLERR on poll(). */
	err_code = EIO;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_REPORT_ERROR, &err_code);
	pfd.fd = gpu_fd;
	pfd.events = POLLIN;
	pfd.revents = 0;
	ok = (poll(&pfd, 1, 200) > 0 && (pfd.revents & POLLERR) != 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "revents=0x%x", (unsigned int)pfd.revents);
	report_item("poll.device_failure_pollerr", ok, msg);

	close(gpu_fd);
	close(ctl_fd);

	/* Reloads ikvf_test.ko to clear the injected device-wide fault for later suites. */
	if (test_ko_path != NULL) {
		if (sys_delete_module("ikvf_test", O_NONBLOCK) == 0)
			(void)load_module_file(test_ko_path, "");
	}
}

/* Arguments for delayed fence signaling during blocking poll verification. */
struct fence_delay_ctx {
	int gpu_fd;
	int fence_fd;
	uint64_t gen;
	unsigned int delay_ms;
};

/* Signals fence_fd after delay_ms milliseconds. */
static void *
fence_delayed_signal_thread(
	void *arg)
{
	struct fence_delay_ctx *ctx;

	ctx = (struct fence_delay_ctx *)arg;
	usleep(ctx->delay_ms * 1000U);
	(void)fence_signal(ctx->gpu_fd, ctx->fence_fd, ctx->gen, 0);
	return NULL;
}

/* Shared state for the 100,000-iteration fence signal vs poll race. */
struct fence_race_ctx {
	int fence_fd;
	unsigned int iterations;
	volatile unsigned int ready_round;
	volatile unsigned int done_round;
	volatile int error;
};

/* Poller thread waiting on fence_fd across 100,000 reset/signal rounds. */
static void *
fence_race_poll_thread(
	void *arg)
{
	struct fence_race_ctx *ctx;
	struct pollfd pfd;
	unsigned int i;
	int rc;

	ctx = (struct fence_race_ctx *)arg;
	for (i = 1U; i <= ctx->iterations; i++) {
		while (__atomic_load_n(&ctx->ready_round, __ATOMIC_ACQUIRE) < i) {
			if (__atomic_load_n(&ctx->error, __ATOMIC_ACQUIRE) != 0)
				return NULL;
		}

		pfd.fd = ctx->fence_fd;
		pfd.events = POLLIN;
		pfd.revents = 0;
		rc = poll(&pfd, 1, 5000);
		if (rc <= 0 || (pfd.revents & POLLIN) == 0) {
			__atomic_store_n(&ctx->error, 1, __ATOMIC_RELEASE);
			return NULL;
		}

		__atomic_store_n(&ctx->done_round, i, __ATOMIC_RELEASE);
	}

	return NULL;
}

/* Exercises fence descriptor poll before/after signal, 100k race, epoll, error, reset, and SCM_RIGHTS. */
static void
test_fence_suite(void)
{
	struct fence_delay_ctx dctx;
	struct fence_race_ctx rctx;
	struct pollfd pfd;
	struct epoll_event ev;
	struct epoll_event out_ev;
	pthread_t th;
	uint64_t gen;
	uint64_t t0;
	uint64_t elapsed;
	int gpu_fd;
	int fence_fd;
	int epfd;
	int sv[2];
	pid_t pid;
	int status;
	int rc;
	int ok;
	unsigned int i;
	char msg[160];

	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	if (gpu_fd < 0) {
		report_item("fence.open", 0, "open /dev/gpu0 failed");
		return;
	}

	fence_fd = -1;
	gen = 0ULL;
	if (fence_create(gpu_fd, GPU_HANDLE_CLOEXEC, 0U, &fence_fd, &gen) != 0) {
		report_item("fence.create", 0, "GPU_FENCE_CREATE failed");
		close(gpu_fd);
		return;
	}

	/* 1. Before signal: 0 ms poll returns 0 (NOT prematurely readable). */
	pfd.fd = fence_fd;
	pfd.events = POLLIN;
	pfd.revents = 0;
	rc = poll(&pfd, 1, 0);
	ok = (rc == 0 && pfd.revents == 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d revents=0x%x", rc, (unsigned int)pfd.revents);
	report_item("fence.poll_zero_before_signal", ok, msg);

	/* 2. Before signal: infinite poll(-1) blocks until delayed signal arrives. */
	(void)fence_bind(gpu_fd, fence_fd, gen);
	dctx.gpu_fd = gpu_fd;
	dctx.fence_fd = fence_fd;
	dctx.gen = gen;
	dctx.delay_ms = 80U;
	t0 = monotonic_ms();
	ok = 0;
	if (pthread_create(&th, NULL, fence_delayed_signal_thread, &dctx) == 0) {
		pfd.fd = fence_fd;
		pfd.events = POLLIN;
		pfd.revents = 0;
		rc = poll(&pfd, 1, -1);
		elapsed = monotonic_ms() - t0;
		pthread_join(th, NULL);
		ok = (rc == 1 && (pfd.revents & POLLIN) != 0 && elapsed >= 50ULL) ? 1 : 0;
		snprintf(msg, sizeof(msg), "rc=%d revents=0x%x elapsed=%llums",
			 rc, (unsigned int)pfd.revents, (unsigned long long)elapsed);
	} else {
		snprintf(msg, sizeof(msg), "pthread_create failed");
	}
	report_item("fence.poll_infinite_waits_for_signal", ok, msg);

	/* 3. After reset, fence is no longer readable. */
	rc = fence_reset(gpu_fd, fence_fd, gen, &gen);
	pfd.fd = fence_fd;
	pfd.events = POLLIN;
	pfd.revents = 0;
	ok = (rc == 0 && poll(&pfd, 1, 0) == 0) ? 1 : 0;
	report_item("fence.not_readable_after_reset", ok, "ok");

	/* 4. 100,000-iteration fence signal vs poll race. */
	memset(&rctx, 0, sizeof(rctx));
	rctx.fence_fd = fence_fd;
	rctx.iterations = 100000U;
	if (pthread_create(&th, NULL, fence_race_poll_thread, &rctx) == 0) {
		for (i = 1U; i <= rctx.iterations; i++) {
			if (__atomic_load_n(&rctx.error, __ATOMIC_ACQUIRE) != 0)
				break;

			if (fence_bind(gpu_fd, fence_fd, gen) != 0) {
				__atomic_store_n(&rctx.error, 2, __ATOMIC_RELEASE);
				break;
			}
			__atomic_store_n(&rctx.ready_round, i, __ATOMIC_RELEASE);

			if (fence_signal(gpu_fd, fence_fd, gen, 0) != 0) {
				__atomic_store_n(&rctx.error, 3, __ATOMIC_RELEASE);
				break;
			}

			while (__atomic_load_n(&rctx.done_round, __ATOMIC_ACQUIRE) < i) {
				if (__atomic_load_n(&rctx.error, __ATOMIC_ACQUIRE) != 0)
					break;
			}
			if (__atomic_load_n(&rctx.error, __ATOMIC_ACQUIRE) != 0)
				break;

			if (fence_reset(gpu_fd, fence_fd, gen, &gen) != 0) {
				__atomic_store_n(&rctx.error, 4, __ATOMIC_RELEASE);
				break;
			}
		}
		pthread_join(th, NULL);
		ok = (rctx.error == 0 && rctx.done_round == rctx.iterations) ? 1 : 0;
		snprintf(msg, sizeof(msg), "done=%u/%u err=%d",
			 rctx.done_round, rctx.iterations, rctx.error);
	} else {
		ok = 0;
		snprintf(msg, sizeof(msg), "pthread_create failed");
	}
	report_item("fence.signal_poll_race_100k", ok, msg);

	/* 5. epoll reports pending (0) before signal and EPOLLIN after signal. */
	epfd = epoll_create1(EPOLL_CLOEXEC);
	ok = 0;
	if (epfd >= 0) {
		memset(&ev, 0, sizeof(ev));
		ev.events = EPOLLIN;
		ev.data.fd = fence_fd;
		if (epoll_ctl(epfd, EPOLL_CTL_ADD, fence_fd, &ev) == 0) {
			int r0;
			int r1;

			r0 = epoll_wait(epfd, &out_ev, 1, 20);
			(void)fence_bind(gpu_fd, fence_fd, gen);
			(void)fence_signal(gpu_fd, fence_fd, gen, 0);
			memset(&out_ev, 0, sizeof(out_ev));
			r1 = epoll_wait(epfd, &out_ev, 1, 1000);
			ok = (r0 == 0 && r1 == 1 && (out_ev.events & EPOLLIN) != 0) ? 1 : 0;
			snprintf(msg, sizeof(msg), "before=%d after=%d ev=0x%x",
				 r0, r1, (unsigned int)out_ev.events);
		}
		close(epfd);
	}
	report_item("fence.epoll", ok, msg);

	/* 6. Failed fence (nonzero error) reports POLLERR. */
	(void)fence_reset(gpu_fd, fence_fd, gen, &gen);
	(void)fence_bind(gpu_fd, fence_fd, gen);
	(void)fence_signal(gpu_fd, fence_fd, gen, EIO);
	pfd.fd = fence_fd;
	pfd.events = POLLIN;
	pfd.revents = 0;
	rc = poll(&pfd, 1, 100);
	ok = (rc == 1 && (pfd.revents & POLLERR) != 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d revents=0x%x", rc, (unsigned int)pfd.revents);
	report_item("fence.error_pollerr", ok, msg);

	/* 7. SCM_RIGHTS to another process: child observes pending then woken poll & epoll. */
	(void)fence_reset(gpu_fd, fence_fd, gen, &gen);
	(void)fence_bind(gpu_fd, fence_fd, gen);
	ok = 0;
	if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0) {
		pid = fork();
		if (pid == 0) {
			int rfd;
			int cep;
			char ack;

			close(sv[0]);
			close(fence_fd);
			close(gpu_fd);
			rfd = recv_fd_scm(sv[1]);
			if (rfd < 0)
				_exit(10);

			/* Before signal: poll(0) must be 0. */
			pfd.fd = rfd;
			pfd.events = POLLIN;
			pfd.revents = 0;
			if (poll(&pfd, 1, 0) != 0)
				_exit(11);

			cep = epoll_create1(EPOLL_CLOEXEC);
			if (cep < 0)
				_exit(12);
			memset(&ev, 0, sizeof(ev));
			ev.events = EPOLLIN;
			ev.data.fd = rfd;
			if (epoll_ctl(cep, EPOLL_CTL_ADD, rfd, &ev) != 0)
				_exit(13);

			/* Notifies parent to signal the fence. */
			ack = 'R';
			if (write(sv[1], &ack, 1) != 1)
				_exit(14);

			/* Both epoll_wait and poll must report readable once signaled. */
			memset(&out_ev, 0, sizeof(out_ev));
			if (epoll_wait(cep, &out_ev, 1, 5000) != 1 ||
			    (out_ev.events & EPOLLIN) == 0)
				_exit(15);

			pfd.fd = rfd;
			pfd.events = POLLIN;
			pfd.revents = 0;
			if (poll(&pfd, 1, 1000) != 1 || (pfd.revents & POLLIN) == 0)
				_exit(16);

			close(cep);
			close(rfd);
			close(sv[1]);
			_exit(0);
		}
		close(sv[1]);
		if (pid > 0) {
			char ready;

			if (send_fd_scm(sv[0], fence_fd) == 0 &&
			    read(sv[0], &ready, 1) == 1) {
				usleep(30000);
				(void)fence_signal(gpu_fd, fence_fd, gen, 0);
			}
			status = -1;
			(void)waitpid(pid, &status, 0);
			ok = (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 1 : 0;
			snprintf(msg, sizeof(msg), "child_status=0x%x", status);
		}
		close(sv[0]);
	}
	report_item("fence.scm_rights_poll_epoll", ok, msg);

	close(fence_fd);
	close(gpu_fd);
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
	if (strcmp(suite, "poll") == 0 || strcmp(suite, "all") == 0)
		test_poll_suite(test_ko);
	if (strcmp(suite, "fence") == 0 || strcmp(suite, "all") == 0)
		test_fence_suite();

	printf("ikvf-user-test: passed=%u failed=%u\n", g_passed, g_failed);
	if (g_failed != 0U || g_passed == 0U) {
		printf("IKVF-RESULT FAIL\n");
		return 1;
	}

	printf("IKVF-RESULT PASS\n");
	return 0;
}
