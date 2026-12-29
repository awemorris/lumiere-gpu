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

#include <dirent.h>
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
#include <sys/resource.h>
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
static int gpu_create_blob(int fd, uint64_t bytes, uint32_t flags, uint64_t *handle_out);
static int gpu_export_image(int fd, uint64_t handle, uint64_t bytes, uint32_t flags, int *fd_out);
static int gpu_export_alloc(int fd, uint64_t handle, uint64_t bytes, uint32_t flags, int *fd_out);
static int gpu_import_image(int fd, int export_fd, uint64_t *handle_out);
static int count_open_fds(void);
static int read_module_refcnt(const char *modname);
static long long read_meminfo_kb(const char *key);
static void test_node_suite(const char *test_ko_path);
static void test_mmap_suite(void);
static void test_race_suite(void);
static void test_poll_suite(const char *test_ko_path);
static void test_fence_suite(void);
static void test_handle_suite(const char *test_ko_path);
static void test_stress_suite(void);
static void test_remove_suite(void);
static void test_iommu_suite(void);

/* Prints one standardized result line and updates suite counters. */
static void
report_item(
	const char *name,
	int ok,
	const char *detail)
{
	if (ok != 0) {
		g_passed++;
		if (detail != NULL && detail[0] != '\0' && strcmp(detail, "ok") != 0)
			printf("IKVF-TEST PASS %s (%s)\n", name, detail);
		else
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

/* Creates a shareable/mappable blob resource on fd. */
static int
gpu_create_blob(
	int fd,
	uint64_t bytes,
	uint32_t flags,
	uint64_t *handle_out)
{
	struct gpu_blob_create req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.bytes = bytes;
	req.flags = flags;
	if (ioctl(fd, GPU_BLOB_CREATE, &req) != 0)
		return -1;

	*handle_out = req.handle;
	return 0;
}

/* Exports a blob resource as a linear BGRA8888 image dma-buf fd. */
static int
gpu_export_image(
	int fd,
	uint64_t handle,
	uint64_t bytes,
	uint32_t flags,
	int *fd_out)
{
	struct gpu_resource_export req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.handle = handle;
	req.flags = flags;
	req.fd = -1;
	req.image.version = GPU_ABI_VERSION;
	req.image.size = sizeof(req.image);
	req.image.width = 64U;
	req.image.height = (uint32_t)(bytes / 256U);
	req.image.format = GPU_PIXEL_BGRA8888;
	req.image.stride = 256U;
	req.image.offset = 0ULL;
	req.image.allocation_bytes = bytes;
	req.image.usage = 1U;
	req.image.tiling = GPU_IMAGE_LINEAR;
	if (ioctl(fd, GPU_RESOURCE_EXPORT, &req) != 0)
		return -1;

	*fd_out = req.fd;
	return 0;
}

/* Exports a blob resource as an allocation capability dma-buf fd. */
static int
gpu_export_alloc(
	int fd,
	uint64_t handle,
	uint64_t bytes,
	uint32_t flags,
	int *fd_out)
{
	struct gpu_allocation_export req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.handle = handle;
	req.flags = flags;
	req.fd = -1;
	req.allocation.version = GPU_ABI_VERSION;
	req.allocation.size = sizeof(req.allocation);
	req.allocation.allocation_bytes = bytes;
	req.allocation.schema = 1U;
	req.allocation.metadata_bytes = 4U;
	req.allocation.metadata[0] = 0x11U;
	req.allocation.metadata[1] = 0x22U;
	req.allocation.metadata[2] = 0x33U;
	req.allocation.metadata[3] = 0x44U;
	if (ioctl(fd, GPU_ALLOCATION_EXPORT, &req) != 0)
		return -1;

	*fd_out = req.fd;
	return 0;
}

/* Imports an exported image dma-buf fd into fd and returns the resource handle. */
static int
gpu_import_image(
	int fd,
	int export_fd,
	uint64_t *handle_out)
{
	struct gpu_resource_import req;

	memset(&req, 0, sizeof(req));
	req.version = GPU_ABI_VERSION;
	req.size = sizeof(req);
	req.fd = export_fd;
	if (ioctl(fd, GPU_RESOURCE_IMPORT, &req) != 0)
		return -1;

	*handle_out = req.handle;
	return 0;
}

/* Counts currently open file descriptors in /proc/self/fd. */
static int
count_open_fds(void)
{
	DIR *dir;
	struct dirent *ent;
	int count;

	dir = opendir("/proc/self/fd");
	if (dir == NULL)
		return -1;

	count = 0;
	while ((ent = readdir(dir)) != NULL) {
		if (ent->d_name[0] == '.')
			continue;
		count++;
	}
	closedir(dir);
	return count;
}

/* Reads the live reference count of modname from /proc/modules, or -1 if absent. */
static int
read_module_refcnt(
	const char *modname)
{
	FILE *fp;
	char line[256];
	char name[64];
	unsigned long size;
	int refcnt;

	fp = fopen("/proc/modules", "r");
	if (fp == NULL)
		return -1;

	refcnt = -1;
	while (fgets(line, sizeof(line), fp) != NULL) {
		if (sscanf(line, "%63s %lu %d", name, &size, &refcnt) == 3) {
			if (strcmp(name, modname) == 0)
				break;
		}
		refcnt = -1;
	}
	fclose(fp);
	return refcnt;
}

/* Reads a kilobyte counter from /proc/meminfo, or returns -1 if absent. */
static long long
read_meminfo_kb(
	const char *key)
{
	FILE *fp;
	char line[256];
	size_t klen;
	long long val;

	fp = fopen("/proc/meminfo", "r");
	if (fp == NULL)
		return -1LL;

	klen = strlen(key);
	val = -1LL;
	while (fgets(line, sizeof(line), fp) != NULL) {
		if (strncmp(line, key, klen) == 0) {
			if (sscanf(line + klen, "%lld", &val) == 1)
				break;
		}
	}
	fclose(fp);
	return val;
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

/* Shared state for the 100,000-iteration poll vs notification wakeup race. */
struct poll_race_ctx {
	int gpu_fd;
	unsigned int iterations;
	volatile unsigned int poller_ready;
	volatile unsigned int acked;
	volatile unsigned int slow_wakeups;
	volatile int error;
};

/* Poller thread using POLLIN|POLLPRI (wildcard global queue) across 100k notifications. */
static void *
poll_race_thread(
	void *arg)
{
	struct poll_race_ctx *ctx;
	struct pollfd pfd;
	struct gpu_display_events ereq;
	unsigned int i;
	uint64_t t0;
	uint64_t elapsed;
	uint64_t target;
	int rc;

	ctx = (struct poll_race_ctx *)arg;
	for (i = 1U; i <= ctx->iterations; i++) {
		/* Signals readiness immediately before entering poll() so notify races poll_wait(). */
		__atomic_store_n(&ctx->poller_ready, i, __ATOMIC_RELEASE);

		pfd.fd = ctx->gpu_fd;
		pfd.events = POLLIN | POLLPRI;
		pfd.revents = 0;
		t0 = monotonic_ms();
		rc = poll(&pfd, 1, 1000);
		elapsed = monotonic_ms() - t0;
		if (rc <= 0 || (pfd.revents & POLLPRI) == 0) {
			__atomic_store_n(&ctx->error, 1, __ATOMIC_RELEASE);
			return NULL;
		}

		/*
		 * Linux do_sys_poll() performs a final f_op->poll() scan on timeout,
		 * so a lost wakeup still returns POLLPRI after sleeping the full 1000ms.
		 * Three or more timeout-length sleeps prove missed notifications.
		 */
		if (elapsed >= 900ULL) {
			unsigned int slow;

			slow = __atomic_add_fetch(&ctx->slow_wakeups, 1U, __ATOMIC_RELEASE);
			if (slow >= 3U) {
				__atomic_store_n(&ctx->error, 5, __ATOMIC_RELEASE);
				return NULL;
			}
		}

		/* Queries the updated display sequence so ACK is authorized, then ACKs it. */
		memset(&ereq, 0, sizeof(ereq));
		ereq.version = GPU_ABI_VERSION;
		ereq.size = sizeof(ereq);
		if (ioctl(ctx->gpu_fd, GPU_DISPLAY_EVENTS, &ereq) != 0) {
			__atomic_store_n(&ctx->error, 2, __ATOMIC_RELEASE);
			return NULL;
		}

		target = ereq.sequence;
		memset(&ereq, 0, sizeof(ereq));
		ereq.version = GPU_ABI_VERSION;
		ereq.size = sizeof(ereq);
		ereq.flags = GPU_DISPLAY_EVENT_ACK;
		ereq.ack_sequence = target;
		if (ioctl(ctx->gpu_fd, GPU_DISPLAY_EVENTS, &ereq) != 0) {
			__atomic_store_n(&ctx->error, 4, __ATOMIC_RELEASE);
			return NULL;
		}

		__atomic_store_n(&ctx->acked, i, __ATOMIC_RELEASE);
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
	struct gpu_display_events ereq;
	struct epoll_event ev;
	struct pollfd pfd;
	pthread_t th;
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

	/*
	 * 1. 100,000-iteration wildcard (global queue) poll vs notification race.
	 * Uses POLLIN|POLLPRI so gpu_poll() does not register an object key and
	 * relies on poll.c's global-queue poll_wait() + re-read pass while the
	 * second hart fires drv_gpu_display_changed() -> poll_notify() directly.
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

	memset(&race, 0, sizeof(race));
	race.gpu_fd = gpu_fd;
	race.iterations = 100000U;

	if (pthread_create(&th, NULL, poll_race_thread, &race) == 0) {
		for (i = 1U; i <= race.iterations; i++) {
			volatile unsigned int spin;
			unsigned int jitter;
			uint64_t new_seq;

			while (__atomic_load_n(&race.poller_ready, __ATOMIC_ACQUIRE) < i) {
				if (__atomic_load_n(&race.error, __ATOMIC_ACQUIRE) != 0)
					break;
			}
			if (__atomic_load_n(&race.error, __ATOMIC_ACQUIRE) != 0)
				break;

			/* Sweeps notifier timing across the first poll scan and poll_wait() window. */
			jitter = (i & 127U) * 8U;
			for (spin = 0U; spin < jitter; spin++)
				;

			new_seq = 0ULL;
			if (ioctl(ctl_fd, IKVF_TEST_CTL_BUMP_DISPLAY_SEQ, &new_seq) != 0) {
				__atomic_store_n(&race.error, 3, __ATOMIC_RELEASE);
				break;
			}

			while (__atomic_load_n(&race.acked, __ATOMIC_ACQUIRE) < i) {
				if (__atomic_load_n(&race.error, __ATOMIC_ACQUIRE) != 0)
					break;
			}
		}
		pthread_join(th, NULL);
		ok = (race.error == 0 && race.acked == race.iterations) ? 1 : 0;
		snprintf(msg, sizeof(msg), "acked=%u/%u err=%d slow=%u",
			 race.acked, race.iterations, race.error, race.slow_wakeups);
	} else {
		ok = 0;
		snprintf(msg, sizeof(msg), "pthread_create failed");
	}
	report_item("poll.notify_race_100k", ok, msg);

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

/* Helper running one SCM_RIGHTS lifetime pattern and verifying rmmod locking. */
static int
run_scm_rights_pattern(
	int mode,
	const char *test_ko_path,
	char *msg,
	size_t msg_len)
{
	int sv[2];
	int sync_pipe[2];
	pid_t pid;
	int status;
	int recv_fd;
	int gpu_fd;
	uint64_t imp_h;
	uint8_t verify[4096];
	int busy_rc;
	int busy_err;
	int rm_rc;
	int reload_rc;
	size_t i;

	if (socketpair(AF_UNIX, SOCK_STREAM, 0, sv) != 0)
		return 0;
	if (pipe(sync_pipe) != 0) {
		close(sv[0]);
		close(sv[1]);
		return 0;
	}

	pid = fork();
	if (pid == 0) {
		int cgpu;
		int cfd;
		uint64_t ch;
		uint8_t pat[16384];
		char ch_ack;

		close(sv[0]);
		close(sync_pipe[1]);
		cgpu = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
		if (cgpu < 0)
			_exit(10);
		if (gpu_create_blob(cgpu, 16384U, GPU_BLOB_MAPPABLE | GPU_BLOB_SHAREABLE, &ch) != 0)
			_exit(11);
		memset(pat, (int)(0x60 + mode), sizeof(pat));
		if (gpu_write_res(cgpu, ch, 0U, pat, 16384U) != 0)
			_exit(12);
		cfd = -1;
		if (gpu_export_image(cgpu, ch, 16384U, GPU_HANDLE_CLOEXEC, &cfd) != 0)
			_exit(13);
		if (send_fd_scm(sv[1], cfd) != 0)
			_exit(14);

		if (mode == 0) {
			/* Mode 0: close original export fd and /dev/gpu0 immediately, stay alive until signaled. */
			close(cfd);
			close(cgpu);
			(void)read(sync_pipe[0], &ch_ack, 1);
			_exit(0);
		} else if (mode == 1) {
			/* Mode 1: sender dies BEFORE receiver calls recvmsg. */
			_exit(0);
		} else {
			/* Mode 2: wait for receiver to recvmsg, then sender dies. */
			(void)read(sync_pipe[0], &ch_ack, 1);
			_exit(0);
		}
	}

	close(sv[1]);
	close(sync_pipe[0]);
	if (pid < 0) {
		close(sv[0]);
		close(sync_pipe[1]);
		return 0;
	}

	if (mode == 1) {
		/* Waits until sender has completely exited while fd sits in socket queue. */
		status = 0;
		(void)waitpid(pid, &status, 0);
		busy_rc = sys_delete_module("ikvf_test", O_NONBLOCK);
		busy_err = errno;
		if (busy_rc == 0) {
			snprintf(msg, msg_len, "rmmod succeeded while fd queued in socket");
			close(sv[0]);
			close(sync_pipe[1]);
			return 0;
		}
		recv_fd = recv_fd_scm(sv[0]);
	} else if (mode == 0) {
		recv_fd = recv_fd_scm(sv[0]);
		usleep(40000);
	} else {
		recv_fd = recv_fd_scm(sv[0]);
		(void)write(sync_pipe[1], "G", 1);
		status = 0;
		(void)waitpid(pid, &status, 0);
	}

	close(sv[0]);
	if (recv_fd < 0) {
		if (mode == 0) {
			(void)write(sync_pipe[1], "G", 1);
			(void)waitpid(pid, &status, 0);
		}
		close(sync_pipe[1]);
		snprintf(msg, msg_len, "recv_fd_scm failed");
		return 0;
	}

	/* Imports received fd into a fresh /dev/gpu0 open and verifies content. */
	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	if (gpu_fd < 0) {
		close(recv_fd);
		close(sync_pipe[1]);
		snprintf(msg, msg_len, "open /dev/gpu0 failed");
		return 0;
	}

	imp_h = 0ULL;
	if (gpu_import_image(gpu_fd, recv_fd, &imp_h) != 0) {
		snprintf(msg, msg_len, "import failed errno=%d", errno);
		close(gpu_fd);
		close(recv_fd);
		if (mode == 0) {
			(void)write(sync_pipe[1], "G", 1);
			(void)waitpid(pid, &status, 0);
		}
		close(sync_pipe[1]);
		return 0;
	}

	memset(verify, 0, sizeof(verify));
	if (gpu_read_res(gpu_fd, imp_h, 0U, verify, sizeof(verify)) != 0) {
		snprintf(msg, msg_len, "read imported resource failed");
		close(gpu_fd);
		close(recv_fd);
		close(sync_pipe[1]);
		return 0;
	}
	for (i = 0U; i < sizeof(verify); i++) {
		if (verify[i] != (uint8_t)(0x60 + mode)) {
			snprintf(msg, msg_len, "data mismatch at %zu", i);
			close(gpu_fd);
			close(recv_fd);
			close(sync_pipe[1]);
			return 0;
		}
	}

	/* Closes /dev/gpu0 while keeping only recv_fd; rmmod must still be refused. */
	close(gpu_fd);
	busy_rc = sys_delete_module("ikvf_test", O_NONBLOCK);
	busy_err = errno;
	if (busy_rc == 0) {
		snprintf(msg, msg_len, "rmmod succeeded while recv_fd still open");
		close(recv_fd);
		close(sync_pipe[1]);
		return 0;
	}

	/* Closes final handle fd; rmmod must now succeed. */
	close(recv_fd);
	if (mode == 0) {
		(void)write(sync_pipe[1], "G", 1);
		(void)waitpid(pid, &status, 0);
	}
	close(sync_pipe[1]);

	rm_rc = sys_delete_module("ikvf_test", O_NONBLOCK);
	if (rm_rc != 0) {
		snprintf(msg, msg_len, "rmmod after final close failed errno=%d", errno);
		return 0;
	}

	reload_rc = load_module_file(test_ko_path, "");
	if (reload_rc != 0) {
		snprintf(msg, msg_len, "reload after rmmod failed errno=%d", errno);
		return 0;
	}

	snprintf(msg, msg_len, "busy_errno=%d rm_rc=0 reload=0", busy_err);
	return 1;
}

/* Exercises dma-buf exports, SCM_RIGHTS lifetimes, foreign fd refusal, attach, CLOFORK, RLIMIT_NOFILE, and leak safety. */
static void
test_handle_suite(
	const char *test_ko_path)
{
	struct ikvf_test_attach_req att;
	struct gpu_resource_import imp_img;
	struct gpu_allocation_import imp_alloc;
	struct gpu_fence_state fstate;
	struct gpu_resource_export *ro_img;
	struct gpu_fence_create *ro_fence;
	void *ro_page;
	void *mptr;
	off_t end_off;
	uint64_t blob_h;
	uint64_t live_before;
	uint64_t live_after;
	uint64_t fgen;
	int gpu_fd;
	int ctl_fd;
	int img_fd;
	int buf_fd;
	int foreign_fd;
	int null_fd;
	int pfd[2];
	int fence_fd;
	int fds_before;
	int fds_after;
	int ref_before;
	int ref_after;
	int dummy_fd;
	int rc;
	int ok;
	pid_t pid;
	int status;
	char msg[160];

	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	ctl_fd = open_ctl();
	if (gpu_fd < 0 || ctl_fd < 0) {
		report_item("handle.open", 0, "open /dev/gpu0 or ctl failed");
		if (gpu_fd >= 0)
			close(gpu_fd);
		if (ctl_fd >= 0)
			close(ctl_fd);
		return;
	}

	blob_h = 0ULL;
	if (gpu_create_blob(gpu_fd, 16384U, GPU_BLOB_MAPPABLE | GPU_BLOB_SHAREABLE, &blob_h) != 0) {
		report_item("handle.create_blob", 0, "GPU_BLOB_CREATE failed");
		close(gpu_fd);
		close(ctl_fd);
		return;
	}

	/* 1. Image export dma-buf: lseek(SEEK_END) == allocation_bytes, mmap refused. */
	img_fd = -1;
	ok = 0;
	if (gpu_export_image(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOEXEC, &img_fd) == 0 && img_fd >= 0) {
		end_off = lseek(img_fd, 0, SEEK_END);
		mptr = mmap(NULL, 4096U, PROT_READ, MAP_SHARED, img_fd, 0);
		if (end_off == 16384 && mptr == MAP_FAILED)
			ok = 1;
		if (mptr != MAP_FAILED)
			munmap(mptr, 4096U);
		snprintf(msg, sizeof(msg), "fd=%d size=%lld mmap_errno=%d",
			 img_fd, (long long)end_off, errno);
	} else {
		snprintf(msg, sizeof(msg), "export failed errno=%d", errno);
	}
	report_item("handle.image_lseek_and_no_mmap", ok, msg);

	/* 2. Buffer allocation export dma-buf: lseek(SEEK_END) == allocation_bytes, mmap refused. */
	buf_fd = -1;
	ok = 0;
	if (gpu_export_alloc(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOEXEC, &buf_fd) == 0 && buf_fd >= 0) {
		end_off = lseek(buf_fd, 0, SEEK_END);
		mptr = mmap(NULL, 4096U, PROT_READ, MAP_SHARED, buf_fd, 0);
		if (end_off == 16384 && mptr == MAP_FAILED)
			ok = 1;
		if (mptr != MAP_FAILED)
			munmap(mptr, 4096U);
		snprintf(msg, sizeof(msg), "fd=%d size=%lld mmap_errno=%d",
			 buf_fd, (long long)end_off, errno);
	} else {
		snprintf(msg, sizeof(msg), "alloc export failed errno=%d", errno);
	}
	report_item("handle.alloc_lseek_and_no_mmap", ok, msg);

	/* 3. In-kernel dma_buf_attach() on both image and buffer fds returns -EOPNOTSUPP. */
	ok = 0;
	if (img_fd >= 0 && buf_fd >= 0) {
		int r_img;
		int r_buf;

		memset(&att, 0, sizeof(att));
		att.fd = img_fd;
		r_img = (ioctl(ctl_fd, IKVF_TEST_CTL_ATTACH_DMABUF, &att) == 0) ? att.result : 0;

		memset(&att, 0, sizeof(att));
		att.fd = buf_fd;
		r_buf = (ioctl(ctl_fd, IKVF_TEST_CTL_ATTACH_DMABUF, &att) == 0) ? att.result : 0;

		ok = (r_img == -EOPNOTSUPP && r_buf == -EOPNOTSUPP) ? 1 : 0;
		snprintf(msg, sizeof(msg), "img=%d buf=%d", r_img, r_buf);
	}
	report_item("handle.kernel_attach_eopnotsupp", ok, msg);

	if (img_fd >= 0)
		close(img_fd);
	if (buf_fd >= 0)
		close(buf_fd);

	/* 4. Foreign fds (/dev/null, pipe, foreign-ops dma-buf) are rejected by import and fence. */
	null_fd = open("/dev/null", O_RDWR | O_CLOEXEC);
	pfd[0] = -1;
	pfd[1] = -1;
	(void)pipe(pfd);
	foreign_fd = -1;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_MAKE_FOREIGN_DMABUF, &foreign_fd);

	ok = 1;
	{
		int bad_fds[3];
		int idx;

		bad_fds[0] = null_fd;
		bad_fds[1] = pfd[0];
		bad_fds[2] = foreign_fd;
		for (idx = 0; idx < 3; idx++) {
			if (bad_fds[idx] < 0) {
				ok = 0;
				break;
			}
			memset(&imp_img, 0, sizeof(imp_img));
			imp_img.version = GPU_ABI_VERSION;
			imp_img.size = sizeof(imp_img);
			imp_img.fd = bad_fds[idx];
			if (ioctl(gpu_fd, GPU_RESOURCE_IMPORT, &imp_img) == 0)
				ok = 0;

			memset(&imp_alloc, 0, sizeof(imp_alloc));
			imp_alloc.version = GPU_ABI_VERSION;
			imp_alloc.size = sizeof(imp_alloc);
			imp_alloc.fd = bad_fds[idx];
			if (ioctl(gpu_fd, GPU_ALLOCATION_IMPORT, &imp_alloc) == 0)
				ok = 0;

			memset(&fstate, 0, sizeof(fstate));
			fstate.version = GPU_ABI_VERSION;
			fstate.size = sizeof(fstate);
			fstate.fd = bad_fds[idx];
			if (ioctl(gpu_fd, GPU_FENCE_QUERY, &fstate) == 0)
				ok = 0;
		}
	}
	if (null_fd >= 0)
		close(null_fd);
	if (pfd[0] >= 0)
		close(pfd[0]);
	if (pfd[1] >= 0)
		close(pfd[1]);
	if (foreign_fd >= 0)
		close(foreign_fd);
	report_item("handle.foreign_fds_rejected", ok, "null+pipe+foreign_dmabuf");

	/* 5. GPU_HANDLE_CLOFORK is rejected with EINVAL on image, alloc, and fence exports. */
	ok = 1;
	dummy_fd = -1;
	if (gpu_export_image(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOFORK, &dummy_fd) == 0 || errno != EINVAL)
		ok = 0;
	if (gpu_export_alloc(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOFORK, &dummy_fd) == 0 || errno != EINVAL)
		ok = 0;
	fgen = 0ULL;
	if (fence_create(gpu_fd, GPU_HANDLE_CLOFORK, 0U, &dummy_fd, &fgen) == 0 || errno != EINVAL)
		ok = 0;
	report_item("handle.clofork_einval", ok, "ok");

	/* 6. Hitting RLIMIT_NOFILE fails cleanly with EMFILE. */
	pid = fork();
	if (pid == 0) {
		struct rlimit rl;
		int fillers[64];
		int nf;
		int dfd;
		uint64_t dg;

		rl.rlim_cur = 24;
		rl.rlim_max = 24;
		if (setrlimit(RLIMIT_NOFILE, &rl) != 0)
			_exit(10);

		nf = 0;
		while (nf < 64) {
			int n = open("/dev/null", O_RDONLY);
			if (n < 0)
				break;
			fillers[nf++] = n;
		}

		dfd = -1;
		if (gpu_export_image(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOEXEC, &dfd) == 0 ||
		    errno != EMFILE)
			_exit(11);

		dg = 0ULL;
		if (fence_create(gpu_fd, GPU_HANDLE_CLOEXEC, 0U, &dfd, &dg) == 0 ||
		    errno != EMFILE)
			_exit(12);

		while (nf > 0)
			close(fillers[--nf]);
		_exit(0);
	}
	status = -1;
	if (pid > 0)
		(void)waitpid(pid, &status, 0);
	ok = (pid > 0 && WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "child_status=0x%x", status);
	report_item("handle.rlimit_nofile_emfile", ok, msg);

	/*
	 * 7. Publish copyout failure (read-only user page) AND post-publish
	 * file creation failure must leak zero fds, zero module refs, and zero pmem.
	 */
	fds_before = count_open_fds();
	ref_before = read_module_refcnt("ikvf_test");
	live_before = 0ULL;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_PMEM_LIVE, &live_before);

	ok = 1;
	ro_page = mmap(NULL, 4096U, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (ro_page == MAP_FAILED) {
		ok = 0;
	} else {
		ro_img = (struct gpu_resource_export *)ro_page;
		memset(ro_img, 0, sizeof(*ro_img));
		ro_img->version = GPU_ABI_VERSION;
		ro_img->size = sizeof(*ro_img);
		ro_img->handle = blob_h;
		ro_img->flags = GPU_HANDLE_CLOEXEC;
		ro_img->fd = -1;
		ro_img->image.version = GPU_ABI_VERSION;
		ro_img->image.size = sizeof(ro_img->image);
		ro_img->image.width = 64U;
		ro_img->image.height = 64U;
		ro_img->image.format = GPU_PIXEL_BGRA8888;
		ro_img->image.stride = 256U;
		ro_img->image.allocation_bytes = 16384U;
		ro_img->image.usage = 1U;
		ro_img->image.tiling = GPU_IMAGE_LINEAR;

		ro_fence = (struct gpu_fence_create *)((uint8_t *)ro_page + 512U);
		memset(ro_fence, 0, sizeof(*ro_fence));
		ro_fence->version = GPU_ABI_VERSION;
		ro_fence->size = sizeof(*ro_fence);
		ro_fence->flags = GPU_HANDLE_CLOEXEC;
		ro_fence->fd = -1;

		(void)mprotect(ro_page, 4096U, PROT_READ);

		/* Both copyin succeeds, then publish copyout faults with EFAULT. */
		rc = ioctl(gpu_fd, GPU_RESOURCE_EXPORT, ro_img);
		if (rc == 0 || errno != EFAULT)
			ok = 0;
		rc = ioctl(gpu_fd, GPU_FENCE_CREATE, ro_fence);
		if (rc == 0 || errno != EFAULT)
			ok = 0;
		munmap(ro_page, 4096U);
	}

	/* Injects post-publish file-creation failures for image, alloc, and fence. */
	dummy_fd = -1;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_FAIL_NEXT_HANDLE_FILE);
	if (gpu_export_image(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOEXEC, &dummy_fd) == 0)
		ok = 0;

	(void)ioctl(ctl_fd, IKVF_TEST_CTL_FAIL_NEXT_HANDLE_FILE);
	if (gpu_export_alloc(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOEXEC, &dummy_fd) == 0)
		ok = 0;

	(void)ioctl(ctl_fd, IKVF_TEST_CTL_FAIL_NEXT_HANDLE_FILE);
	fgen = 0ULL;
	if (fence_create(gpu_fd, GPU_HANDLE_CLOEXEC, 0U, &dummy_fd, &fgen) == 0)
		ok = 0;

	fds_after = count_open_fds();
	ref_after = read_module_refcnt("ikvf_test");
	live_after = 0ULL;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_PMEM_LIVE, &live_after);

	if (fds_before != fds_after || ref_before != ref_after || live_before != live_after)
		ok = 0;
	snprintf(msg, sizeof(msg), "fds=%d->%d ref=%d->%d pmem=%llu->%llu",
		 fds_before, fds_after, ref_before, ref_after,
		 (unsigned long long)live_before, (unsigned long long)live_after);
	report_item("handle.publish_and_file_fail_no_leak", ok, msg);

	/* Closes open handles so SCM_RIGHTS and detach tests can unload ikvf_test.ko. */
	close(gpu_fd);
	close(ctl_fd);

	/* 8-10. Three SCM_RIGHTS lifecycle patterns with rmmod verification. */
	msg[0] = '\0';
	ok = run_scm_rights_pattern(0, test_ko_path, msg, sizeof(msg));
	report_item("handle.scm_rights_sender_closes", ok, msg);

	msg[0] = '\0';
	ok = run_scm_rights_pattern(1, test_ko_path, msg, sizeof(msg));
	report_item("handle.scm_rights_sender_dies_before_recv", ok, msg);

	msg[0] = '\0';
	ok = run_scm_rights_pattern(2, test_ko_path, msg, sizeof(msg));
	report_item("handle.scm_rights_sender_dies_after_recv", ok, msg);

	/*
	 * 11. Fence surviving device unbind/detach must still release its
	 * recorded owner module reference so rmmod succeeds after final close.
	 */
	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	ctl_fd = open_ctl();
	ok = 0;
	if (gpu_fd >= 0 && ctl_fd >= 0) {
		fence_fd = -1;
		fgen = 0ULL;
		if (fence_create(gpu_fd, GPU_HANDLE_CLOEXEC, 0U, &fence_fd, &fgen) == 0) {
			int busy_rc;
			int rm_rc;
			int rel_rc;

			/* Closes /dev/gpu0 so only the standalone fence holds a module ref. */
			close(gpu_fd);
			gpu_fd = -1;

			/* Detaches device cleanly (ikvf_active_owner becomes NULL). */
			(void)ioctl(ctl_fd, IKVF_TEST_CTL_UNBIND_ONLY);
			close(ctl_fd);
			ctl_fd = -1;

			/* Module must still be pinned while fence_fd is open. */
			busy_rc = sys_delete_module("ikvf_test", O_NONBLOCK);
			close(fence_fd);

			/* After closing fence_fd, recorded owner ref must drop to 0 and rmmod succeed. */
			rm_rc = sys_delete_module("ikvf_test", O_NONBLOCK);
			rel_rc = (rm_rc == 0 && test_ko_path != NULL) ? load_module_file(test_ko_path, "") : -1;
			ok = (busy_rc < 0 && rm_rc == 0 && rel_rc == 0) ? 1 : 0;
			snprintf(msg, sizeof(msg), "busy_rc=%d rm_rc=%d reload=%d", busy_rc, rm_rc, rel_rc);
		}
	}
	if (gpu_fd >= 0)
		close(gpu_fd);
	if (ctl_fd >= 0)
		close(ctl_fd);
	report_item("handle.fence_put_after_detach_releases_owner", ok, msg);
}

/* Shared context for the 60-second ioctl-copyout (MADV_DONTNEED) vs mmap/munmap race. */
struct ioctl_mmap_race_ctx {
	int gpu_fd;
	uint64_t handle;
	uint64_t map_offset;
	uint64_t map_bytes;
	volatile int stop;
	volatile int ioctl_err;
	volatile int mmap_err;
	volatile uint64_t ioctl_iters;
	volatile uint64_t mmap_iters;
};

/* Thread A: triggers page faults on every 64 KiB copyout while holding session admission. */
static void *
race_ioctl_copyout_thread(
	void *arg)
{
	struct ioctl_mmap_race_ctx *ctx;
	uint8_t *buf;

	ctx = (struct ioctl_mmap_race_ctx *)arg;
	buf = mmap(NULL, GPU_COPY_MAX, PROT_READ | PROT_WRITE,
		   MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
	if (buf == MAP_FAILED) {
		__atomic_store_n(&ctx->ioctl_err, 1, __ATOMIC_RELEASE);
		return NULL;
	}

	while (__atomic_load_n(&ctx->stop, __ATOMIC_ACQUIRE) == 0) {
		(void)madvise(buf, GPU_COPY_MAX, MADV_DONTNEED);
		if (gpu_read_res(ctx->gpu_fd, ctx->handle, 0U, buf, GPU_COPY_MAX) != 0) {
			__atomic_store_n(&ctx->ioctl_err, 2, __ATOMIC_RELEASE);
			break;
		}
		if (buf[0] != 0x5AU || buf[GPU_COPY_MAX - 1U] != 0x5AU) {
			__atomic_store_n(&ctx->ioctl_err, 3, __ATOMIC_RELEASE);
			break;
		}
		__atomic_fetch_add(&ctx->ioctl_iters, 1ULL, __ATOMIC_RELAXED);
	}

	munmap(buf, GPU_COPY_MAX);
	return NULL;
}

/* Thread B: rapidly maps and unmaps the same open fd under mmap_lock write. */
static void *
race_mmap_munmap_thread(
	void *arg)
{
	struct ioctl_mmap_race_ctx *ctx;
	uint8_t *ptr;

	ctx = (struct ioctl_mmap_race_ctx *)arg;
	while (__atomic_load_n(&ctx->stop, __ATOMIC_ACQUIRE) == 0) {
		ptr = mmap(NULL, (size_t)ctx->map_bytes, PROT_READ | PROT_WRITE,
			   MAP_SHARED, ctx->gpu_fd, (off_t)ctx->map_offset);
		if (ptr == MAP_FAILED) {
			__atomic_store_n(&ctx->mmap_err, 1, __ATOMIC_RELEASE);
			break;
		}
		if (ptr[0] != 0x5AU) {
			munmap(ptr, (size_t)ctx->map_bytes);
			__atomic_store_n(&ctx->mmap_err, 2, __ATOMIC_RELEASE);
			break;
		}
		munmap(ptr, (size_t)ctx->map_bytes);
		__atomic_fetch_add(&ctx->mmap_iters, 1ULL, __ATOMIC_RELAXED);
	}

	return NULL;
}

/* Runs the 60-second ioctl-copyout (MADV_DONTNEED) vs mmap/munmap deadlock stress test. */
static void
test_race_suite(void)
{
	struct ioctl_mmap_race_ctx ctx;
	uint8_t seed[GPU_COPY_MAX];
	pthread_t th_ioctl;
	pthread_t th_mmap;
	uint64_t t0;
	int gpu_fd;
	int ok;
	char msg[160];

	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	if (gpu_fd < 0) {
		report_item("race.open", 0, "open /dev/gpu0 failed");
		return;
	}

	memset(&ctx, 0, sizeof(ctx));
	ctx.gpu_fd = gpu_fd;
	if (gpu_create_res(gpu_fd, GPU_COPY_MAX, &ctx.handle) != 0) {
		report_item("race.create_res", 0, "GPU_RESOURCE_CREATE failed");
		close(gpu_fd);
		return;
	}

	memset(seed, 0x5A, sizeof(seed));
	(void)gpu_write_res(gpu_fd, ctx.handle, 0U, seed, GPU_COPY_MAX);

	if (gpu_map_res(gpu_fd, ctx.handle, &ctx.map_offset, &ctx.map_bytes) != 0) {
		report_item("race.map_token", 0, "GPU_RESOURCE_MAP failed");
		close(gpu_fd);
		return;
	}

	ok = 0;
	if (pthread_create(&th_ioctl, NULL, race_ioctl_copyout_thread, &ctx) == 0) {
		if (pthread_create(&th_mmap, NULL, race_mmap_munmap_thread, &ctx) == 0) {
			t0 = monotonic_ms();
			while (monotonic_ms() - t0 < 60000ULL) {
				if (__atomic_load_n(&ctx.ioctl_err, __ATOMIC_ACQUIRE) != 0 ||
				    __atomic_load_n(&ctx.mmap_err, __ATOMIC_ACQUIRE) != 0)
					break;
				usleep(100000);
			}
			__atomic_store_n(&ctx.stop, 1, __ATOMIC_RELEASE);
			pthread_join(th_mmap, NULL);
			pthread_join(th_ioctl, NULL);

			ok = (ctx.ioctl_err == 0 &&
			      ctx.mmap_err == 0 &&
			      ctx.ioctl_iters > 0ULL &&
			      ctx.mmap_iters > 0ULL) ? 1 : 0;
			snprintf(msg, sizeof(msg),
				 "ioctl_iters=%llu mmap_iters=%llu errs=%d,%d",
				 (unsigned long long)ctx.ioctl_iters,
				 (unsigned long long)ctx.mmap_iters,
				 ctx.ioctl_err, ctx.mmap_err);
		} else {
			__atomic_store_n(&ctx.stop, 1, __ATOMIC_RELEASE);
			pthread_join(th_ioctl, NULL);
			snprintf(msg, sizeof(msg), "pthread_create mmap failed");
		}
	} else {
		snprintf(msg, sizeof(msg), "pthread_create ioctl failed");
	}
	report_item("race.ioctl_copyout_vs_mmap_60s", ok, msg);

	(void)gpu_destroy_res(gpu_fd, ctx.handle);
	close(gpu_fd);
}

/* Shared state for concurrent healthy-session monitoring during kill-9 stress. */
struct stress_monitor_ctx {
	volatile int stop;
	volatile int error;
	volatile uint64_t ops;
};

/* Keeps an independent /dev/gpu0 session healthy across 1000 concurrent kill-9s. */
static void *
stress_monitor_thread(
	void *arg)
{
	struct stress_monitor_ctx *ctx;
	struct gpu_info info;
	uint64_t h;
	int fd;

	ctx = (struct stress_monitor_ctx *)arg;
	fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	if (fd < 0) {
		__atomic_store_n(&ctx->error, 1, __ATOMIC_RELEASE);
		return NULL;
	}

	while (__atomic_load_n(&ctx->stop, __ATOMIC_ACQUIRE) == 0) {
		memset(&info, 0, sizeof(info));
		info.version = GPU_ABI_VERSION;
		info.size = sizeof(info);
		if (ioctl(fd, GPU_GET_INFO, &info) != 0) {
			__atomic_store_n(&ctx->error, 2, __ATOMIC_RELEASE);
			break;
		}
		h = 0ULL;
		if (gpu_create_res(fd, 4096U, &h) != 0) {
			__atomic_store_n(&ctx->error, 3, __ATOMIC_RELEASE);
			break;
		}
		if (gpu_destroy_res(fd, h) != 0) {
			__atomic_store_n(&ctx->error, 4, __ATOMIC_RELEASE);
			break;
		}
		__atomic_fetch_add(&ctx->ops, 1ULL, __ATOMIC_RELAXED);
		usleep(5000);
	}

	close(fd);
	return NULL;
}

/* Runs 1000 open -> resource -> job -> kill -9 cycles across 4 parallel worker processes. */
static void
test_stress_suite(void)
{
	struct stress_monitor_ctx mon;
	pthread_t mon_th;
	pid_t workers[4];
	int ctl_fd;
	uint32_t delay_ms;
	uint64_t live_after;
	long long mem_before;
	long long mem_after;
	long long cma_before;
	long long cma_after;
	long long mem_drop;
	long long cma_drop;
	int w;
	int ok;
	int workers_ok;
	int status;
	unsigned int wait_ms;
	char msg[200];

	ctl_fd = open_ctl();
	if (ctl_fd < 0) {
		report_item("stress.open_ctl", 0, "open ctl failed");
		return;
	}

	delay_ms = 10U;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_SET_JOB_DELAY_MS, &delay_ms);

	mem_before = read_meminfo_kb("MemFree:");
	cma_before = read_meminfo_kb("CmaFree:");

	memset(&mon, 0, sizeof(mon));
	if (pthread_create(&mon_th, NULL, stress_monitor_thread, &mon) != 0) {
		report_item("stress.monitor_start", 0, "pthread_create failed");
		close(ctl_fd);
		return;
	}

	/* Spawns 4 worker processes, each running 250 open/resource/job/kill-9 rounds (1000 total). */
	for (w = 0; w < 4; w++) {
		workers[w] = fork();
		if (workers[w] == 0) {
			unsigned int iter;

			close(ctl_fd);
			for (iter = 0U; iter < 250U; iter++) {
				int p[2];
				pid_t victim;
				char ch;
				int vst;

				if (pipe(p) != 0)
					_exit(10);

				victim = fork();
				if (victim == 0) {
					int gfd;
					uint64_t rh;
					struct gpu_command_submit sreq;
					uint32_t word;

					close(p[0]);
					gfd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
					if (gfd < 0)
						_exit(20);
					rh = 0ULL;
					if (gpu_create_res(gfd, 8192U, &rh) != 0)
						_exit(21);
					word = 0xCAFEBABEU;
					memset(&sreq, 0, sizeof(sreq));
					sreq.version = GPU_ABI_VERSION;
					sreq.size = sizeof(sreq);
					sreq.address = (uint64_t)(uintptr_t)&word;
					sreq.bytes = sizeof(word);
					if (ioctl(gfd, GPU_COMMAND_SUBMIT, &sreq) != 0)
						_exit(22);

					ch = 'K';
					(void)write(p[1], &ch, 1);
					close(p[1]);
					for (;;)
						pause();
				}

				close(p[1]);
				if (victim < 0) {
					close(p[0]);
					_exit(11);
				}

				if (read(p[0], &ch, 1) != 1) {
					kill(victim, SIGKILL);
					(void)waitpid(victim, &vst, 0);
					close(p[0]);
					_exit(12);
				}
				close(p[0]);

				kill(victim, SIGKILL);
				(void)waitpid(victim, &vst, 0);
			}
			_exit(0);
		}
	}

	workers_ok = 1;
	for (w = 0; w < 4; w++) {
		status = -1;
		if (workers[w] <= 0) {
			workers_ok = 0;
			continue;
		}
		(void)waitpid(workers[w], &status, 0);
		if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
			workers_ok = 0;
	}

	__atomic_store_n(&mon.stop, 1, __ATOMIC_RELEASE);
	pthread_join(mon_th, NULL);

	/* Waits briefly for final fput task_work drains to complete. */
	live_after = 1ULL;
	for (wait_ms = 0U; wait_ms < 2000U; wait_ms += 20U) {
		(void)ioctl(ctl_fd, IKVF_TEST_CTL_PMEM_LIVE, &live_after);
		if (live_after == 0ULL)
			break;
		usleep(20000);
	}

	mem_after = read_meminfo_kb("MemFree:");
	cma_after = read_meminfo_kb("CmaFree:");
	mem_drop = (mem_before >= 0 && mem_after >= 0) ? (mem_before - mem_after) : 0LL;
	cma_drop = (cma_before >= 0 && cma_after >= 0) ? (cma_before - cma_after) : 0LL;

	ok = (workers_ok != 0 && mon.error == 0 && mon.ops > 0ULL) ? 1 : 0;
	snprintf(msg, sizeof(msg), "workers_ok=%d mon_err=%d mon_ops=%llu",
		 workers_ok, mon.error, (unsigned long long)mon.ops);
	report_item("stress.kill9_1000x_no_session_loss", ok, msg);

	ok = (live_after == 0ULL && mem_drop <= 8192LL && cma_drop <= 4096LL) ? 1 : 0;
	snprintf(msg, sizeof(msg), "pmem_live=%llu MemFree=%lld->%lld(drop=%lldkB) CmaFree=%lld->%lld(drop=%lldkB)",
		 (unsigned long long)live_after,
		 mem_before, mem_after, mem_drop,
		 cma_before, cma_after, cma_drop);
	report_item("stress.kill9_1000x_no_leak", ok, msg);

	delay_ms = 2U;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_SET_JOB_DELAY_MS, &delay_ms);
	close(ctl_fd);
}

/*
 * Final test: triggers forced device removal while an open session, RAM mmap,
 * exported image dma-buf fd, and fence fd remain live; verifies ENODEV on
 * ioctl, live RAM mmap access, and safe teardown without dma_free_attrs().
 */
static void
test_remove_suite(void)
{
	struct gpu_info info;
	uint64_t blob_h;
	uint64_t map_off;
	uint64_t map_bytes;
	uint64_t fence_gen;
	uint64_t live_after;
	uint8_t *mapped;
	int gpu_fd;
	int ctl_fd;
	int img_fd;
	int fence_fd;
	int rc;
	int saved_errno;
	int ok;
	char msg[160];

	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	ctl_fd = open_ctl();
	if (gpu_fd < 0 || ctl_fd < 0) {
		report_item("remove.open", 0, "open /dev/gpu0 or ctl failed");
		if (gpu_fd >= 0)
			close(gpu_fd);
		if (ctl_fd >= 0)
			close(ctl_fd);
		return;
	}

	blob_h = 0ULL;
	img_fd = -1;
	fence_fd = -1;
	fence_gen = 0ULL;
	mapped = MAP_FAILED;
	map_off = 0ULL;
	map_bytes = 0ULL;

	if (gpu_create_blob(gpu_fd, 16384U, GPU_BLOB_MAPPABLE | GPU_BLOB_SHAREABLE, &blob_h) != 0 ||
	    gpu_map_res(gpu_fd, blob_h, &map_off, &map_bytes) != 0 ||
	    gpu_export_image(gpu_fd, blob_h, 16384U, GPU_HANDLE_CLOEXEC, &img_fd) != 0 ||
	    fence_create(gpu_fd, GPU_HANDLE_CLOEXEC, 0U, &fence_fd, &fence_gen) != 0) {
		report_item("remove.setup", 0, "failed to prepare live handles");
		goto cleanup;
	}

	mapped = mmap(NULL, (size_t)map_bytes, PROT_READ | PROT_WRITE,
		      MAP_SHARED, gpu_fd, (off_t)map_off);
	if (mapped == MAP_FAILED) {
		report_item("remove.setup_mmap", 0, "mmap failed");
		goto cleanup;
	}
	mapped[0] = 0x3CU;
	mapped[8192] = 0xC3U;

	/* Triggers forced removal while gpu_fd, mapped, img_fd, and fence_fd stay open. */
	rc = ioctl(ctl_fd, IKVF_TEST_CTL_FORCE_REMOVE);
	ok = (rc == 0) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, errno);
	report_item("remove.force_remove_triggered", ok, msg);

	/* 1. Subsequent ioctl on the existing open must report ENODEV. */
	memset(&info, 0, sizeof(info));
	info.version = GPU_ABI_VERSION;
	info.size = sizeof(info);
	rc = ioctl(gpu_fd, GPU_GET_INFO, &info);
	saved_errno = errno;
	ok = (rc < 0 && saved_errno == ENODEV) ? 1 : 0;
	snprintf(msg, sizeof(msg), "rc=%d errno=%d", rc, saved_errno);
	report_item("remove.ioctl_returns_enodev", ok, msg);

	/* 2. Existing RAM mmap remains readable and writable. */
	ok = 0;
	if (mapped[0] == 0x3CU && mapped[8192] == 0xC3U) {
		mapped[0] = 0x7EU;
		mapped[8192] = 0xE7U;
		if (mapped[0] == 0x7EU && mapped[8192] == 0xE7U)
			ok = 1;
	}
	report_item("remove.ram_mmap_stays_live", ok, "ok");

cleanup:
	/* 3. Closes everything cleanly; abandoned frees must skip dma_free_attrs(). */
	if (mapped != MAP_FAILED)
		munmap(mapped, (size_t)map_bytes);
	if (img_fd >= 0)
		close(img_fd);
	if (fence_fd >= 0)
		close(fence_fd);
	if (gpu_fd >= 0)
		close(gpu_fd);

	live_after = 1ULL;
	(void)ioctl(ctl_fd, IKVF_TEST_CTL_PMEM_LIVE, &live_after);
	close(ctl_fd);

	ok = (live_after == 0ULL) ? 1 : 0;
	snprintf(msg, sizeof(msg), "pmem_live=%llu", (unsigned long long)live_after);
	report_item("remove.all_closed_records_drained", ok, msg);
}

/*
 * x86_64 IOMMU verification suite: confirms active IOMMU_DOMAIN_DMA with a
 * vmalloc physically-discontiguous allocation, then verifies second-resource
 * and mid-allocation subrange mmap, split munmap, and image export.
 */
static void
test_iommu_suite(void)
{
	struct ikvf_test_iommu_info iinfo;
	uint64_t h1;
	uint64_t h2;
	uint64_t h3;
	uint64_t off1;
	uint64_t off2;
	uint64_t off3;
	uint64_t len1;
	uint64_t len2;
	uint64_t len3;
	uint8_t *seed;
	uint8_t *checkbuf;
	uint8_t *p2;
	uint8_t *p3;
	int gpu_fd;
	int ctl_fd;
	int img_fd;
	int ok;
	size_t alloc_sz;
	size_t sub_off;
	size_t sub_len;
	size_t i;
	off_t end_off;
	void *mptr;
	char msg[200];

	ctl_fd = open_ctl();
	gpu_fd = open("/dev/gpu0", O_RDWR | O_CLOEXEC);
	if (ctl_fd < 0 || gpu_fd < 0) {
		report_item("iommu.open", 0, "open ctl or /dev/gpu0 failed");
		if (ctl_fd >= 0)
			close(ctl_fd);
		if (gpu_fd >= 0)
			close(gpu_fd);
		return;
	}

	/* 1. Verifies IOMMU_DOMAIN_DMA + is_vmalloc_addr + discontiguous PFNs. */
	memset(&iinfo, 0, sizeof(iinfo));
	ok = 0;
	if (ioctl(ctl_fd, IKVF_TEST_CTL_IOMMU_INFO, &iinfo) == 0 &&
	    iinfo.domain_is_dma != 0U &&
	    iinfo.vmalloc_ok != 0U &&
	    iinfo.discontig_ok != 0U) {
		ok = 1;
	}
	snprintf(msg, sizeof(msg),
		 "domain_type=%u is_dma=%u vmalloc=%u discontig=%u bytes=%llu page=%u",
		 iinfo.domain_type, iinfo.domain_is_dma, iinfo.vmalloc_ok,
		 iinfo.discontig_ok, (unsigned long long)iinfo.alloc_bytes,
		 iinfo.discontig_page);
	report_item("iommu.dma_vmalloc_discontig_proof", ok, msg);

	/* 2. Second resource (256 KiB, vmalloc discontiguous under IOMMU) + subrange mmap. */
	alloc_sz = 262144U;
	sub_off = 12288U;
	sub_len = 16384U;
	seed = malloc(alloc_sz);
	checkbuf = malloc(alloc_sz);
	h1 = 0ULL;
	h2 = 0ULL;
	h3 = 0ULL;
	ok = 0;
	if (seed != NULL && checkbuf != NULL &&
	    gpu_create_blob(gpu_fd, 65536U, GPU_BLOB_MAPPABLE | GPU_BLOB_SHAREABLE, &h1) == 0 &&
	    gpu_create_blob(gpu_fd, alloc_sz, GPU_BLOB_MAPPABLE | GPU_BLOB_SHAREABLE, &h2) == 0 &&
	    gpu_create_res(gpu_fd, 12288U, &h3) == 0 &&
	    gpu_map_res(gpu_fd, h1, &off1, &len1) == 0 &&
	    gpu_map_res(gpu_fd, h2, &off2, &len2) == 0 &&
	    gpu_map_res(gpu_fd, h3, &off3, &len3) == 0) {
		for (i = 0U; i < alloc_sz; i++)
			seed[i] = (uint8_t)(0x10U + ((i / 4096U) & 0x3fU));

		/* Writes 256 KiB in 64 KiB chunks via GPU_RESOURCE_WRITE. */
		for (i = 0U; i < alloc_sz; i += GPU_COPY_MAX)
			(void)gpu_write_res(gpu_fd, h2, i, seed + i, GPU_COPY_MAX);

		/* Maps subrange starting at page 3 (offset 12 KiB, 4 pages = 16 KiB). */
		p2 = mmap(NULL, sub_len, PROT_READ | PROT_WRITE, MAP_SHARED,
			  gpu_fd, (off_t)(off2 + sub_off));
		if (p2 != MAP_FAILED) {
			/* Checks initial bytes match pages 3..6 (NOT page 0!). */
			ok = 1;
			if (p2[0] != (uint8_t)(0x10U + 3U) ||
			    p2[4096] != (uint8_t)(0x10U + 4U) ||
			    p2[8192] != (uint8_t)(0x10U + 5U) ||
			    p2[12288] != (uint8_t)(0x10U + 6U)) {
				ok = 0;
				snprintf(msg, sizeof(msg),
					 "wrong initial pages: got 0x%02x,0x%02x,0x%02x,0x%02x exp 0x13..0x16",
					 p2[0], p2[4096], p2[8192], p2[12288]);
			}

			/* Writes distinct markers into pages 3..6 via mmap and verifies full 256 KiB readback. */
			for (i = 0U; i < sub_len; i++)
				p2[i] = (uint8_t)(0xC0U + ((i / 4096U) & 0x0fU));

			memset(checkbuf, 0, alloc_sz);
			for (i = 0U; i < alloc_sz; i += GPU_COPY_MAX)
				(void)gpu_read_res(gpu_fd, h2, i, checkbuf + i, GPU_COPY_MAX);

			if (ok != 0) {
				for (i = 0U; i < alloc_sz; i++) {
					size_t pg = i / 4096U;
					uint8_t exp;

					if (pg >= 3U && pg <= 6U)
						exp = (uint8_t)(0xC0U + (pg - 3U));
					else
						exp = (uint8_t)(0x10U + (pg & 0x3fU));
					if (checkbuf[i] != exp) {
						ok = 0;
						snprintf(msg, sizeof(msg),
							 "readback mismatch byte=%zu pg=%zu got=0x%02x exp=0x%02x",
							 i, pg, checkbuf[i], exp);
						break;
					}
				}
			}
			munmap(p2, sub_len);
		} else {
			snprintf(msg, sizeof(msg), "subrange mmap failed errno=%d", errno);
		}
	}
	report_item("iommu.second_resource_subrange_mmap", ok, ok ? "ok" : msg);
	free(seed);
	free(checkbuf);

	/* 3. Split munmap (remove middle page) releases exactly once on final unmap. */
	p3 = mmap(NULL, 12288U, PROT_READ | PROT_WRITE, MAP_SHARED, gpu_fd, (off_t)off3);
	ok = 0;
	if (p3 != MAP_FAILED) {
		int b1;
		int b2;
		int d3;

		(void)munmap(p3 + 4096U, 4096U);
		b1 = (gpu_destroy_res(gpu_fd, h3) < 0 && errno == EBUSY) ? 1 : 0;
		(void)munmap(p3, 4096U);
		b2 = (gpu_destroy_res(gpu_fd, h3) < 0 && errno == EBUSY) ? 1 : 0;
		(void)munmap(p3 + 8192U, 4096U);
		d3 = (gpu_destroy_res(gpu_fd, h3) == 0) ? 1 : 0;
		ok = (b1 && b2 && d3) ? 1 : 0;
		snprintf(msg, sizeof(msg), "b1=%d b2=%d d3=%d", b1, b2, d3);
	}
	report_item("iommu.split_munmap_single_release", ok, msg);

	/* 4. Image export dma-buf lseek size + mmap refusal under IOMMU. */
	img_fd = -1;
	ok = 0;
	if (gpu_export_image(gpu_fd, h1, 65536U, GPU_HANDLE_CLOEXEC, &img_fd) == 0 && img_fd >= 0) {
		end_off = lseek(img_fd, 0, SEEK_END);
		mptr = mmap(NULL, 4096U, PROT_READ, MAP_SHARED, img_fd, 0);
		if (end_off == 65536 && mptr == MAP_FAILED)
			ok = 1;
		if (mptr != MAP_FAILED)
			munmap(mptr, 4096U);
		snprintf(msg, sizeof(msg), "size=%lld mmap_errno=%d", (long long)end_off, errno);
		close(img_fd);
	} else {
		snprintf(msg, sizeof(msg), "export failed errno=%d", errno);
	}
	report_item("iommu.image_export", ok, msg);

	(void)gpu_destroy_res(gpu_fd, h2);
	(void)gpu_destroy_res(gpu_fd, h1);
	close(gpu_fd);
	close(ctl_fd);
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
	signal(SIGPIPE, SIG_IGN);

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
	if (strcmp(suite, "race") == 0 || strcmp(suite, "all") == 0)
		test_race_suite();
	if (strcmp(suite, "poll") == 0 || strcmp(suite, "all") == 0)
		test_poll_suite(test_ko);
	if (strcmp(suite, "fence") == 0 || strcmp(suite, "all") == 0)
		test_fence_suite();
	if (strcmp(suite, "handle") == 0 || strcmp(suite, "all") == 0)
		test_handle_suite(test_ko);
	if (strcmp(suite, "stress") == 0 || strcmp(suite, "all") == 0)
		test_stress_suite();
	if (strcmp(suite, "remove") == 0 || strcmp(suite, "all") == 0)
		test_remove_suite();
	if (strcmp(suite, "iommu") == 0)
		test_iommu_suite();

	printf("ikvf-user-test: passed=%u failed=%u\n", g_passed, g_failed);
	if (g_failed != 0U || g_passed == 0U) {
		printf("IKVF-RESULT FAIL\n");
		return 1;
	}

	printf("IKVF-RESULT PASS\n");
	return 0;
}
