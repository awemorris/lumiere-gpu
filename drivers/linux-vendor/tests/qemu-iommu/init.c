/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Minimal shell-less /init for x86_64 Intel IOMMU QEMU verification.
 *
 * Mounts proc, sysfs, devtmpfs, and debugfs, loads ikvf.ko and
 * ikvf_test.ko (pci=1, binding QEMU's edu device under IOMMU_DOMAIN_DMA),
 * runs /ikvf/ikvf-test --suite iommu, checks kernel log diagnostics, prints
 * IKVF-RESULT PASS/FAIL, and powers off cleanly.
 */

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/klog.h>
#include <sys/mount.h>
#include <sys/reboot.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

static int load_module(const char *path, const char *params);
static int run_user_suite(void);
static int check_klog(void);

/* Loads a kernel module via finit_module(2). */
static int
load_module(
	const char *path,
	const char *params)
{
	int fd;
	long rc;

	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0) {
		printf("iommu-init: open %s failed: errno=%d\n", path, errno);
		return -1;
	}

	rc = syscall(SYS_finit_module, fd, params, 0);
	if (rc < 0) {
		printf("iommu-init: finit_module %s (%s) failed: errno=%d\n",
		       path, params, errno);
		close(fd);
		return -1;
	}

	close(fd);
	return 0;
}

/* Forks and executes /ikvf/ikvf-test --suite iommu. */
static int
run_user_suite(void)
{
	pid_t pid;
	int status;
	char *const argv[] = {
		"/ikvf/ikvf-test",
		"--suite",
		"iommu",
		NULL
	};
	char *const envp[] = { NULL };

	pid = fork();
	if (pid < 0)
		return -1;

	if (pid == 0) {
		execve(argv[0], argv, envp);
		printf("iommu-init: execve failed errno=%d\n", errno);
		_exit(127);
	}

	status = -1;
	if (waitpid(pid, &status, 0) < 0)
		return -1;

	if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
		return -1;

	return 0;
}

/* Scans kernel log buffer for the IOMMU proof line and absence of BUG/WARNING/Oops. */
static int
check_klog(void)
{
	char *buf;
	int len;
	int ok;
	char *line;
	char *saveptr;

	buf = calloc(1U, 262144U);
	if (buf == NULL)
		return -1;

	len = klogctl(3, buf, 262143);
	if (len <= 0) {
		free(buf);
		return -1;
	}
	buf[len] = '\0';

	ok = 0;
	line = strtok_r(buf, "\n", &saveptr);
	while (line != NULL) {
		if (strstr(line, "ikvf-test-iommu:") != NULL) {
			printf("%s\n", line);
			if (strstr(line, "domain_is_dma=1") != NULL &&
			    strstr(line, "vmalloc=1") != NULL &&
			    strstr(line, "discontig=1") != NULL) {
				ok = 1;
			}
		}
		if (strstr(line, "BUG:") != NULL ||
		    strstr(line, "WARNING:") != NULL ||
		    strstr(line, "Oops:") != NULL ||
		    strstr(line, "DMAR:") != NULL) {
			if (strstr(line, "BUG:") != NULL ||
			    strstr(line, "WARNING:") != NULL ||
			    strstr(line, "Oops:") != NULL) {
				printf("iommu-init: unexpected klog: %s\n", line);
				ok = -1;
			}
		}
		line = strtok_r(NULL, "\n", &saveptr);
	}

	free(buf);
	if (ok != 1)
		return -1;

	return 0;
}

/* Init process entry point for the x86_64 IOMMU guest. */
int
main(void)
{
	int rc;
	int klog_ok;

	/* Mounts minimal virtual filesystems without any shell or udev. */
	(void)mkdir("/proc", 0755);
	(void)mkdir("/sys", 0755);
	(void)mkdir("/dev", 0755);
	(void)mount("proc", "/proc", "proc", 0, NULL);
	(void)mount("sysfs", "/sys", "sysfs", 0, NULL);
	(void)mount("devtmpfs", "/dev", "devtmpfs", 0, NULL);
	(void)mkdir("/sys/kernel/debug", 0755);
	(void)mount("debugfs", "/sys/kernel/debug", "debugfs", 0, NULL);

	printf("iommu-init: loading ikvf.ko and ikvf_test.ko (pci=1)\n");
	fflush(stdout);

	if (load_module("/ikvf/ikvf.ko", "") != 0) {
		printf("IKVF-RESULT FAIL load ikvf.ko\n");
		goto poweroff;
	}

	if (load_module("/ikvf/ikvf_test.ko", "pci=1") != 0) {
		printf("IKVF-RESULT FAIL load ikvf_test.ko pci=1\n");
		goto poweroff;
	}

	rc = run_user_suite();
	klog_ok = check_klog();

	/* Unloads test modules cleanly after the suite finishes. */
	(void)syscall(SYS_delete_module, "ikvf_test", O_NONBLOCK);
	(void)syscall(SYS_delete_module, "ikvf", O_NONBLOCK);

	if (rc != 0 || klog_ok != 0) {
		printf("IKVF-RESULT FAIL iommu (user_rc=%d klog_ok=%d)\n", rc, klog_ok);
	} else {
		printf("IKVF-RESULT PASS\n");
	}

poweroff:
	fflush(stdout);
	sync();
	(void)reboot(RB_POWER_OFF);
	for (;;)
		pause();
	return 0;
}
