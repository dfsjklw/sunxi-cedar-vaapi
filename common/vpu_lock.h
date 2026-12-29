/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * vpu_lock.h - frame-level arbitration between the two VPU users on the A5E.
 *
 * The A527 has a single VE core.  When Sunshine encodes (in-process, through
 * cedar_drv_video.so) while cedar-vad decodes (moonlight stream), both submit
 * jobs to the same /dev/cedar_dev and the vendor driver serialises them badly:
 * decode latency explodes and, under load, a job can wedge the VE completely.
 *
 * This is a cross-process advisory lock (flock) taken once per frame/job, not
 * per session, so both sides keep running - they just take turns on the VPU.
 * Acquisition is bounded: if the other side is stuck inside a wedged job we
 * proceed anyway after VPU_LOCK_TIMEOUT_MS instead of deadlocking.
 *
 * The lock file lives in cedar-vad's RuntimeDirectory (0770, group video);
 * Sunshine runs as a user in the video group, so both can open it.  If the
 * file cannot be opened the lock is silently disabled (older deployments).
 */
#ifndef CEDAR_VPU_LOCK_H
#define CEDAR_VPU_LOCK_H

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/file.h>
#include <time.h>
#include <unistd.h>

#ifndef VPU_LOCK_PATH
#define VPU_LOCK_PATH "/run/cedar-vad/vpu.lock"
#endif
#ifndef VPU_LOCK_TIMEOUT_MS
#define VPU_LOCK_TIMEOUT_MS 200
#endif

static int vpu_lock_fd = -1;
static int vpu_lock_disabled;
static pthread_mutex_t vpu_lock_local = PTHREAD_MUTEX_INITIALIZER;

static int64_t vpu_lock_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void vpu_lock_init(void)
{
    if (vpu_lock_fd >= 0 || vpu_lock_disabled) return;
    int fd = open(VPU_LOCK_PATH, O_RDWR | O_CREAT | O_CLOEXEC, 0660);
    if (fd < 0) {
        /* Whichever process creates the file first owns its group; if the
         * other user made it 0660 for its own group we cannot write it.  flock
         * works on a read-only fd, so fall back to that instead of silently
         * disabling arbitration. */
        fd = open(VPU_LOCK_PATH, O_RDONLY | O_CLOEXEC);
    }
    if (fd < 0) {
        vpu_lock_disabled = 1;
        return;
    }
    if (fchmod(fd, 0660) != 0) {
        /* Not the owner: the file keeps its mode, but flock still works. */
    }
    vpu_lock_fd = fd;
}

/* Create the lock file early (daemon startup) so its owner/group is the
 * daemon's, which both VPU users can open. */
static inline void vpu_lock_ensure(void)
{
    pthread_mutex_lock(&vpu_lock_local);
    vpu_lock_init();
    pthread_mutex_unlock(&vpu_lock_local);
}

/* Returns 1 when the flock was taken, 0 when we proceed without it (other
 * side wedged, or locking unavailable).  Always pair with vpu_lock_release(). */
static inline int vpu_lock_acquire(void)
{
    pthread_mutex_lock(&vpu_lock_local);
    vpu_lock_init();
    if (vpu_lock_fd < 0) return 0;

    int64_t deadline = vpu_lock_now_ms() + VPU_LOCK_TIMEOUT_MS;
    for (;;) {
        if (flock(vpu_lock_fd, LOCK_EX | LOCK_NB) == 0) return 1;
        if (errno != EWOULDBLOCK && errno != EINTR) break;
        if (vpu_lock_now_ms() >= deadline) break;
        usleep(500);
    }
    return 0;
}

static inline void vpu_lock_release(int locked)
{
    if (locked && vpu_lock_fd >= 0) flock(vpu_lock_fd, LOCK_UN);
    pthread_mutex_unlock(&vpu_lock_local);
}

#endif /* CEDAR_VPU_LOCK_H */
