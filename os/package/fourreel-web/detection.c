#define _GNU_SOURCE
#include "detection.h"

#include <errno.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

#define WORKER "/usr/libexec/4reel-yolo"
enum { FRAME_BYTES = DETECTION_WIDTH * DETECTION_HEIGHT, BOX_BYTES = 2048 };

static int channel = -1;
static pid_t worker = -1;
static bool pending, failed;
static int64_t next_ms, deadline_ms;
static uint8_t frame[FRAME_BYTES];
/* Wire format: grayscale pixels followed by the worker's JSON detections. */
static uint8_t preview[FRAME_BYTES + BOX_BYTES];
static size_t preview_length;

void detection_stop(void)
{
    if (channel >= 0) {
        close(channel);
        channel = -1;
    }
    if (worker > 0) {
        kill(worker, SIGKILL);
        while (waitpid(worker, NULL, 0) < 0 && errno == EINTR) {}
        worker = -1;
    }
    pending = failed = false;
    next_ms = 0;
    preview_length = 0;
}

static void worker_failed(int64_t now_ms)
{
    detection_stop();
    failed = true;
    next_ms = now_ms + 10000;
    fprintf(stderr, "YOLO inference stopped; retrying in 10 seconds\n");
}

static int start_worker(void)
{
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair) < 0)
        return -1;
    worker = fork();
    if (worker == 0) {
        if (dup2(pair[1], STDIN_FILENO) < 0 ||
            syscall(SYS_close_range, 3, ~0U, 0) < 0)
            _exit(126);
        execl(WORKER, WORKER, (char *)NULL);
        _exit(127);
    }
    close(pair[1]);
    if (worker < 0) {
        close(pair[0]);
        return -1;
    }
    channel = pair[0];
    return 0;
}

uint8_t *detection_next_frame(int64_t now_ms)
{
    if (pending) {
        char boxes[BOX_BYTES];
        ssize_t count = recv(channel, boxes, sizeof(boxes), MSG_DONTWAIT | MSG_TRUNC);
        if (count < 0 && (errno == EAGAIN || errno == EINTR) && now_ms < deadline_ms)
            return NULL;
        if (count <= 0 || (size_t)count > sizeof(boxes)) {
            worker_failed(now_ms);
            return NULL;
        }
        memcpy(preview, frame, sizeof(frame));
        memcpy(preview + sizeof(frame), boxes, count);
        preview_length = sizeof(frame) + count;
        pending = failed = false;
    }
    if (now_ms < next_ms)
        return NULL;
    if (channel < 0 && start_worker() < 0) {
        worker_failed(now_ms);
        return NULL;
    }
    return frame;
}

void detection_submit(int64_t now_ms)
{
    if (send(channel, frame, sizeof(frame), MSG_DONTWAIT | MSG_NOSIGNAL) != sizeof(frame)) {
        worker_failed(now_ms);
        return;
    }
    pending = true;
    next_ms = now_ms + 125;
    deadline_ms = now_ms + 10000;
}

int detection_failed(void)
{
    return failed;
}

const uint8_t *detection_preview(size_t *length)
{
    *length = preview_length;
    return preview;
}
