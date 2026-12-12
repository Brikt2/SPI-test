#define _DEFAULT_SOURCE
#include "mailbox.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/ioctl.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define MBOX_MAJOR_NUM 100
#define IOCTL_MBOX_PROPERTY _IOWR(MBOX_MAJOR_NUM, 0, char *)
#define MBOX_TAG_ALLOC  0x0003000cu
#define MBOX_TAG_LOCK   0x0003000du
#define MBOX_TAG_UNLOCK 0x0003000eu
#define MBOX_TAG_FREE   0x0003000fu

static int property_call(int fd, uint32_t *message, size_t words)
{
    if (fd < 0 || message == NULL || words < 8u) {
        errno = EINVAL;
        return -1;
    }
    message[0] = (uint32_t)(words * sizeof(uint32_t));
    message[1] = 0u; /* request */

    if (ioctl(fd, IOCTL_MBOX_PROPERTY, message) < 0) {
        return -1;
    }
    if (message[1] != 0x80000000u) {
        errno = EPROTO;
        return -1;
    }
    return 0;
}

int mbox_open(void)
{
    int fd = open("/dev/vcio", O_RDWR | O_CLOEXEC);
    if (fd < 0) {
        fprintf(stderr, "Mailbox: cannot open /dev/vcio: %s\n", strerror(errno));
    }
    return fd;
}

void mbox_close(int fd)
{
    if (fd >= 0) {
        (void)close(fd);
    }
}

uint32_t mem_alloc(int fd, uint32_t size, uint32_t alignment, uint32_t flags)
{
    uint32_t msg[9] = {
        0u, 0u,
        MBOX_TAG_ALLOC, 12u, 12u,
        size, alignment, flags,
        0u
    };
    if (property_call(fd, msg, 9u) != 0 || (msg[4] & 0x80000000u) == 0u) {
        return 0u;
    }
    return msg[5];
}

static uint32_t mem_handle_action(int fd, uint32_t handle, uint32_t tag)
{
    uint32_t msg[7] = {
        0u, 0u,
        tag, 4u, 4u,
        handle,
        0u
    };
    if (property_call(fd, msg, 7u) != 0 || (msg[4] & 0x80000000u) == 0u) {
        return UINT32_MAX;
    }
    return msg[5];
}

uint32_t mem_free(int fd, uint32_t handle)
{
    return mem_handle_action(fd, handle, MBOX_TAG_FREE);
}

uint32_t mem_lock(int fd, uint32_t handle)
{
    return mem_handle_action(fd, handle, MBOX_TAG_LOCK);
}

uint32_t mem_unlock(int fd, uint32_t handle)
{
    return mem_handle_action(fd, handle, MBOX_TAG_UNLOCK);
}
