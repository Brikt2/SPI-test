#ifndef __MAILBOX_H__
#define __MAILBOX_H__

#include <stdint.h>

int mbox_open(void);
void mbox_close(int fd);
uint32_t mem_alloc(int fd, uint32_t size, uint32_t alignment, uint32_t flags);
uint32_t mem_free(int fd, uint32_t handle);
uint32_t mem_lock(int fd, uint32_t handle);
uint32_t mem_unlock(int fd, uint32_t handle);

#endif
