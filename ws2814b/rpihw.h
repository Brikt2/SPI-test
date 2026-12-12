#ifndef __RPIHW_H__
#define __RPIHW_H__

#include <stdint.h>

typedef struct rpi_hw_t {
    uint32_t type;
    uint32_t hwver;
    uint32_t periph_base;
    uint32_t videocore_base;
    const char *desc;
} rpi_hw_t;

#define RPI_HWVER_TYPE_UNKNOWN 0u
#define RPI_HWVER_TYPE_PI1     1u
#define RPI_HWVER_TYPE_PI2     2u
#define RPI_HWVER_TYPE_PI4     3u

const rpi_hw_t *rpi_hw_detect(void);

#endif
