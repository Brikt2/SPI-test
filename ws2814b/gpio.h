#ifndef __GPIO_H__
#define __GPIO_H__

#include <stdint.h>

typedef struct gpio_t {
    uint32_t fsel[6];
} gpio_t;

#define GPIO_OFFSET 0x00200000u

#endif
