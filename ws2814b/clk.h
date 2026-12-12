#ifndef __CLK_H__
#define __CLK_H__

#include <stdint.h>

typedef struct cm_clk_t {
    uint32_t ctl;
    uint32_t div;
} __attribute__((packed, aligned(4))) cm_clk_t;

#define CM_CLK_CTL_PASSWD  0x5a000000u
#define CM_CLK_CTL_BUSY    (1u << 7)
#define CM_CLK_CTL_KILL    (1u << 5)
#define CM_CLK_CTL_ENAB    (1u << 4)
#define CM_CLK_CTL_SRC_OSC 1u
#define CM_CLK_DIV_PASSWD  0x5a000000u
#define CM_CLK_DIV_DIVI(v) (((uint32_t)(v) & 0xfffu) << 12)
#define CM_PWM_OFFSET      0x001010a0u

#endif
