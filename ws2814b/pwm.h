#ifndef __PWM_H__
#define __PWM_H__

#include <stdint.h>

#define RPI_PWM_CHANNELS 2

typedef struct pwm_t {
    uint32_t ctl;
    uint32_t sta;
    uint32_t dmac;
    uint32_t reserved_0x0c;
    uint32_t rng1;
    uint32_t dat1;
    uint32_t fif1;
    uint32_t reserved_0x1c;
    uint32_t rng2;
    uint32_t dat2;
} pwm_t;

#define RPI_PWM_CTL_USEF2   (1u << 13)
#define RPI_PWM_CTL_MODE2   (1u << 9)
#define RPI_PWM_CTL_PWEN2   (1u << 8)
#define RPI_PWM_CTL_CLRF1   (1u << 6)
#define RPI_PWM_CTL_USEF1   (1u << 5)
#define RPI_PWM_CTL_POLA1   (1u << 4)
#define RPI_PWM_CTL_MODE1   (1u << 1)
#define RPI_PWM_CTL_PWEN1   (1u << 0)

#define RPI_PWM_STA_BERR    (1u << 8)
#define RPI_PWM_STA_RERR1   (1u << 3)
#define RPI_PWM_STA_WERR1   (1u << 2)
#define RPI_PWM_STA_EMPT1   (1u << 1)

#define RPI_PWM_DMAC_ENAB       (1u << 31)
#define RPI_PWM_DMAC_PANIC(v)   (((uint32_t)(v) & 0xffu) << 8)
#define RPI_PWM_DMAC_DREQ(v)    ((uint32_t)(v) & 0xffu)

#define PWM_OFFSET      0x0020c000u
#define PWM_PERIPH_PHYS 0x7e20c000u

#endif
