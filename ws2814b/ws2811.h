
#ifndef __WS2811_H__
#define __WS2811_H__

#include <stdint.h>
#include "rpihw.h"
#include "pwm.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WS2811_TARGET_FREQ       800000u
#define WS2814B_SYMBOLS_PER_BIT  4u
#define WS2814B_RESET_US         300u
#define WS2814B_STRIP_RGBW       0x18100800

/* Compatibility names retained from rpi_ws281x. */
#define SK6812_STRIP_RGBW        0x18100800
#define SK6812_STRIP_RBGW        0x18100008
#define SK6812_STRIP_GRBW        0x18081000
#define SK6812_STRIP_GBRW        0x18080010
#define SK6812_STRIP_BRGW        0x18001008
#define SK6812_STRIP_BGRW        0x18000810
#define SK6812_SHIFT_WMASK       0xf0000000

#define WS2811_STRIP_RGB         0x00100800
#define WS2811_STRIP_RBG         0x00100008
#define WS2811_STRIP_GRB         0x00081000
#define WS2811_STRIP_GBR         0x00080010
#define WS2811_STRIP_BRG         0x00001008
#define WS2811_STRIP_BGR         0x00000810
#define WS2812_STRIP             WS2811_STRIP_GRB
#define SK6812_STRIP             WS2811_STRIP_GRB
#define SK6812W_STRIP            SK6812_STRIP_GRBW

struct ws2811_device;
typedef uint32_t ws2811_led_t; /* 0xWWRRGGBB */

typedef struct ws2811_channel_t {
    int gpionum;
    int invert;
    int count;
    int strip_type;
    ws2811_led_t *leds;
    uint8_t brightness; /* 0..255, like upstream rpi_ws281x */
    uint8_t wshift;
    uint8_t rshift;
    uint8_t gshift;
    uint8_t bshift;
    uint8_t *gamma;
} ws2811_channel_t;

typedef struct ws2811_t {
    uint64_t render_wait_time;
    uint32_t reset_us;
    uint8_t symbols_per_bit;
    uint32_t t0h_ns;
    uint32_t t0l_ns;
    uint32_t t1h_ns;
    uint32_t t1l_ns;
    struct ws2811_device *device;
    const rpi_hw_t *rpi_hw;
    uint32_t freq;
    int dmanum;
    ws2811_channel_t channel[RPI_PWM_CHANNELS];
} ws2811_t;

#define WS2811_RETURN_STATES(X) \
    X(0,   WS2811_SUCCESS,                "Success"), \
    X(-1,  WS2811_ERROR_GENERIC,          "Generic failure"), \
    X(-2,  WS2811_ERROR_OUT_OF_MEMORY,    "Out of memory"), \
    X(-3,  WS2811_ERROR_HW_NOT_SUPPORTED, "Hardware revision is not supported"), \
    X(-4,  WS2811_ERROR_MEM_LOCK,         "Memory lock failed"), \
    X(-5,  WS2811_ERROR_MMAP,             "mmap() failed"), \
    X(-6,  WS2811_ERROR_MAP_REGISTERS,    "Unable to map registers into userspace"), \
    X(-7,  WS2811_ERROR_GPIO_INIT,        "Unable to initialize GPIO"), \
    X(-8,  WS2811_ERROR_PWM_SETUP,        "Unable to initialize PWM"), \
    X(-9,  WS2811_ERROR_MAILBOX_DEVICE,   "Failed to open mailbox device"), \
    X(-10, WS2811_ERROR_DMA,              "DMA error"), \
    X(-11, WS2811_ERROR_ILLEGAL_GPIO,     "Selected GPIO not possible"), \
    X(-12, WS2811_ERROR_PCM_SETUP,        "PCM mode is not supported"), \
    X(-13, WS2811_ERROR_SPI_SETUP,        "SPI mode is not supported"), \
    X(-14, WS2811_ERROR_SPI_TRANSFER,     "SPI mode is not supported")

#define WS2811_RETURN_STATES_ENUM(state, name, str) name = state
#define WS2811_RETURN_STATES_STRING(state, name, str) str

typedef enum {
    WS2811_RETURN_STATES(WS2811_RETURN_STATES_ENUM),
    WS2811_RETURN_STATE_COUNT
} ws2811_return_t;

ws2811_return_t ws2811_init(ws2811_t *ws2811);
void ws2811_fini(ws2811_t *ws2811);
ws2811_return_t ws2811_render(ws2811_t *ws2811);
ws2811_return_t ws2811_wait(ws2811_t *ws2811);
const char *ws2811_get_return_t_str(const ws2811_return_t state);
void ws2811_set_custom_gamma_factor(ws2811_t *ws2811, double gamma_factor);

#ifdef __cplusplus
}
#endif
#endif /* __WS2811_H__ */
