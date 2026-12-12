#ifndef __WS2811_CODEC_H__
#define __WS2811_CODEC_H__

#include <stdint.h>

/* Four PWM samples per data bit: 0 = 1000, 1 = 1100. */
uint32_t ws2811_encode_byte(uint8_t value);
void ws2811_encode_rgbw(uint8_t red, uint8_t green, uint8_t blue,
                        uint8_t white, uint32_t output_words[4]);

#endif
