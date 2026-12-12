#include "ws2811_codec.h"

uint32_t ws2811_encode_byte(uint8_t value)
{
    uint32_t encoded = 0u;
    int bit;

    for (bit = 7; bit >= 0; --bit) {
        const uint32_t symbol = ((value >> bit) & 1u) ? 0xcu : 0x8u;
        encoded = (encoded << 4) | symbol;
    }
    return encoded;
}

void ws2811_encode_rgbw(uint8_t red, uint8_t green, uint8_t blue,
                        uint8_t white, uint32_t output_words[4])
{
    if (output_words == 0) {
        return;
    }
    output_words[0] = ws2811_encode_byte(red);
    output_words[1] = ws2811_encode_byte(green);
    output_words[2] = ws2811_encode_byte(blue);
    output_words[3] = ws2811_encode_byte(white);
}
