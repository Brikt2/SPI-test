#include "../ws2811_codec.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

int main(void)
{
    uint32_t words[4] = {0u, 0u, 0u, 0u};

    assert(ws2811_encode_byte(0x00u) == 0x88888888u);
    assert(ws2811_encode_byte(0xffu) == 0xccccccccu);
    assert(ws2811_encode_byte(0x80u) == 0xc8888888u);
    assert(ws2811_encode_byte(0x01u) == 0x8888888cu);
    assert(ws2811_encode_byte(0xa5u) == 0xc8c88c8cu);

    ws2811_encode_rgbw(0x12u, 0x34u, 0x56u, 0x78u, words);
    assert(words[0] == ws2811_encode_byte(0x12u));
    assert(words[1] == ws2811_encode_byte(0x34u));
    assert(words[2] == ws2811_encode_byte(0x56u));
    assert(words[3] == ws2811_encode_byte(0x78u));

    puts("WS2814B codec tests passed.");
    return 0;
}
