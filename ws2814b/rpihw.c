#include "rpihw.h"

#include <stdio.h>
#include <string.h>

/* The Zero 2 W (revision 0x902120) uses the BCM2837 peripheral map. */
static const rpi_hw_t zero2w = {
    .type = RPI_HWVER_TYPE_PI2,
    .hwver = 0x00902120u,
    .periph_base = 0x3f000000u,
    .videocore_base = 0xc0000000u,
    .desc = "Raspberry Pi Zero 2 W"
};

const rpi_hw_t *rpi_hw_detect(void)
{
    char model[128] = {0};
    FILE *fp = fopen("/proc/device-tree/model", "rb");
    size_t n;

    if (!fp) {
        return NULL;
    }
    n = fread(model, 1, sizeof(model) - 1u, fp);
    (void)fclose(fp);
    if (n == 0u) {
        return NULL;
    }
    model[n] = '\0';

    if (strstr(model, "Raspberry Pi Zero 2 W") != NULL ||
        strstr(model, "Pi Zero 2 W") != NULL) {
        return &zero2w;
    }
    return NULL;
}
