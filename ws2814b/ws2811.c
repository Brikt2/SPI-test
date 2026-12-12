#define _DEFAULT_SOURCE

#include "ws2811.h"
#include "ws2811_codec.h"
#include "mailbox.h"
#include "clk.h"
#include "gpio.h"
#include "dma.h"

#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>

/* Fixed hardware/protocol target for this repository. */
#define WS2814B_GPIO                 18u
#define WS2814B_GPIO_FSEL_ALT5       2u /* FSEL encoding 010; PWM0 on GPIO18 */
#define WS2814B_DMA_CHANNEL          10
#define WS2814B_PERIPH_BASE          0x3f000000u
#define WS2814B_VC_BUS_ALIAS         0xc0000000u
#define WS2814B_OSC_HZ               19200000u
#define WS2814B_DMA_TIMEOUT_US       1000000ULL
#define WS2814B_CLOCK_TIMEOUT_US     100000ULL
#define WS2814B_RESET_MIN_US         280u
#define WS2814B_DEFAULT_RESET_US     300u
#define WS2814B_SYMBOLS              4u
#define WS2814B_DEFAULT_T0H_NS       300u
#define WS2814B_DEFAULT_T0L_NS       950u
#define WS2814B_DEFAULT_T1H_NS       650u
#define WS2814B_DEFAULT_T1L_NS       600u
#define WS2814B_PWM_DREQ_PERMAP      5u
#define WS2814B_MBOX_MEM_FLAGS       0x4u /* VideoCore L1-nonallocating memory */
#define WS2814B_MEM_PAGE_SIZE        4096u
#define WS2814B_DMA_MAX_XFER_BYTES   0xffffu
#define WS2814B_DMA_FIFO_BUS         (PWM_PERIPH_PHYS + (uint32_t)offsetof(pwm_t, fif1))
#define WS2814B_GPIO_MAP_SIZE        0x100u

#define BUS_TO_PHYS(address) ((address) & ~0xc0000000u)

_Static_assert(sizeof(dma_cb_t) == 32u, "DMA control block must be 32 bytes");
_Static_assert(offsetof(dma_t, conblk_ad) == 4u, "DMA CONBLK_AD offset mismatch");
_Static_assert(offsetof(dma_t, debug) == 32u, "DMA DEBUG offset mismatch");
_Static_assert(offsetof(pwm_t, rng1) == 16u, "PWM RNG1 offset mismatch");
_Static_assert(offsetof(pwm_t, fif1) == 24u, "PWM FIFO offset mismatch");
_Static_assert(offsetof(pwm_t, rng2) == 32u, "PWM RNG2 offset mismatch");
_Static_assert(sizeof(cm_clk_t) == 8u, "clock manager register layout mismatch");
_Static_assert(offsetof(gpio_t, fsel[1]) == 4u, "GPIO FSEL1 offset mismatch");

typedef struct mapped_region {
    void *map_base;
    size_t map_length;
    volatile void *view;
} mapped_region_t;

typedef struct videocore_memory {
    int mailbox_fd;
    uint32_t handle;
    uint32_t bus_address;
    uint32_t allocation_size;
    int is_locked;
    mapped_region_t mapping;
} videocore_memory_t;

struct ws2811_device {
    volatile dma_t *dma;
    volatile pwm_t *pwm;
    volatile gpio_t *gpio;
    volatile cm_clk_t *clock;

    mapped_region_t dma_mapping;
    mapped_region_t pwm_mapping;
    mapped_region_t gpio_mapping;
    mapped_region_t clock_mapping;
    videocore_memory_t video_memory;

    volatile dma_cb_t *control_block;
    volatile uint32_t *raw_words;
    uint32_t control_block_bus;
    uint32_t data_words_per_channel;
    uint32_t total_words_per_channel;
    uint32_t dma_byte_count;
    uint32_t t0h_symbols;
    uint32_t t1h_symbols;
    uint32_t sample_rate_hz;

    uint32_t original_gpio18_fsel;
    int gpio18_saved;
    int pwm_clock_running;
    int transfer_pending;
    int buffers_allocated;
};

static uint64_t monotonic_us(void)
{
    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        return 0u;
    }
    return (uint64_t)now.tv_sec * 1000000ULL + (uint64_t)now.tv_nsec / 1000ULL;
}

static void sleep_us(uint64_t microseconds)
{
    while (microseconds != 0u) {
        const useconds_t part = (useconds_t)(microseconds > 1000000ULL
                                                  ? 1000000ULL
                                                  : microseconds);
        if (usleep(part) == 0) {
            microseconds -= part;
        } else if (errno != EINTR) {
            break;
        }
    }
}

static int map_physical(mapped_region_t *region, uint32_t physical,
                        size_t requested_size, const char *memory_device)
{
    long page_size_long;
    uintptr_t aligned_address;
    size_t page_size, offset, map_size;
    int fd;
    void *base;

    if (region == NULL || requested_size == 0u || memory_device == NULL) {
        errno = EINVAL;
        return -1;
    }
    memset(region, 0, sizeof(*region));

    page_size_long = sysconf(_SC_PAGESIZE);
    if (page_size_long <= 0) {
        errno = EINVAL;
        return -1;
    }
    page_size = (size_t)page_size_long;
    aligned_address = (uintptr_t)physical & ~((uintptr_t)page_size - 1u);
    offset = (size_t)((uintptr_t)physical - aligned_address);
    if (requested_size > SIZE_MAX - offset ||
        requested_size + offset > SIZE_MAX - (page_size - 1u)) {
        errno = EOVERFLOW;
        return -1;
    }
    map_size = (requested_size + offset + page_size - 1u) & ~(page_size - 1u);

    fd = open(memory_device, O_RDWR | O_SYNC | O_CLOEXEC);
    if (fd < 0) {
        fprintf(stderr, "WS2814B: cannot open %s: %s\n",
                memory_device, strerror(errno));
        return -1;
    }
    base = mmap(NULL, map_size, PROT_READ | PROT_WRITE, MAP_SHARED,
                fd, (off_t)aligned_address);
    (void)close(fd);
    if (base == MAP_FAILED) {
        fprintf(stderr, "WS2814B: mmap at 0x%08x failed: %s\n",
                physical, strerror(errno));
        return -1;
    }

    region->map_base = base;
    region->map_length = map_size;
    region->view = (volatile uint8_t *)base + offset;
    return 0;
}

static void unmap_physical(mapped_region_t *region)
{
    if (region != NULL && region->map_base != NULL) {
        (void)munmap(region->map_base, region->map_length);
        memset(region, 0, sizeof(*region));
    }
}

static uint32_t pointer_to_bus(const videocore_memory_t *memory,
                               const volatile void *pointer)
{
    const uintptr_t base = (uintptr_t)memory->mapping.view;
    const uintptr_t address = (uintptr_t)pointer;
    const uintptr_t offset = address - base;
    return memory->bus_address + (uint32_t)offset;
}

static int allocate_videocore_memory(ws2811_t *ws2811, uint32_t bytes)
{
    struct ws2811_device *device = ws2811->device;
    videocore_memory_t *memory = &device->video_memory;
    uint32_t physical_address;

    memset(memory, 0, sizeof(*memory));
    memory->mailbox_fd = -1;
    if (bytes > UINT32_MAX - (WS2814B_MEM_PAGE_SIZE - 1u)) {
        return WS2811_ERROR_OUT_OF_MEMORY;
    }
    memory->allocation_size = (bytes + WS2814B_MEM_PAGE_SIZE - 1u) &
                              ~(WS2814B_MEM_PAGE_SIZE - 1u);

    memory->mailbox_fd = mbox_open();
    if (memory->mailbox_fd < 0) {
        return WS2811_ERROR_MAILBOX_DEVICE;
    }
    memory->handle = mem_alloc(memory->mailbox_fd,
                               memory->allocation_size,
                               WS2814B_MEM_PAGE_SIZE,
                               WS2814B_MBOX_MEM_FLAGS);
    if (memory->handle == 0u) {
        fprintf(stderr, "WS2814B: VideoCore memory allocation failed\n");
        return WS2811_ERROR_OUT_OF_MEMORY;
    }

    memory->bus_address = mem_lock(memory->mailbox_fd, memory->handle);
    if (memory->bus_address == 0u || memory->bus_address == UINT32_MAX) {
        fprintf(stderr, "WS2814B: VideoCore memory lock failed\n");
        return WS2811_ERROR_MEM_LOCK;
    }
    memory->is_locked = 1;

    if ((memory->bus_address & WS2814B_VC_BUS_ALIAS) != WS2814B_VC_BUS_ALIAS) {
        fprintf(stderr, "WS2814B: unexpected VideoCore bus address 0x%08x\n",
                memory->bus_address);
        return WS2811_ERROR_MEM_LOCK;
    }
    physical_address = BUS_TO_PHYS(memory->bus_address);
    if (map_physical(&memory->mapping, physical_address,
                     memory->allocation_size, "/dev/mem") != 0) {
        return WS2811_ERROR_MMAP;
    }

    memset((void *)memory->mapping.view, 0, memory->allocation_size);
    device->control_block = (volatile dma_cb_t *)memory->mapping.view;
    device->raw_words = (volatile uint32_t *)
        ((volatile uint8_t *)memory->mapping.view + sizeof(dma_cb_t));
    device->control_block_bus = pointer_to_bus(memory, device->control_block);

    /* The allocation and control-block addresses must satisfy DMA alignment. */
    if ((device->control_block_bus & 0xffu) != 0u ||
        (pointer_to_bus(memory, device->raw_words) & 0x3u) != 0u) {
        fprintf(stderr, "WS2814B: DMA memory alignment check failed\n");
        return WS2811_ERROR_MMAP;
    }
    return WS2811_SUCCESS;
}

static void release_videocore_memory(videocore_memory_t *memory)
{
    if (memory == NULL) {
        return;
    }
    unmap_physical(&memory->mapping);
    if (memory->mailbox_fd >= 0 && memory->handle != 0u) {
        if (memory->is_locked) {
            (void)mem_unlock(memory->mailbox_fd, memory->handle);
        }
        (void)mem_free(memory->mailbox_fd, memory->handle);
    }
    mbox_close(memory->mailbox_fd);
    memset(memory, 0, sizeof(*memory));
    memory->mailbox_fd = -1;
}

static int map_peripheral_registers(ws2811_t *ws2811)
{
    struct ws2811_device *device = ws2811->device;
    const uint32_t base = ws2811->rpi_hw->periph_base;

    if (map_physical(&device->dma_mapping, base + DMA10_OFFSET,
                     sizeof(dma_t), "/dev/mem") != 0) {
        goto fail;
    }
    device->dma = (volatile dma_t *)device->dma_mapping.view;

    if (map_physical(&device->pwm_mapping, base + PWM_OFFSET,
                     sizeof(pwm_t), "/dev/mem") != 0) {
        goto fail;
    }
    device->pwm = (volatile pwm_t *)device->pwm_mapping.view;

    if (map_physical(&device->gpio_mapping, base + GPIO_OFFSET,
                     WS2814B_GPIO_MAP_SIZE, "/dev/mem") != 0) {
        goto fail;
    }
    device->gpio = (volatile gpio_t *)device->gpio_mapping.view;

    if (map_physical(&device->clock_mapping, base + CM_PWM_OFFSET,
                     sizeof(cm_clk_t), "/dev/mem") != 0) {
        goto fail;
    }
    device->clock = (volatile cm_clk_t *)device->clock_mapping.view;
    return WS2811_SUCCESS;

fail:
    unmap_physical(&device->clock_mapping);
    unmap_physical(&device->gpio_mapping);
    unmap_physical(&device->pwm_mapping);
    unmap_physical(&device->dma_mapping);
    device->dma = NULL;
    device->pwm = NULL;
    device->gpio = NULL;
    device->clock = NULL;
    return WS2811_ERROR_MAP_REGISTERS;
}

static void unmap_peripheral_registers(struct ws2811_device *device)
{
    if (device == NULL) {
        return;
    }
    unmap_physical(&device->clock_mapping);
    unmap_physical(&device->gpio_mapping);
    unmap_physical(&device->pwm_mapping);
    unmap_physical(&device->dma_mapping);
    device->dma = NULL;
    device->pwm = NULL;
    device->gpio = NULL;
    device->clock = NULL;
}

static uint32_t ns_to_symbols(uint32_t nanoseconds, uint32_t sample_rate)
{
    const uint64_t numerator = (uint64_t)nanoseconds * sample_rate + 500000000ULL;
    return (uint32_t)(numerator / 1000000000ULL);
}

static int validate_configuration(ws2811_t *ws2811,
                                  uint32_t *words_per_channel,
                                  uint32_t *dma_bytes)
{
    ws2811_channel_t *channel;
    uint64_t data_symbols, reset_symbols, words, bytes;
    uint32_t divider;

    if (ws2811 == NULL || words_per_channel == NULL || dma_bytes == NULL) {
        return WS2811_ERROR_GENERIC;
    }
    if (ws2811->device != NULL) {
        fprintf(stderr, "WS2814B: ws2811_t is already initialized\n");
        return WS2811_ERROR_GENERIC;
    }

    if (ws2811->freq == 0u) ws2811->freq = WS2811_TARGET_FREQ;
    if (ws2811->symbols_per_bit == 0u) ws2811->symbols_per_bit = WS2814B_SYMBOLS;
    if (ws2811->t0h_ns == 0u) ws2811->t0h_ns = WS2814B_DEFAULT_T0H_NS;
    if (ws2811->t0l_ns == 0u) ws2811->t0l_ns = WS2814B_DEFAULT_T0L_NS;
    if (ws2811->t1h_ns == 0u) ws2811->t1h_ns = WS2814B_DEFAULT_T1H_NS;
    if (ws2811->t1l_ns == 0u) ws2811->t1l_ns = WS2814B_DEFAULT_T1L_NS;
    if (ws2811->reset_us == 0u) ws2811->reset_us = WS2814B_DEFAULT_RESET_US;
    if (ws2811->dmanum == 0) ws2811->dmanum = WS2814B_DMA_CHANNEL;

    if (ws2811->freq != WS2811_TARGET_FREQ ||
        ws2811->symbols_per_bit != WS2814B_SYMBOLS ||
        ws2811->dmanum != WS2814B_DMA_CHANNEL) {
        fprintf(stderr, "WS2814B: this build requires 800 kHz, 4 symbols/bit and DMA channel 10\n");
        return WS2811_ERROR_GENERIC;
    }
    if (ws2811->reset_us < WS2814B_RESET_MIN_US) {
        fprintf(stderr, "WS2814B: reset time must be at least %u us\n",
                WS2814B_RESET_MIN_US);
        return WS2811_ERROR_GENERIC;
    }
    if (ws2811->t0h_ns < 220u || ws2811->t0h_ns > 380u ||
        ws2811->t0l_ns < 580u || ws2811->t0l_ns > 1000u ||
        ws2811->t1h_ns < 580u || ws2811->t1h_ns > 1000u ||
        ws2811->t1l_ns < 580u || ws2811->t1l_ns > 1000u) {
        fprintf(stderr, "WS2814B: pulse timing is outside the WS2814B datasheet limits\n");
        return WS2811_ERROR_GENERIC;
    }

    channel = &ws2811->channel[0];
    if (channel->gpionum == 0) channel->gpionum = (int)WS2814B_GPIO;
    if (channel->gpionum != (int)WS2814B_GPIO || channel->count <= 0 || channel->invert) {
        fprintf(stderr, "WS2814B: channel 0 must be non-inverted GPIO18 with count > 0\n");
        return WS2811_ERROR_ILLEGAL_GPIO;
    }
    if (ws2811->channel[1].count != 0 || ws2811->channel[1].leds != NULL ||
        ws2811->channel[1].gamma != NULL || ws2811->channel[1].gpionum != 0) {
        fprintf(stderr, "WS2814B: only one strip on PWM0/GPIO18 is supported\n");
        return WS2811_ERROR_ILLEGAL_GPIO;
    }
    if (channel->leds != NULL || channel->gamma != NULL) {
        fprintf(stderr, "WS2814B: LED and gamma buffers must be NULL before init\n");
        return WS2811_ERROR_GENERIC;
    }
    if (channel->strip_type == 0) channel->strip_type = WS2814B_STRIP_RGBW;

    /* 0xWWRRGGBB input, emitted as R,G,B,W (MSB first). */
    channel->wshift = (uint8_t)((channel->strip_type >> 24) & 0xff);
    channel->rshift = (uint8_t)((channel->strip_type >> 16) & 0xff);
    channel->gshift = (uint8_t)((channel->strip_type >> 8) & 0xff);
    channel->bshift = (uint8_t)(channel->strip_type & 0xff);
    if (channel->wshift != 24u || channel->rshift != 16u ||
        channel->gshift != 8u || channel->bshift != 0u) {
        fprintf(stderr, "WS2814B: WS2814B requires RGBW byte order R,G,B,W\n");
        return WS2811_ERROR_GENERIC;
    }

    if ((uint32_t)channel->count > 0x7fffffffu / 128u) {
        return WS2811_ERROR_GENERIC;
    }
    {
        const uint32_t sample_rate = ws2811->freq * ws2811->symbols_per_bit;
        const uint32_t t0h = ns_to_symbols(ws2811->t0h_ns, sample_rate);
        const uint32_t t0l = ns_to_symbols(ws2811->t0l_ns, sample_rate);
        const uint32_t t1h = ns_to_symbols(ws2811->t1h_ns, sample_rate);
        const uint32_t t1l = ns_to_symbols(ws2811->t1l_ns, sample_rate);

        if (t0h != 1u || t0l != 3u || t1h != 2u || t1l != 2u) {
            fprintf(stderr, "WS2814B: selected times must quantize to 1/3 and 2/2 samples\n");
            return WS2811_ERROR_GENERIC;
        }
        divider = WS2814B_OSC_HZ / sample_rate;
        if (WS2814B_OSC_HZ % sample_rate != 0u || divider < 2u || divider > 4095u) {
            fprintf(stderr, "WS2814B: PWM sample clock cannot be generated exactly\n");
            return WS2811_ERROR_GENERIC;
        }
    }

    data_symbols = (uint64_t)(uint32_t)channel->count * 4ULL * 8ULL * WS2814B_SYMBOLS;
    reset_symbols = ((uint64_t)ws2811->reset_us *
                     (uint64_t)ws2811->freq * WS2814B_SYMBOLS + 999999ULL) / 1000000ULL;
    words = (data_symbols + reset_symbols + 31ULL) / 32ULL;
    bytes = words * 2ULL * sizeof(uint32_t); /* interleaved PWM0/PWM1 FIFO words */
    if (words == 0u || bytes > WS2814B_DMA_MAX_XFER_BYTES ||
        bytes > UINT32_MAX - sizeof(dma_cb_t)) {
        fprintf(stderr, "WS2814B: pixel count/reset duration exceeds DMA transfer limits\n");
        return WS2811_ERROR_GENERIC;
    }

    *words_per_channel = (uint32_t)words;
    *dma_bytes = (uint32_t)bytes;
    return WS2811_SUCCESS;
}

static int wait_for_clock_busy(volatile cm_clk_t *clock, int expect_busy)
{
    const uint64_t start = monotonic_us();
    while (!!(clock->ctl & CM_CLK_CTL_BUSY) != !!expect_busy) {
        if (monotonic_us() - start > WS2814B_CLOCK_TIMEOUT_US) {
            return -1;
        }
        sleep_us(10u);
    }
    return 0;
}

static int stop_pwm_hardware(struct ws2811_device *device)
{
    if (device == NULL || device->pwm == NULL || device->clock == NULL) {
        return 0;
    }
    device->pwm->ctl = 0u;
    device->pwm->dmac = 0u;
    sleep_us(10u);
    device->clock->ctl = CM_CLK_CTL_PASSWD | CM_CLK_CTL_KILL;
    if (wait_for_clock_busy(device->clock, 0) != 0) {
        fprintf(stderr, "WS2814B: PWM clock did not stop\n");
        return -1;
    }
    device->pwm_clock_running = 0;
    return 0;
}

static void prepare_dma_control_block(ws2811_t *ws2811)
{
    struct ws2811_device *device = ws2811->device;

    memset((void *)device->control_block, 0, sizeof(dma_cb_t));
    device->control_block->ti = RPI_DMA_TI_NO_WIDE_BURSTS |
                                RPI_DMA_TI_WAIT_RESP |
                                RPI_DMA_TI_DEST_DREQ |
                                RPI_DMA_TI_PERMAP(WS2814B_PWM_DREQ_PERMAP) |
                                RPI_DMA_TI_SRC_INC;
    device->control_block->source_ad = pointer_to_bus(&device->video_memory,
                                                       device->raw_words);
    device->control_block->dest_ad = WS2814B_DMA_FIFO_BUS;
    device->control_block->txfr_len = device->dma_byte_count;
    device->control_block->stride = 0u;
    device->control_block->nextconbk = 0u;
}

static int setup_pwm_hardware(ws2811_t *ws2811)
{
    struct ws2811_device *device = ws2811->device;
    const uint32_t divider = WS2814B_OSC_HZ / device->sample_rate_hz;
    const uint32_t pwm_control = RPI_PWM_CTL_USEF1 | RPI_PWM_CTL_MODE1 |
                                 RPI_PWM_CTL_USEF2 | RPI_PWM_CTL_MODE2;

    if (stop_pwm_hardware(device) != 0) {
        return -1;
    }

    device->clock->div = CM_CLK_DIV_PASSWD | CM_CLK_DIV_DIVI(divider);
    device->clock->ctl = CM_CLK_CTL_PASSWD | CM_CLK_CTL_SRC_OSC;
    device->clock->ctl = CM_CLK_CTL_PASSWD | CM_CLK_CTL_SRC_OSC | CM_CLK_CTL_ENAB;
    sleep_us(10u);
    if (wait_for_clock_busy(device->clock, 1) != 0) {
        fprintf(stderr, "WS2814B: PWM clock did not start\n");
        return -1;
    }
    device->pwm_clock_running = 1;

    device->pwm->ctl = 0u;
    device->pwm->dmac = 0u;
    sleep_us(10u);
    device->pwm->rng1 = 32u;
    device->pwm->rng2 = 32u;
    sleep_us(10u);
    device->pwm->ctl = RPI_PWM_CTL_CLRF1;
    sleep_us(10u);
    device->pwm->sta = RPI_PWM_STA_BERR | RPI_PWM_STA_RERR1 | RPI_PWM_STA_WERR1;
    device->pwm->dmac = RPI_PWM_DMAC_ENAB |
                        RPI_PWM_DMAC_PANIC(7u) |
                        RPI_PWM_DMAC_DREQ(3u);

    /* PWM FIFO feeds the two serializers in alternating 32-bit words. */
    device->pwm->ctl = pwm_control;
    sleep_us(10u);
    device->pwm->ctl = pwm_control | RPI_PWM_CTL_PWEN1 | RPI_PWM_CTL_PWEN2;

    device->dma->cs = RPI_DMA_CS_RESET;
    sleep_us(10u);
    device->dma->cs = RPI_DMA_CS_INT | RPI_DMA_CS_END;
    device->dma->debug = 7u;
    prepare_dma_control_block(ws2811);
    __sync_synchronize();
    return 0;
}

static int configure_gpio18(struct ws2811_device *device)
{
    const uint32_t register_index = WS2814B_GPIO / 10u;
    const uint32_t shift = (WS2814B_GPIO % 10u) * 3u;
    const uint32_t mask = 7u << shift;

    if (device == NULL || device->gpio == NULL) {
        return -1;
    }
    device->original_gpio18_fsel = device->gpio->fsel[register_index];
    device->gpio18_saved = 1;
    device->gpio->fsel[register_index] =
        (device->original_gpio18_fsel & ~mask) | (WS2814B_GPIO_FSEL_ALT5 << shift);
    __sync_synchronize();
    return 0;
}

static void restore_gpio18(struct ws2811_device *device)
{
    const uint32_t register_index = WS2814B_GPIO / 10u;
    const uint32_t shift = (WS2814B_GPIO % 10u) * 3u;
    const uint32_t mask = 7u << shift;

    if (device != NULL && device->gpio != NULL && device->gpio18_saved) {
        volatile uint32_t *fsel = &device->gpio->fsel[register_index];
        *fsel = (*fsel & ~mask) | (device->original_gpio18_fsel & mask);
        __sync_synchronize();
        device->gpio18_saved = 0;
    }
}

static void abort_dma(struct ws2811_device *device)
{
    if (device == NULL) {
        return;
    }
    if (device->dma != NULL) {
        device->dma->cs = RPI_DMA_CS_ABORT;
        for (unsigned i = 0; i < 100u; ++i) {
            if ((device->dma->cs & RPI_DMA_CS_ACTIVE) == 0u) {
                break;
            }
            sleep_us(10u);
        }
        device->dma->cs = RPI_DMA_CS_RESET;
        sleep_us(10u);
    }
    if (device->pwm != NULL) {
        device->pwm->ctl |= RPI_PWM_CTL_CLRF1;
        device->pwm->sta = RPI_PWM_STA_BERR | RPI_PWM_STA_RERR1 | RPI_PWM_STA_WERR1;
    }
    device->transfer_pending = 0;
    __sync_synchronize();
}

static void cleanup_device(ws2811_t *ws2811)
{
    struct ws2811_device *device;

    if (ws2811 == NULL || ws2811->device == NULL) {
        return;
    }
    device = ws2811->device;
    abort_dma(device);
    (void)stop_pwm_hardware(device);
    restore_gpio18(device);

    if (device->buffers_allocated) {
        free(ws2811->channel[0].leds);
        free(ws2811->channel[0].gamma);
        ws2811->channel[0].leds = NULL;
        ws2811->channel[0].gamma = NULL;
        device->buffers_allocated = 0;
    }
    unmap_peripheral_registers(device);
    release_videocore_memory(&device->video_memory);
    free(device);
    ws2811->device = NULL;
}

ws2811_return_t ws2811_init(ws2811_t *ws2811)
{
    struct ws2811_device *device;
    ws2811_channel_t *channel;
    uint32_t words_per_channel = 0u;
    uint32_t dma_bytes = 0u;
    int status;

    status = validate_configuration(ws2811, &words_per_channel, &dma_bytes);
    if (status != WS2811_SUCCESS) {
        return (ws2811_return_t)status;
    }

    ws2811->rpi_hw = rpi_hw_detect();
    if (ws2811->rpi_hw == NULL ||
        ws2811->rpi_hw->periph_base != WS2814B_PERIPH_BASE ||
        ws2811->rpi_hw->videocore_base != WS2814B_VC_BUS_ALIAS) {
        fprintf(stderr, "WS2814B: hardware is not a recognized Raspberry Pi Zero 2 W\n");
        return WS2811_ERROR_HW_NOT_SUPPORTED;
    }

    device = calloc(1u, sizeof(*device));
    if (device == NULL) {
        return WS2811_ERROR_OUT_OF_MEMORY;
    }
    device->video_memory.mailbox_fd = -1;
    ws2811->device = device;
    device->total_words_per_channel = words_per_channel;
    device->dma_byte_count = dma_bytes;
    device->sample_rate_hz = ws2811->freq * ws2811->symbols_per_bit;
    device->t0h_symbols = ns_to_symbols(ws2811->t0h_ns, device->sample_rate_hz);
    device->t1h_symbols = ns_to_symbols(ws2811->t1h_ns, device->sample_rate_hz);
    device->data_words_per_channel = (uint32_t)ws2811->channel[0].count * 4u;

    channel = &ws2811->channel[0];
    device->buffers_allocated = 1;
    channel->leds = calloc((size_t)channel->count, sizeof(*channel->leds));
    channel->gamma = malloc(256u);
    if (channel->leds == NULL || channel->gamma == NULL) {
        cleanup_device(ws2811);
        return WS2811_ERROR_OUT_OF_MEMORY;
    }
    for (unsigned i = 0; i < 256u; ++i) {
        channel->gamma[i] = (uint8_t)i;
    }

    status = allocate_videocore_memory(ws2811,
                                       (uint32_t)sizeof(dma_cb_t) + dma_bytes);
    if (status != WS2811_SUCCESS) {
        cleanup_device(ws2811);
        return (ws2811_return_t)status;
    }
    memset((void *)device->raw_words, 0, dma_bytes);

    status = map_peripheral_registers(ws2811);
    if (status != WS2811_SUCCESS) {
        cleanup_device(ws2811);
        return (ws2811_return_t)status;
    }
    if (configure_gpio18(device) != 0) {
        cleanup_device(ws2811);
        return WS2811_ERROR_GPIO_INIT;
    }
    if (setup_pwm_hardware(ws2811) != 0) {
        cleanup_device(ws2811);
        return WS2811_ERROR_PWM_SETUP;
    }

    ws2811->render_wait_time = 0u;
    fprintf(stderr,
            "WS2814B driver ready: %s, GPIO18/PWM0, DMA10, %d RGBW pixels, "
            "%u Hz, %u samples/bit, reset %u us\n",
            ws2811->rpi_hw->desc, channel->count, ws2811->freq,
            ws2811->symbols_per_bit, ws2811->reset_us);
    return WS2811_SUCCESS;
}

ws2811_return_t ws2811_wait(ws2811_t *ws2811)
{
    struct ws2811_device *device;
    uint64_t start;
    uint32_t dma_status;

    if (ws2811 == NULL || ws2811->device == NULL) {
        return WS2811_ERROR_GENERIC;
    }
    device = ws2811->device;
    if (!device->transfer_pending) {
        return WS2811_SUCCESS;
    }
    if (device->dma == NULL || device->pwm == NULL) {
        return WS2811_ERROR_DMA;
    }

    start = monotonic_us();
    do {
        dma_status = device->dma->cs;
        if ((dma_status & RPI_DMA_CS_ERROR) != 0u) {
            fprintf(stderr, "WS2814B: DMA error, CS=0x%08x DEBUG=0x%08x\n",
                    dma_status, device->dma->debug);
            abort_dma(device);
            return WS2811_ERROR_DMA;
        }
        if ((dma_status & RPI_DMA_CS_ACTIVE) == 0u) {
            break;
        }
        if (monotonic_us() - start > WS2814B_DMA_TIMEOUT_US) {
            fprintf(stderr, "WS2814B: DMA timed out, CS=0x%08x\n", dma_status);
            abort_dma(device);
            return WS2811_ERROR_DMA;
        }
        sleep_us(20u);
    } while (1);

    if ((dma_status & RPI_DMA_CS_END) == 0u) {
        fprintf(stderr, "WS2814B: DMA stopped without END status, CS=0x%08x\n",
                dma_status);
        abort_dma(device);
        return WS2811_ERROR_DMA;
    }

    /* DMA END only means all words were written to FIFO. Wait until the
       serializer has drained it, then allow one final 32-bit word period. */
    while ((device->pwm->sta & RPI_PWM_STA_EMPT1) == 0u) {
        const uint32_t pwm_status = device->pwm->sta;
        if ((pwm_status & (RPI_PWM_STA_BERR | RPI_PWM_STA_RERR1 | RPI_PWM_STA_WERR1)) != 0u) {
            fprintf(stderr, "WS2814B: PWM FIFO error, STA=0x%08x\n", pwm_status);
            abort_dma(device);
            return WS2811_ERROR_DMA;
        }
        if (monotonic_us() - start > WS2814B_DMA_TIMEOUT_US) {
            fprintf(stderr, "WS2814B: PWM FIFO did not empty, STA=0x%08x\n", pwm_status);
            abort_dma(device);
            return WS2811_ERROR_DMA;
        }
        sleep_us(10u);
    }
    sleep_us((32000000ULL + device->sample_rate_hz - 1u) /
             device->sample_rate_hz + 2u);
    device->transfer_pending = 0;
    return WS2811_SUCCESS;
}

static uint8_t prepare_component(const ws2811_channel_t *channel,
                                 ws2811_led_t pixel, uint8_t shift)
{
    const uint32_t brightness_scale = (uint32_t)channel->brightness + 1u;
    const uint8_t component = (uint8_t)((pixel >> shift) & 0xffu);
    const uint8_t scaled = (uint8_t)(((uint32_t)component * brightness_scale) >> 8);
    return channel->gamma != NULL ? channel->gamma[scaled] : scaled;
}

ws2811_return_t ws2811_render(ws2811_t *ws2811)
{
    struct ws2811_device *device;
    ws2811_channel_t *channel;
    uint32_t word_index = 0u;
    uint32_t pixels;

    if (ws2811 == NULL || ws2811->device == NULL) {
        return WS2811_ERROR_GENERIC;
    }
    device = ws2811->device;
    channel = &ws2811->channel[0];
    if (channel->leds == NULL || device->raw_words == NULL ||
        device->dma == NULL || device->pwm == NULL) {
        return WS2811_ERROR_GENERIC;
    }
    if (ws2811_wait(ws2811) != WS2811_SUCCESS) {
        return WS2811_ERROR_DMA;
    }

    memset((void *)device->raw_words, 0, device->dma_byte_count);
    pixels = (uint32_t)channel->count;
    for (uint32_t pixel_index = 0u; pixel_index < pixels; ++pixel_index) {
        const ws2811_led_t pixel = channel->leds[pixel_index];
        const uint8_t red = prepare_component(channel, pixel, channel->rshift);
        const uint8_t green = prepare_component(channel, pixel, channel->gshift);
        const uint8_t blue = prepare_component(channel, pixel, channel->bshift);
        const uint8_t white = prepare_component(channel, pixel, channel->wshift);
        uint32_t encoded[4];

        ws2811_encode_rgbw(red, green, blue, white, encoded);
        for (unsigned component = 0u; component < 4u; ++component) {
            if (word_index >= device->data_words_per_channel) {
                fprintf(stderr, "WS2814B: internal encoded-data length overflow\n");
                return WS2811_ERROR_GENERIC;
            }
            device->raw_words[word_index * 2u] = encoded[component];
            /* raw_words[2*n+1] is kept zero for PWM1; this stream is not
               routed to a pin but is required by the shared PWM FIFO. */
            ++word_index;
        }
    }
    if (word_index != device->data_words_per_channel) {
        return WS2811_ERROR_GENERIC;
    }

    __sync_synchronize();
    device->dma->cs = RPI_DMA_CS_RESET;
    sleep_us(10u);
    device->dma->cs = RPI_DMA_CS_INT | RPI_DMA_CS_END;
    device->dma->debug = 7u;
    device->pwm->ctl |= RPI_PWM_CTL_CLRF1;
    device->pwm->sta = RPI_PWM_STA_BERR | RPI_PWM_STA_RERR1 | RPI_PWM_STA_WERR1;
    __sync_synchronize();

    device->dma->conblk_ad = device->control_block_bus;
    device->dma->cs = RPI_DMA_CS_WAIT_OUTSTANDING |
                      RPI_DMA_CS_PANIC_PRIORITY(15u) |
                      RPI_DMA_CS_PRIORITY(15u) |
                      RPI_DMA_CS_ACTIVE;
    __sync_synchronize();

    /* Do not report a successful start if hardware has neither started nor
       completed the transfer within the short startup window. */
    {
        const uint64_t start = monotonic_us();
        uint32_t cs;
        do {
            cs = device->dma->cs;
            if ((cs & RPI_DMA_CS_ERROR) != 0u) {
                fprintf(stderr, "WS2814B: DMA failed to start, CS=0x%08x DEBUG=0x%08x\n",
                        cs, device->dma->debug);
                abort_dma(device);
                return WS2811_ERROR_DMA;
            }
            if ((cs & (RPI_DMA_CS_ACTIVE | RPI_DMA_CS_END)) != 0u) {
                break;
            }
            sleep_us(5u);
        } while (monotonic_us() - start < 2000ULL);
        if ((cs & (RPI_DMA_CS_ACTIVE | RPI_DMA_CS_END)) == 0u) {
            fprintf(stderr, "WS2814B: DMA did not start, CS=0x%08x\n", cs);
            abort_dma(device);
            return WS2811_ERROR_DMA;
        }
    }

    device->transfer_pending = 1;
    ws2811->render_wait_time =
        ((uint64_t)device->total_words_per_channel * 32ULL * 1000000ULL +
         device->sample_rate_hz - 1u) / device->sample_rate_hz + 12ULL;
    return WS2811_SUCCESS;
}

void ws2811_fini(ws2811_t *ws2811)
{
    if (ws2811 == NULL) {
        return;
    }
    if (ws2811->device != NULL) {
        if (ws2811_wait(ws2811) != WS2811_SUCCESS) {
            abort_dma(ws2811->device);
        }
        cleanup_device(ws2811);
    }
}

const char *ws2811_get_return_t_str(const ws2811_return_t state)
{
    static const char * const strings[] = {
        WS2811_RETURN_STATES(WS2811_RETURN_STATES_STRING)
    };
    const int index = -(int)state;

    if (index < 0 || index >= (int)(sizeof(strings) / sizeof(strings[0]))) {
        return "Unknown error";
    }
    return strings[index];
}

void ws2811_set_custom_gamma_factor(ws2811_t *ws2811, double gamma_factor)
{
    if (ws2811 == NULL) {
        return;
    }
    for (unsigned channel_index = 0u; channel_index < RPI_PWM_CHANNELS; ++channel_index) {
        uint8_t *gamma = ws2811->channel[channel_index].gamma;
        if (gamma == NULL) {
            continue;
        }
        for (unsigned i = 0u; i < 256u; ++i) {
            double value = gamma_factor > 0.0
                ? pow((double)i / 255.0, gamma_factor) * 255.0
                : (double)i;
            if (value < 0.0) value = 0.0;
            if (value > 255.0) value = 255.0;
            gamma[i] = (uint8_t)(value + 0.5);
        }
    }
}
