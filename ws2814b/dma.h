#ifndef __DMA_H__
#define __DMA_H__

#include <stdint.h>

typedef struct dma_cb_t {
    uint32_t ti;
    uint32_t source_ad;
    uint32_t dest_ad;
    uint32_t txfr_len;
    uint32_t stride;
    uint32_t nextconbk;
    uint32_t reserved[2];
} __attribute__((packed, aligned(4))) dma_cb_t;

typedef struct dma_t {
    uint32_t cs;
    uint32_t conblk_ad;
    uint32_t ti;
    uint32_t source_ad;
    uint32_t dest_ad;
    uint32_t txfr_len;
    uint32_t stride;
    uint32_t nextconbk;
    uint32_t debug;
} __attribute__((packed, aligned(4))) dma_t;

#define DMA10_OFFSET 0x00007a00u

#define RPI_DMA_CS_RESET                 (1u << 31)
#define RPI_DMA_CS_ABORT                 (1u << 30)
#define RPI_DMA_CS_WAIT_OUTSTANDING      (1u << 28)
#define RPI_DMA_CS_PANIC_PRIORITY(v)     (((uint32_t)(v) & 0xfu) << 20)
#define RPI_DMA_CS_PRIORITY(v)           (((uint32_t)(v) & 0xfu) << 16)
#define RPI_DMA_CS_ERROR                 (1u << 8)
#define RPI_DMA_CS_INT                   (1u << 2)
#define RPI_DMA_CS_END                   (1u << 1)
#define RPI_DMA_CS_ACTIVE                (1u << 0)

#define RPI_DMA_TI_NO_WIDE_BURSTS        (1u << 26)
#define RPI_DMA_TI_PERMAP(v)             (((uint32_t)(v) & 0x1fu) << 16)
#define RPI_DMA_TI_SRC_INC               (1u << 8)
#define RPI_DMA_TI_DEST_DREQ             (1u << 6)
#define RPI_DMA_TI_WAIT_RESP             (1u << 3)

#endif
