/*
 * BES internal CODEC simulated microphone RX FIFO + DMA request source
 *
 * This code is licensed under the GPL version 2 or later.
 */
#ifndef HW_MISC_BES_CODEC_H
#define HW_MISC_BES_CODEC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_BES_CODEC "bes.codec"
OBJECT_DECLARE_SIMPLE_TYPE(BesCodecState, BES_CODEC)

#define BES_CODEC_MMIO_SIZE 0x1000
#define BES_CODEC_FIFO_CAP  2048

typedef struct BesCodecState {
    SysBusDevice parent_obj;
    MemoryRegion iomem;
    qemu_irq dma_rx_req;
    QEMUTimer *rx_timer;

    uint32_t regs[BES_CODEC_MMIO_SIZE / 4];
    uint16_t rx_fifo[BES_CODEC_FIFO_CAP];
    uint32_t fifo_head;
    uint32_t fifo_tail;
    uint32_t fifo_count;
    uint16_t sample_seq;
    bool rx_enabled;
} BesCodecState;

#endif
