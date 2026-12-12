/*
 * BES internal CODEC simulated microphone RX FIFO + DMA request source
 *
 * Emulates the CODEC MMIO window (@0x40300000 on best1503) with a deterministic
 * 16 kHz mono PCM16 sample stream pushed into the RX FIFO (@+0x01C) whenever
 * ADC (+0x080 bit 0) and RX DMA (+0x0BC bit 0) are enabled. Asserts the
 * dma-rx-req line to BES DMA0 request line 0 while samples are available.
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "qemu/timer.h"
#include "hw/misc/bes_codec.h"

#define CODEC_REG_CTRL      0x000
#define CODEC_REG_RX_FIFO   0x01C
#define CODEC_REG_ADC_EN    0x080

#define CODEC_TICK_NS       (10 * SCALE_MS)
#define CODEC_TICK_SAMPLES  160 /* 16 kHz * 10 ms = 160 PCM16 samples */

static void bes_codec_push_sample(BesCodecState *s, uint16_t sample)
{
    if (s->fifo_count >= BES_CODEC_FIFO_CAP) {
        return;
    }
    s->rx_fifo[s->fifo_tail] = sample;
    s->fifo_tail = (s->fifo_tail + 1) % BES_CODEC_FIFO_CAP;
    s->fifo_count++;
}

static uint16_t bes_codec_pop_sample(BesCodecState *s)
{
    uint16_t v = 0;
    if (s->fifo_count > 0) {
        v = s->rx_fifo[s->fifo_head];
        s->fifo_head = (s->fifo_head + 1) % BES_CODEC_FIFO_CAP;
        s->fifo_count--;
    }
    return v;
}

static void bes_codec_rx_tick(void *opaque)
{
    BesCodecState *s = BES_CODEC(opaque);
    int i;

    if (!s->rx_enabled) {
        return;
    }
    for (i = 0; i < CODEC_TICK_SAMPLES; i++) {
        bes_codec_push_sample(s, s->sample_seq++);
    }
    if (s->fifo_count > 0) {
        qemu_set_irq(s->dma_rx_req, 1);
    }
    if (s->rx_enabled) {
        timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CODEC_TICK_NS);
    }
}

static void bes_codec_update_rx(BesCodecState *s)
{
    bool en = (s->regs[CODEC_REG_CTRL / 4] & 0x4u) &&
              (s->regs[CODEC_REG_ADC_EN / 4] & 0x1Eu);

    if (en && !s->rx_enabled) {
        s->rx_enabled = true;
        s->fifo_head = 0;
        s->fifo_tail = 0;
        s->fifo_count = 0;
        s->sample_seq = 0;
        timer_mod(s->rx_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CODEC_TICK_NS);
    } else if (!en && s->rx_enabled) {
        s->rx_enabled = false;
        timer_del(s->rx_timer);
        s->fifo_count = 0;
        qemu_set_irq(s->dma_rx_req, 0);
    }
}

static uint64_t bes_codec_read(void *opaque, hwaddr offset, unsigned size)
{
    BesCodecState *s = BES_CODEC(opaque);

    if (offset == CODEC_REG_RX_FIFO) {
        uint16_t sample = bes_codec_pop_sample(s);
        if (s->fifo_count == 0) {
            qemu_set_irq(s->dma_rx_req, 0);
        }
        return sample;
    }
    if (offset + 4 <= BES_CODEC_MMIO_SIZE) {
        return s->regs[offset >> 2];
    }
    return 0;
}

static void bes_codec_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    BesCodecState *s = BES_CODEC(opaque);

    if (offset + 4 <= BES_CODEC_MMIO_SIZE) {
        s->regs[offset >> 2] = (uint32_t)value;
    }
    if (offset == CODEC_REG_CTRL || offset == CODEC_REG_ADC_EN) {
        bes_codec_update_rx(s);
    }
}

static const MemoryRegionOps bes_codec_ops = {
    .read = bes_codec_read,
    .write = bes_codec_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 2,
    .impl.max_access_size = 4,
};

static void bes_codec_reset(DeviceState *dev)
{
    BesCodecState *s = BES_CODEC(dev);

    s->rx_enabled = false;
    if (s->rx_timer) {
        timer_del(s->rx_timer);
    }
    memset(s->regs, 0, sizeof(s->regs));
    s->fifo_head = 0;
    s->fifo_tail = 0;
    s->fifo_count = 0;
    s->sample_seq = 0;
    qemu_set_irq(s->dma_rx_req, 0);
}

static void bes_codec_realize(DeviceState *dev, Error **errp)
{
    BesCodecState *s = BES_CODEC(dev);

    s->rx_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bes_codec_rx_tick, s);
}

static void bes_codec_init(Object *obj)
{
    BesCodecState *s = BES_CODEC(obj);

    memory_region_init_io(&s->iomem, obj, &bes_codec_ops, s, TYPE_BES_CODEC,
                          BES_CODEC_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    qdev_init_gpio_out_named(DEVICE(obj), &s->dma_rx_req, "dma-rx-req", 1);
}

static void bes_codec_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = bes_codec_realize;
    device_class_set_legacy_reset(dc, bes_codec_reset);
}

static const TypeInfo bes_codec_info = {
    .name = TYPE_BES_CODEC,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(BesCodecState),
    .instance_init = bes_codec_init,
    .class_init = bes_codec_class_init,
};

static void bes_codec_register_types(void)
{
    type_register_static(&bes_codec_info);
}

type_init(bes_codec_register_types)
