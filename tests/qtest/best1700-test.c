/*
 * QTests for BES BEST1700 board profiles and display wiring.
 *
 * This code is licensed under the GPL version 2 or later.
 */

#include "qemu/osdep.h"
#include "qobject/qdict.h"
#include "libqtest.h"

#define LCDC_QOM_ID_PATH    "/machine/peripheral/best1700-lcdc"
#define DSI_QOM_ID_PATH     "/machine/peripheral/best1700-dsi"
#define BTHROM_QOM_ID_PATH  "/machine/peripheral/best1700-bthrom"
#define LCDC_QOM_TYPE       "bes.lcdc"
#define DSI_QOM_TYPE        "best1700.dsi"
#define BTHROM_QOM_TYPE     "best1700.bthrom"
#define DSI_BASE            0x401D0000
#define DSI_IRQ             0x10
#define DSI_TX_CTRL         0x14
#define DSI_TX_HDR          0x18
#define DSI_IRQ_RX_DONE     (1u << 19)
#define DSI_IRQ_RX_COUNT    0x1F00u
#define I2C0_BASE           0x40006000
#define I2C3_BASE           0x40076000
#define I2C_TAR             0x04
#define I2C_DATA_CMD        0x10
#define I2C_ENABLE          0x6C
#define I2C_CMD_READ        (1u << 8)
#define I2C_CMD_STOP        (1u << 9)
#define LCDC_BASE           0x401C0000
#define LCDC_SPU_CTRL       0x280
#define LCDC_SPU_CMD        0x284
#define LCDC_FRAME_START    0x224
#define ISPI_BASE           0x4000A000
#define ISPI_CTRL           0x04
#define ISPI_DATA           0x08

static uint32_t qtest_qom_get_uint32(QTestState *qts, const char *path,
                                     const char *property)
{
    QDict *response = qtest_qmp(qts,
        "{ 'execute': 'qom-get', 'arguments': "
        "{ 'path': %s, 'property': %s } }", path, property);

    g_assert_nonnull(response);
    g_assert_true(qdict_haskey(response, "return"));
    uint32_t value = qdict_get_uint(response, "return");

    qobject_unref(response);
    return value;
}

static char *qom_find_child_path(QTestState *qts, const char *child_type)
{
    static const char *const parent_paths[] = {
        "/machine/peripheral",
        "/machine/unattached",
    };
    g_autofree char *expected_type = g_strdup_printf("child<%s>", child_type);
    char *match = NULL;

    for (size_t i = 0; i < G_N_ELEMENTS(parent_paths); i++) {
        QDict *response = qtest_qmp(qts,
            "{ 'execute': 'qom-list', 'arguments': { 'path': %s } }",
            parent_paths[i]);
        QList *properties;
        QListEntry *entry;

        if (!response) {
            continue;
        }
        if (!qdict_haskey(response, "return")) {
            qobject_unref(response);
            continue;
        }
        properties = qobject_to(QList, qdict_get(response, "return"));
        QLIST_FOREACH_ENTRY(properties, entry) {
            QDict *property = qobject_to(QDict, qlist_entry_obj(entry));

            if (g_strcmp0(qdict_get_str(property, "type"), expected_type) == 0) {
                g_assert_null(match);
                match = g_strdup_printf("%s/%s", parent_paths[i],
                                        qdict_get_str(property, "name"));
            }
        }
        qobject_unref(response);
    }

    g_assert_nonnull(match);
    return match;
}

static QTestState *start_best1700(const char *profile)
{
    const char *kernel = g_getenv("Q64GL_TEST_KERNEL");

    if (!kernel || !kernel[0]) {
        g_test_skip("Q64GL_TEST_KERNEL is not set");
        return NULL;
    }
    return qtest_initf("-M miwear,profile=%s -kernel %s", profile, kernel);
}

static void assert_geometry(QTestState *qts, const char *lcdc_path,
                            uint32_t width, uint32_t height,
                            uint32_t x_offset, uint32_t y_offset)
{
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-width"), ==, width);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-height"), ==, height);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-x-offset"), ==, x_offset);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, lcdc_path,
                                          "panel-y-offset"), ==, y_offset);
}

static void assert_zero_panel_id_does_not_answer(QTestState *qts,
                                                  const char *dsi_path)
{
    uint32_t irq;

    g_assert_cmpuint(qtest_qom_get_uint32(qts, dsi_path, "panel-id"),
                     ==, 0);

    /* Follow the firmware's DCS 0x04 read sequence; an unknown ID stays quiet. */
    qtest_writel(qts, DSI_BASE + DSI_IRQ, DSI_IRQ_RX_DONE);
    qtest_writel(qts, DSI_BASE + DSI_TX_HDR, 0x00000337);
    qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, (1u << 16) | 0x0005);
    qtest_writel(qts, DSI_BASE + DSI_TX_HDR, 0x00000406);
    qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, (1u << 16) | 0xE106);

    irq = qtest_readl(qts, DSI_BASE + DSI_IRQ);
    g_assert_cmphex(irq & DSI_IRQ_RX_DONE, ==, 0);
    g_assert_cmphex(irq & DSI_IRQ_RX_COUNT, ==, 0);
}

static uint32_t test_ldl_le(const char *p)
{
    const uint8_t *b = (const uint8_t *)p;

    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
           ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}

static uint32_t expected_bth_rom_rev(void)
{
    const char *kernel = g_getenv("Q64GL_TEST_KERNEL");
    g_autofree char *dir = NULL;
    g_autofree char *sensor = NULL;
    g_autofree char *image = NULL;
    gsize len = 0;
    uint32_t target;

    g_assert_nonnull(kernel);
    dir = g_path_get_dirname(kernel);
    sensor = g_build_filename(dir, "vela_sensor.bin", NULL);
    g_assert_true(g_file_get_contents(sensor, &image, &len, NULL));
    g_assert_cmpuint(len, >=, 0x838);
    g_assert_cmphex(test_ldl_le(image + 0x830), ==, 0xF000F85F);
    target = test_ldl_le(image + 0x834) & ~1u;
    switch (target) {
    case 0x03003044:
        return 1;
    case 0x030031d4:
        return 2;
    case 0x03002fe0:
        return 3;
    default:
        g_assert_cmphex(target, ==, 0x03003044);
        return 0;
    }
}

static void assert_bth_rom_matches_firmware(QTestState *qts)
{
    g_autofree char *path = qom_find_child_path(qts, BTHROM_QOM_TYPE);
    uint32_t expected = expected_bth_rom_rev();

    g_assert_cmpstr(path, ==, BTHROM_QOM_ID_PATH);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, path, "rom-rev"), ==, expected);
    g_assert_cmpuint(qtest_qom_get_uint32(qts, path, "unmapped-veneers"),
                     ==, 0);
}

static void test_q64gl_preview_geometry_wxn_panel(void)
{
    QTestState *qts = start_best1700("q64gl");
    char *lcdc_path;
    char *dsi_path;

    if (!qts) {
        return;
    }

    lcdc_path = qom_find_child_path(qts, LCDC_QOM_TYPE);
    dsi_path = qom_find_child_path(qts, DSI_QOM_TYPE);
    g_assert_cmpstr(lcdc_path, ==, LCDC_QOM_ID_PATH);
    g_assert_cmpstr(dsi_path, ==, DSI_QOM_ID_PATH);
    assert_geometry(qts, lcdc_path, 408, 480, 0, 0);
    assert_bth_rom_matches_firmware(qts);
    /* Q64GL panel probe: panel.ic.RM6D031_WXN reads DA/DB/DC = 54/01/10. */
    g_assert_cmphex(qtest_qom_get_uint32(qts, dsi_path, "panel-id"),
                    ==, 0x100154);
    const uint8_t id[] = { 0x54, 0x01, 0x10 };
    for (unsigned i = 0; i < G_N_ELEMENTS(id); ++i) {
        qtest_writel(qts, DSI_BASE + DSI_IRQ, DSI_IRQ_RX_DONE);
        qtest_writel(qts, DSI_BASE + DSI_TX_HDR, 0x00000137);
        qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, 0x0005E104);
        qtest_writel(qts, DSI_BASE + DSI_TX_HDR, ((0xDA + i) << 8) | 0x06);
        qtest_writel(qts, DSI_BASE + DSI_TX_CTRL, 0x0005E106);
        g_assert_cmphex(qtest_readl(qts, DSI_BASE + DSI_IRQ) & 0xFF, ==, 0);
        g_assert_cmphex(qtest_readl(qts, DSI_BASE + DSI_IRQ) & 0xFF, ==, 0x21);
        g_assert_cmphex(qtest_readl(qts, DSI_BASE + DSI_IRQ) & 0xFF, ==, id[i]);
    }
    g_free(lcdc_path);
    g_free(dsi_path);
    qtest_quit(qts);
}

static void test_q64gl_keys_start_released(void)
{
    QTestState *qts = start_best1700("q64gl");
    char *keys_path;
    QDict *response;

    if (!qts) {
        return;
    }
    keys_path = qom_find_child_path(qts, "gpio-keys");
    response = qtest_qmp(qts,
        "{ 'execute': 'qom-get', 'arguments': { 'path': %s, "
        "'property': 'active-low' } }", keys_path);
    g_assert_true(qdict_haskey(response, "return"));
    /* Q64GL wires only the crown key (PMU GPIO 114, HOME). */
    g_assert_cmpuint(qdict_get_uint(response, "return"), ==, 1);
    qobject_unref(response);
    g_free(keys_path);
    qtest_quit(qts);
}

static void test_q64gl_raydium_firmware_version(void)
{
    QTestState *qts = start_best1700("q64gl");
    uint32_t version = 0;

    if (!qts) {
        return;
    }

    qtest_writel(qts, I2C0_BASE + I2C_ENABLE, 1);
    qtest_writel(qts, I2C0_BASE + I2C_TAR, 0x39);
    qtest_writel(qts, I2C0_BASE + I2C_DATA_CMD, 0x06 | I2C_CMD_STOP);
    for (unsigned i = 0; i < 4; ++i) {
        qtest_writel(qts, I2C0_BASE + I2C_DATA_CMD,
                     I2C_CMD_READ | (i == 3 ? I2C_CMD_STOP : 0));
    }
    for (unsigned i = 0; i < 4; ++i) {
        version |= (qtest_readl(qts, I2C0_BASE + I2C_DATA_CMD) & 0xFF) << (8 * i);
    }
    g_assert_cmphex(version, ==, 0x070E4100);
    qtest_quit(qts);
}

static uint32_t q64gl_ispi_read_pmu(QTestState *qts, uint16_t reg)
{
    uint32_t cmd = ((uint32_t)(reg & 0x3FF) << 18) | 0x10000000u;

    qtest_writel(qts, ISPI_BASE + ISPI_CTRL, 0);
    qtest_writel(qts, ISPI_BASE + ISPI_DATA, cmd);
    return (qtest_readl(qts, ISPI_BASE + ISPI_DATA) >> 2) & 0xFFFF;
}

static void test_q64gl_gpadc_board_wiring(void)
{
    QTestState *qts = start_best1700("q64gl");

    if (!qts) {
        return;
    }

    g_assert_cmphex(q64gl_ispi_read_pmu(qts, 0x50), ==, 0xFF);
    /* q64gl wiring: ch2/ch3/ch5 = 250 mV -> 5303, ch6 = 800 mV -> 15968 */
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x58), ==, 5303);
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x59), ==, 5303);
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x5B), ==, 5303);
    g_assert_cmpuint(q64gl_ispi_read_pmu(qts, 0x5C), ==, 15968);
    qtest_quit(qts);
}

static uint32_t qmp_screendump_nonblack(QTestState *qts, const char *path)
{
    QDict *response = qtest_qmp(qts,
        "{ 'execute': 'screendump', 'arguments': { 'filename': %s } }",
        path);
    g_autofree char *data = NULL;
    gsize len = 0;
    char *p;
    uint32_t nonblack = 0;

    g_assert_nonnull(response);
    g_assert_true(qdict_haskey(response, "return"));
    qobject_unref(response);

    g_assert_true(g_file_get_contents(path, &data, &len, NULL));
    p = memchr(data, '\n', len);
    g_assert_nonnull(p);
    p = memchr(p + 1, '\n', (char *)data + len - (p + 1));
    g_assert_nonnull(p);
    p = memchr(p + 1, '\n', (char *)data + len - (p + 1));
    g_assert_nonnull(p);
    p++;
    g_assert_cmpuint((char *)data + len - p, ==, 408 * 480 * 3);
    for (unsigned i = 0; i < 408 * 480; ++i) {
        if (p[i * 3] || p[i * 3 + 1] || p[i * 3 + 2]) {
            nonblack++;
        }
    }
    return nonblack;
}

static void test_best1700_lcdc_black_frame_clears(void)
{
    QTestState *qts = start_best1700("q64gl");
    g_autofree char *tmpdir = NULL;
    g_autofree char *shot1 = NULL;
    g_autofree char *shot2 = NULL;
    const uint64_t fb = 0x20200000;
    const uint32_t w = 408, h = 480;
    const size_t pixels = (size_t)w * h;
    const size_t bytes = pixels * 4;
    g_autofree uint32_t *frame = NULL;

    if (!qts) {
        return;
    }

    tmpdir = g_dir_make_tmp("mirage-lcdc-XXXXXX", NULL);
    g_assert_nonnull(tmpdir);
    shot1 = g_build_filename(tmpdir, "lit.ppm", NULL);
    shot2 = g_build_filename(tmpdir, "black.ppm", NULL);

    /* Wake the panel and turn the display on through the SPU command port. */
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CMD, 0x02001100);
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CTRL, 1);
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CMD, 0x02002900);
    qtest_writel(qts, LCDC_BASE + LCDC_SPU_CTRL, 1);

    frame = g_new(uint32_t, pixels);
    for (unsigned i = 0; i < pixels; ++i) {
        frame[i] = 0xFFFF0000;  /* opaque red */
    }
    qtest_memwrite(qts, fb, frame, bytes);

    qtest_writel(qts, LCDC_BASE + 0x118, w | (h << 16));
    qtest_writel(qts, LCDC_BASE + 0x124, 0);
    qtest_writel(qts, LCDC_BASE + 0x264, (4u << 8) | 1u);
    qtest_writel(qts, LCDC_BASE + 0x0F4, fb);
    qtest_writel(qts, LCDC_BASE + 0x0FC, w * 4);
    qtest_writel(qts, LCDC_BASE + 0x100, 0);
    qtest_writel(qts, LCDC_BASE + 0x104, w | (h << 16));
    qtest_writel(qts, LCDC_BASE + LCDC_FRAME_START, 1);
    g_assert_cmpuint(qmp_screendump_nonblack(qts, shot1), >, 0);

    /* A later all-black frame must clear the panel, not retain stale GRAM. */
    qtest_clock_step(qts, 10 * 1000 * 1000);
    qtest_memset(qts, fb, 0, bytes);
    qtest_writel(qts, LCDC_BASE + LCDC_FRAME_START, 1);
    g_assert_cmpuint(qmp_screendump_nonblack(qts, shot2), ==, 0);

    unlink(shot1);
    unlink(shot2);
    rmdir(tmpdir);
    qtest_quit(qts);
}

static void test_q63_geometry_and_zero_panel_id(void)
{
    QTestState *qts = start_best1700("q63");
    char *lcdc_path;
    char *dsi_path;

    if (!qts) {
        return;
    }

    lcdc_path = qom_find_child_path(qts, LCDC_QOM_TYPE);
    dsi_path = qom_find_child_path(qts, DSI_QOM_TYPE);
    g_assert_cmpstr(lcdc_path, ==, LCDC_QOM_ID_PATH);
    g_assert_cmpstr(dsi_path, ==, DSI_QOM_ID_PATH);
    assert_geometry(qts, lcdc_path, 466, 466, 0, 0);
    assert_zero_panel_id_does_not_answer(qts, dsi_path);
    g_free(lcdc_path);
    g_free(dsi_path);
    qtest_quit(qts);
}

static uint8_t q63_cw2215_read_register(QTestState *qts, uint8_t reg)
{
    qtest_writel(qts, I2C3_BASE + I2C_ENABLE, 1);
    qtest_writel(qts, I2C3_BASE + I2C_TAR, 0x64);
    qtest_writel(qts, I2C3_BASE + I2C_DATA_CMD, reg | I2C_CMD_STOP);
    qtest_writel(qts, I2C3_BASE + I2C_DATA_CMD,
                 I2C_CMD_READ | I2C_CMD_STOP);
    return qtest_readl(qts, I2C3_BASE + I2C_DATA_CMD) & 0xFF;
}

static void test_q63_cw2215_default_state(void)
{
    QTestState *qts = start_best1700("q63");

    if (!qts) {
        return;
    }

    /* These values are the existing cw2215.c reset/read semantics. */
    g_assert_cmphex(q63_cw2215_read_register(qts, 0x00), ==, 0xA0);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0x08), ==, 0x00);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0x0B), ==, 0x80);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0xA7), ==, 0x0C);
    g_assert_cmphex(q63_cw2215_read_register(qts, 0xAB), ==, 0x10);
    qtest_quit(qts);
}

int main(int argc, char **argv)
{
    g_test_init(&argc, &argv, NULL);
    qtest_add_func("/best1700/q64gl/preview-geometry-wxn-panel",
                   test_q64gl_preview_geometry_wxn_panel);
    qtest_add_func("/best1700/q64gl/keys-start-released",
                   test_q64gl_keys_start_released);
    qtest_add_func("/best1700/q64gl/raydium-firmware-version",
                   test_q64gl_raydium_firmware_version);
    qtest_add_func("/best1700/q64gl/gpadc-board-wiring",
                   test_q64gl_gpadc_board_wiring);
    qtest_add_func("/best1700/lcdc/black-frame-clears",
                   test_best1700_lcdc_black_frame_clears);
    qtest_add_func("/best1700/q63/geometry-and-zero-panel-id",
                   test_q63_geometry_and_zero_panel_id);
    qtest_add_func("/best1700/q63/cw2215-default-state",
                   test_q63_cw2215_default_state);
    return g_test_run();
}
