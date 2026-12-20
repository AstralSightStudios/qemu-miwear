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
#define LCDC_QOM_TYPE       "bes.lcdc"
#define DSI_QOM_TYPE        "best1700.dsi"
#define DSI_BASE            0x401D0000
#define DSI_IRQ             0x10
#define DSI_TX_CTRL         0x14
#define DSI_TX_HDR          0x18
#define DSI_IRQ_RX_DONE     (1u << 19)
#define DSI_IRQ_RX_COUNT    0x1F00u
#define I2C3_BASE           0x40076000
#define I2C_TAR             0x04
#define I2C_DATA_CMD        0x10
#define I2C_ENABLE          0x6C
#define I2C_CMD_READ        (1u << 8)
#define I2C_CMD_STOP        (1u << 9)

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
    /* Both wired Q64GL keys are active-low and idle high. */
    g_assert_cmpuint(qdict_get_uint(response, "return"), ==, 3);
    qobject_unref(response);
    g_free(keys_path);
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
    qtest_add_func("/best1700/q63/geometry-and-zero-panel-id",
                   test_q63_geometry_and_zero_panel_id);
    qtest_add_func("/best1700/q63/cw2215-default-state",
                   test_q63_cw2215_default_state);
    return g_test_run();
}
