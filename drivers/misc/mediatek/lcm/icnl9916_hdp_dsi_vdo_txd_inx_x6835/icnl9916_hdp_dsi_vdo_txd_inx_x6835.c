// SPDX-License-Identifier: GPL-2.0
/*
 * Stock-matched LCM driver for Chipone ICNL9916 (TXD / INX)
 * Device: Infinix Hot 30i (X6835) - MT6765
 */

#include <linux/string.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/init.h>
#include <linux/list.h>
#include <linux/i2c.h>
#include <linux/irq.h>
#include <linux/uaccess.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/of.h>

#include "lcm_drv.h"
#include "disp_dts_gpio.h"

#define FRAME_WIDTH             (720)
#define FRAME_HEIGHT            (1640)
#define LCM_PHYSICAL_WIDTH      (69000)
#define LCM_PHYSICAL_HEIGHT     (158000)

#define REGFLAG_DELAY           0xFFFC
#define REGFLAG_END_OF_TABLE    0xFFFD

static struct LCM_UTIL_FUNCS lcm_util = {0};

#define SET_RESET_PIN(v)        (lcm_util.set_reset_pin((v)))
#define UDELAY(n)               (lcm_util.udelay(n))
#define MDELAY(n)               (lcm_util.mdelay(n))

#define dsi_set_cmdq_V2(cmd, count, ppara, force_update) \
    lcm_util.dsi_set_cmdq_V2(cmd, count, ppara, force_update)

static struct i2c_client *lcm_bias_i2c_client;
int ctp_tran_gesture_fun_enable = 0;
int g_tp_gesture_deep_sleep = 0;
static unsigned char lcm_power_off_flag;

struct LCM_setting_table {
    unsigned int cmd;
    unsigned char count;
    unsigned char para_list[123];
};

static struct LCM_setting_table init_setting_vdo[] = {
    {0xF0, 2,  {0x5A, 0x59}},
    {0xF1, 2,  {0xA5, 0xA6}},
    {0xB2, 32, {0x07, 0x06, 0x8A, 0x8B, 0x66, 0x66, 0x82, 0x86, 0x66, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x00, 0x00, 0x00, 0x00, 0x55, 0x55, 0x10, 0x20, 0x11, 0x00, 0x00}},
    {0xB3, 32, {0xB6, 0x01, 0x01, 0x01, 0x81, 0x61, 0x00, 0x00, 0x55, 0x00, 0x00, 0x00, 0x08, 0x44, 0x00, 0x00, 0x00, 0x00, 0x2A, 0xA0, 0x00, 0x03, 0x00, 0x00, 0x2A, 0xA0, 0xFF, 0xFF, 0xFF, 0xFF, 0xEA, 0xA0}},
    {0xB4, 32, {0x31, 0x01, 0x01, 0x01, 0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2A, 0xA0, 0x00, 0x03, 0x00, 0x00, 0x2A, 0xA0, 0xFF, 0xFF, 0xFF, 0xFF, 0xEA, 0xA0}},
    {0xB5, 12, {0x10, 0x0B, 0x06, 0x0B, 0x06, 0x26, 0x26, 0x91, 0xA2, 0x33, 0x44, 0x3B}},
    {0xB6, 28, {0x00, 0x00, 0x2A, 0x04, 0x06, 0x08, 0x0A, 0x2F, 0x2E, 0x0C, 0x0E, 0x10, 0x12, 0x14, 0x16, 0x28, 0x00, 0x82, 0x82, 0x82, 0x82, 0x82, 0xFF, 0xFF, 0xFC, 0x01, 0x80, 0x00}},
    {0xB7, 28, {0x00, 0x00, 0x2B, 0x05, 0x07, 0x09, 0x0B, 0x2F, 0x2E, 0x0D, 0x0F, 0x11, 0x13, 0x15, 0x17, 0x29, 0x00, 0x82, 0x82, 0x82, 0x82, 0x82, 0xFF, 0xFF, 0xFC, 0x01, 0x80, 0x00}},
    {0xB9, 25, {0x01, 0x55, 0x55, 0x55, 0x55, 0x55, 0x50, 0x55, 0x55, 0x55, 0x55, 0x55, 0x50, 0x00, 0x03, 0xC0, 0x00, 0x2A, 0xA0, 0x00, 0x03, 0xC0, 0x00, 0x2A, 0xA0}},
    {0xBB, 8,  {0x01, 0x02, 0x03, 0x0A, 0x04, 0x13, 0x14, 0x00}},
    {0xBC, 32, {0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0xFF, 0xF0, 0x0B, 0x33, 0x50, 0x4B, 0x33, 0x33, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {0xBD, 6,  {0xA1, 0xA2, 0x52, 0x2E, 0x00, 0x8F}},
    {0xBE, 16, {0x0C, 0x88, 0x43, 0x38, 0x33, 0x00, 0x00, 0x38, 0x00, 0xB2, 0xAF, 0xB2, 0xAF, 0x00, 0x00, 0x33}},
    {0xBF, 9,  {0x0C, 0x19, 0x0C, 0x19, 0x00, 0x11, 0x04, 0x18, 0x50}},
    {0xC0, 4,  {0x40, 0x93, 0x00, 0x1F}},
    {0xC1, 20, {0x10, 0x20, 0x20, 0x2C, 0x04, 0x28, 0x30, 0x04, 0x68, 0x06, 0x22, 0x70, 0x35, 0x31, 0x07, 0x11, 0x84, 0x4C, 0x00, 0x93}},
    {0xC2, 1,  {0x00}},
    {0xC3, 8,  {0x06, 0x00, 0xFF, 0x00, 0xFF, 0x40, 0x4D, 0x01}},
    {0xC4, 21, {0x04, 0x33, 0xB8, 0x40, 0x00, 0xBC, 0x00, 0xA0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0xE0, 0x20, 0xF0}},
    {0xC5, 26, {0x03, 0x23, 0x96, 0xC8, 0x32, 0x00, 0x05, 0x02, 0x12, 0x0C, 0x00, 0x32, 0x3F, 0x08, 0x01, 0x3F, 0x0C, 0x19, 0xC8, 0x03, 0x55, 0xFF, 0x01, 0x14, 0x38, 0x7F}},
    {0xC6, 18, {0x87, 0x24, 0x16, 0x2B, 0x2B, 0x28, 0x3F, 0x03, 0x16, 0x16, 0x00, 0x01, 0x40, 0x00, 0x98, 0x98, 0x60, 0x80}},
    {0xC8, 4,  {0x46, 0x00, 0x48, 0x8D}},
    {0xCA, 32, {0x21, 0x40, 0x00, 0x19, 0x46, 0x94, 0x41, 0x8F, 0x33, 0x11, 0x54, 0x54, 0x54, 0x54, 0x39, 0x5A, 0x5A, 0x5A, 0x33, 0x00, 0x01, 0x01, 0x0E, 0x06, 0x22, 0x00, 0x05, 0x00, 0x00, 0x5A, 0x5A, 0x04}},
    {0xD4, 1,  {0x31}},
    {0xFB, 2,  {0x54, 0x54}},
    {0xE0, 32, {0x0C, 0x00, 0xB0, 0x10, 0x00, 0xC4, 0x09, 0x00, 0x0B, 0x04, 0x01, 0x00, 0x1F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F, 0x0F, 0x09, 0x12, 0x48, 0x42, 0xE8, 0xFF, 0x10, 0x00, 0x00, 0x00}},
    {0xE1, 32, {0xB6, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90, 0xA0, 0xB0, 0xC0, 0xD0, 0xE0, 0xF0, 0xF8, 0xEF, 0xEC, 0xEF, 0xF4, 0xF8, 0xFB, 0xFB, 0xFD, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}},
    {0xE2, 32, {0x37, 0x4C, 0x37, 0xE0, 0x38, 0x75, 0x39, 0x09, 0x39, 0x9E, 0x3A, 0x32, 0x3A, 0xC7, 0x3B, 0x5B, 0x3B, 0xF0, 0x3C, 0x84, 0x3D, 0x36, 0x3D, 0xE8, 0x3E, 0x9B, 0x3F, 0x4D, 0x3F, 0xFF, 0x3F, 0xFF}},
    {0xF1, 2,  {0x5A, 0x59}},
    {0xF0, 2,  {0xA5, 0xA6}},
    {0x35, 1,  {0x00}},
    {0x51, 2,  {0x0F, 0xFF}},
    {0x53, 1,  {0x2C}},
    {0x35, 1,  {0x00}},
    {0x11, 0,  {}},
    {REGFLAG_DELAY, 120, {}},
    {0x29, 0,  {}},
    {REGFLAG_DELAY, 20, {}},
    {0x6D, 1,  {0x02}},
};

static struct LCM_setting_table suspend_setting[] = {
    {0xF0, 2, {0x5A, 0x59}},
    {0xF1, 2, {0xA5, 0xA6}},
    {0x6D, 1, {0x00}},
    {0x28, 0, {}},
    {REGFLAG_DELAY, 20, {}},
    {0x10, 0, {}},
    {REGFLAG_DELAY, 120, {}},
    {0xF1, 2, {0x5A, 0x59}},
    {0xF0, 2, {0xA5, 0xA6}},
    {REGFLAG_END_OF_TABLE, 0x00, {}}
};

static void push_table(struct LCM_setting_table *table, unsigned int count, unsigned char force_update)
{
    unsigned int i, cmd;

    for (i = 0; i < count; i++) {
        cmd = table[i].cmd;
        switch (cmd) {
        case REGFLAG_DELAY:
            MDELAY(table[i].count);
            break;
        case REGFLAG_END_OF_TABLE:
            break;
        default:
            dsi_set_cmdq_V2(cmd, table[i].count, table[i].para_list, force_update);
            break;
        }
    }
}

static void lcm_set_util_funcs(const struct LCM_UTIL_FUNCS *util)
{
    memcpy(&lcm_util, util, sizeof(struct LCM_UTIL_FUNCS));
}

static void lcm_get_params(struct LCM_PARAMS *params)
{
    memset(params, 0, sizeof(struct LCM_PARAMS));

    params->type = LCM_TYPE_DSI;
    params->lcm_if = LCM_INTERFACE_DSI0;
    params->lcm_cmd_if = LCM_INTERFACE_DSI0;

    params->width = FRAME_WIDTH;
    params->height = FRAME_HEIGHT;
    params->physical_width = 69;
    params->physical_height = 158;
    params->physical_width_um = 69660;
    params->physical_height_um = 158926;

    params->dsi.mode = SYNC_PULSE_VDO_MODE;
    params->dsi.switch_mode = CMD_MODE;
    params->dsi.switch_mode_enable = 0;

    params->dsi.LANE_NUM = LCM_FOUR_LANE;
    params->dsi.data_format.color_order = LCM_COLOR_ORDER_RGB;
    params->dsi.data_format.trans_seq = LCM_DSI_TRANS_SEQ_MSB_FIRST;
    params->dsi.data_format.padding = LCM_DSI_PADDING_ON_LSB;
    params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;

    params->dsi.intermediat_buffer_num = 3;
    params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;

    params->dsi.vertical_sync_active = 4;
    params->dsi.vertical_backporch = 32;
    params->dsi.vertical_frontporch = 300;
    params->dsi.vertical_frontporch_for_low_power = 4;
    params->dsi.vertical_active_line = FRAME_HEIGHT;

    params->dsi.horizontal_sync_active = 4;
    params->dsi.horizontal_backporch = 40;
    params->dsi.horizontal_frontporch = 48;
    params->dsi.horizontal_active_pixel = FRAME_WIDTH;

    params->dsi.PLL_CLOCK = 472;
    params->dsi.ssc_disable = 1;
    params->dsi.ssc_range = 4;
    params->dsi.cont_clock = 0;

    params->dsi.esd_check_enable = 0;
    params->dsi.customization_esd_check_enable = 0;

    params->dsi.dfps_enable = 1;
    params->dsi.dfps_default_fps = 9000;
    params->dsi.dfps_def_vact_tim_fps = 9000;
    params->dsi.dfps_num = 2;

    params->dsi.dfps_params[0].level = DFPS_LEVEL0;
    params->dsi.dfps_params[0].fps = 6000;
    params->dsi.dfps_params[0].vact_timing_fps = 9000;
    params->dsi.dfps_params[0].vertical_sync_active = 4;
    params->dsi.dfps_params[0].vertical_backporch = 32;
    params->dsi.dfps_params[0].vertical_frontporch = 1274;
    params->dsi.dfps_params[0].vertical_frontporch_for_low_power = 4;
    params->dsi.dfps_params[0].level = DFPS_LEVEL0;
    params->dsi.dfps_params[0].fps = 6000;
    params->dsi.dfps_params[0].vact_timing_fps = 9000;
    params->dsi.dfps_params[0].vertical_sync_active = 4;
    params->dsi.dfps_params[0].vertical_backporch = 32;
    params->dsi.dfps_params[0].vertical_frontporch = 1274;
    params->dsi.dfps_params[0].vertical_frontporch_for_low_power = 4;
    params->dsi.dfps_params[0].horizontal_sync_active = 4;
    params->dsi.dfps_params[0].horizontal_backporch = 40;
    params->dsi.dfps_params[0].horizontal_frontporch = 48;
    params->dsi.dfps_params[0].PLL_CLOCK = 472;

    params->dsi.dfps_params[1].level = DFPS_LEVEL1;
    params->dsi.dfps_params[1].fps = 9000;
    params->dsi.dfps_params[1].vact_timing_fps = 9000;
    params->dsi.dfps_params[1].vertical_sync_active = 4;
    params->dsi.dfps_params[1].vertical_backporch = 32;
    params->dsi.dfps_params[1].vertical_frontporch = 300;
    params->dsi.dfps_params[1].vertical_frontporch_for_low_power = 4;
    params->dsi.dfps_params[1].horizontal_sync_active = 4;
    params->dsi.dfps_params[1].horizontal_backporch = 40;
    params->dsi.dfps_params[1].horizontal_frontporch = 48;
    params->dsi.dfps_params[1].PLL_CLOCK = 472;
}

static void lcm_bias_enable(void)
{
    unsigned char cmd_avdd[2] = {0x00, 0x14};
    unsigned char cmd_avee[2] = {0x01, 0x14};
    unsigned char cmd_en[2]   = {0x03, 0x03};

    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCD_BIAS_ENP1);
    MDELAY(5);
    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT0);
    MDELAY(1);
    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT1);
    MDELAY(10);
    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCD_BIAS_ENN1);
    MDELAY(10);

    if (lcm_bias_i2c_client) {
        i2c_master_send(lcm_bias_i2c_client, cmd_avdd, 2);
        MDELAY(1);
        i2c_master_send(lcm_bias_i2c_client, cmd_avee, 2);
        MDELAY(1);
        i2c_master_send(lcm_bias_i2c_client, cmd_en, 2);
    } else {
        struct i2c_adapter *adap = i2c_get_adapter(5);
        if (adap) {
            struct i2c_msg msgs[3] = {
                { .addr = 0x3e, .flags = 0, .len = 2, .buf = cmd_avdd },
                { .addr = 0x3e, .flags = 0, .len = 2, .buf = cmd_avee },
                { .addr = 0x3e, .flags = 0, .len = 2, .buf = cmd_en },
            };
            i2c_transfer(adap, &msgs[0], 1);
            MDELAY(1);
            i2c_transfer(adap, &msgs[1], 1);
            MDELAY(1);
            i2c_transfer(adap, &msgs[2], 1);
            i2c_put_adapter(adap);
            pr_info("icnl9916: ocp2131 ±6V configured via i2c-5 adapter directly\n");
        } else {
            pr_err("icnl9916: i2c-5 adapter not ready yet!\n");
        }
    }
    MDELAY(5);
}

static void lcm_init_power(void)
{
    lcm_bias_enable();
}

static void lcm_suspend_power(void)
{
    pr_info("ctp_tran_gesture_fun_enable = %d\n", ctp_tran_gesture_fun_enable);
    if (ctp_tran_gesture_fun_enable == 0 || g_tp_gesture_deep_sleep != 0) {
        disp_dts_gpio_select_state(DTS_GPIO_STATE_LCD_BIAS_ENN0);
        MDELAY(5);
        disp_dts_gpio_select_state(DTS_GPIO_STATE_LCD_BIAS_ENP0);
        lcm_power_off_flag = 1;
    }
}

static void lcm_resume_power(void)
{
    if (lcm_power_off_flag == 1) {
        lcm_bias_enable();
        lcm_power_off_flag = 0;
    }
}

static void lcm_init(void)
{
    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCD_BIAS_ENP1);
    MDELAY(5);
    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCD_BIAS_ENN1);
    MDELAY(5);

    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT1);
    MDELAY(5);
    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT0);
    MDELAY(10);
    disp_dts_gpio_select_state(DTS_GPIO_STATE_LCM_RST_OUT1);
    MDELAY(30);

    push_table(init_setting_vdo,
               sizeof(init_setting_vdo) / sizeof(struct LCM_setting_table), 1);
}

static void lcm_suspend(void)
{
    push_table(suspend_setting,
               sizeof(suspend_setting) / sizeof(struct LCM_setting_table), 1);
}

static void lcm_resume(void)
{
    lcm_init();
}

static unsigned int lcm_compare_id(void)
{
    return 0;
}

static int ocp2131_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
    unsigned char cmd_avdd[2] = {0x00, 0x14};
    unsigned char cmd_avee[2] = {0x01, 0x14};
    unsigned char cmd_en[2]   = {0x03, 0x03};

    lcm_bias_i2c_client = client;
    i2c_master_send(client, cmd_avdd, 2);
    if (lcm_util.mdelay)
        MDELAY(1);
    i2c_master_send(client, cmd_avee, 2);
    if (lcm_util.mdelay)
        MDELAY(1);
    i2c_master_send(client, cmd_en, 2);
    pr_info("icnl9916: ocp2131_probe success & +-6V applied (addr=0x%02x)\n", client->addr);
    return 0;
}


static int ocp2131_remove(struct i2c_client *client)
{
    lcm_bias_i2c_client = NULL;
    return 0;
}

static const struct of_device_id ocp2131_of_match[] = {
    { .compatible = "mediatek,i2c_lcd_bias" },
    { }
};
MODULE_DEVICE_TABLE(of, ocp2131_of_match);

static const struct i2c_device_id ocp2131_id[] = {
    { "i2c_lcd_bias", 0 },
    { }
};
MODULE_DEVICE_TABLE(i2c, ocp2131_id);

static struct i2c_driver ocp2131_iic_driver = {
    .driver = {
        .name = "i2c_lcd_bias",
        .of_match_table = ocp2131_of_match,
    },
    .probe = ocp2131_probe,
    .remove = ocp2131_remove,
    .id_table = ocp2131_id,
};

static int __init ocp2131_iic_init(void)
{
    return i2c_add_driver(&ocp2131_iic_driver);
}

static void __exit ocp2131_iic_exit(void)
{
    i2c_del_driver(&ocp2131_iic_driver);
}

subsys_initcall(ocp2131_iic_init);
module_exit(ocp2131_iic_exit);


struct LCM_DRIVER icnl9916_hdp_dsi_vdo_txd_inx_x6835_lcm_drv = {
    .name           = "icnl9916_hdp_dsi_vdo_txd_inx_x6835",
    .set_util_funcs = lcm_set_util_funcs,
    .get_params     = lcm_get_params,
    .init           = lcm_init,
    .suspend        = lcm_suspend,
    .resume         = lcm_resume,
    .compare_id     = lcm_compare_id,
    .init_power     = lcm_init_power,
    .suspend_power  = lcm_suspend_power,
    .resume_power   = lcm_resume_power,
};