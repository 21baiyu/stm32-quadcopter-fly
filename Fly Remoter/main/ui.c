#include "ui.h"
#include "LCD.h"
#include "key.h"
#include "adc.h"
#include "beep.h"
#include "led.h"
#include "fc_link.h"
#include "video.h"
#include "esp_lvgl_port.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ui";

/* 中文字体（simhei 16px，子集覆盖界面全部用字）与 26px 数字字体 */
LV_FONT_DECLARE(lv_font_cn16);
LV_FONT_DECLARE(lv_font_num26);

/* ---------------- 配色 ---------------- */
#define C_BG        lv_color_hex(0x05070D)
#define C_BG2       lv_color_hex(0x081019)
#define C_LINE      lv_color_hex(0x10304A)
#define C_GRID      lv_color_hex(0x0A1B2A)
#define C_CYAN      lv_color_hex(0x00D1FF)
#define C_CYAN_DIM  lv_color_hex(0x0B5A73)
#define C_BLUE      lv_color_hex(0x2F7BFF)
#define C_TEXT      lv_color_hex(0xE8F4FF)
#define C_DIM       lv_color_hex(0x62748A)
#define C_GREEN     lv_color_hex(0x2BF5A0)
#define C_AMBER     lv_color_hex(0xFFB020)
#define C_RED       lv_color_hex(0xFF3B4E)

/* ---------------- 电源锁存 ----------------
 * IO1_POWER_EN 高电平 -> Q2 导通 -> Q1 栅极拉低 -> 电池接通 5V/3V3 */
#define POWER_EN_GPIO   GPIO_NUM_1

static void power_latch_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << POWER_EN_GPIO,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_level(POWER_EN_GPIO, 0);
}

static void power_latch_set(bool on)
{
    gpio_set_level(POWER_EN_GPIO, on ? 1 : 0);
}

/* ---------------- 电源状态 / 页面 ---------------- */
typedef enum {
    PWR_OFF = 0,
    PWR_BOOTING,
    PWR_ON,
    PWR_SHUTTING,
} pwr_state_t;

typedef enum {
    PAGE_MAIN = 0,
    PAGE_TRIM,
    PAGE_MENU,
    PAGE_SENSORS,
    PAGE_CALIB,
    PAGE_VIDEO,
} page_t;

typedef enum { ARM_LOCKED = 0, ARM_UNLOCKED } arm_state_t;
typedef enum { FMODE_HOVER = 0, FMODE_ALT, FMODE_MANUAL } fmode_t;
typedef enum { SPEED_LOW = 0, SPEED_MID, SPEED_HIGH } speed_t;

static volatile pwr_state_t s_pwr = PWR_OFF;
static page_t s_page = PAGE_MAIN;
static page_t s_page_before_video = PAGE_MAIN;   /* 从哪个页面进入摄像头，退出时回到哪里 */

static arm_state_t s_arm = ARM_LOCKED;
static bool        s_manual_zero;   /* 手动模式解锁后先强制油门 0，等油门回底再由用户加 */
static fmode_t     s_fmode = FMODE_HOVER;
static speed_t     s_speed = SPEED_LOW;
static bool        s_headless = true;
static bool        s_laser = true;
static int8_t      s_trim_pitch;
static int8_t      s_trim_roll;

/* 一键降落发出时刻：飞控要 2s 把油门斜坡降到 0 才自己上锁，
 * 这段时间内 arm 位必须保持 1（否则飞控立刻断电掉落），
 * 2.5s 后界面自动回到"已上锁"，下次按键才是起飞 */
#define LAND_RELOCK_US  2500000
static int64_t s_land_cmd_us = 0;

static ui_stick_center_t s_center = {2048, 2048, 2048, 2048};

/* ---------------- 界面对象 ---------------- */
static lv_obj_t *s_off_screen;
static lv_obj_t *s_boot_screen;
static lv_obj_t *s_msg_screen;
static lv_obj_t *s_main;
static lv_obj_t *s_trim_screen;
static lv_obj_t *s_menu_screen;
static lv_obj_t *s_sensor_screen;
static lv_obj_t *s_calib_screen;

static lv_obj_t *s_boot_bar;
static lv_obj_t *s_msg_bar;
static lv_obj_t *s_boot_pct;
static lv_obj_t *s_boot_status;
static lv_obj_t *s_boot_title;
static lv_obj_t *s_boot_sub;
static lv_obj_t *s_boot_ring1;
static lv_obj_t *s_boot_ring2;
static lv_obj_t *s_boot_arc_a;
static lv_obj_t *s_boot_arc_b;
static lv_obj_t *s_boot_tick[12];
static lv_obj_t *s_boot_arm[2];
static lv_obj_t *s_boot_rotor[4];
static lv_obj_t *s_boot_body;
static lv_obj_t *s_boot_scan;
static lv_obj_t *s_boot_flash;

static lv_timer_t *s_boot_timer;
static lv_timer_t *s_tick_timer;
static lv_timer_t *s_msg_timer;
static int s_boot_t;
static int s_boot_pct_val;
static int s_boot_stage = -1;
static int s_boot_ticks_on;
static uint8_t s_boot_pct_ui;
static uint8_t s_msg_pct;

/* 主界面对象 */
static lv_obj_t *s_bat_body;
static lv_obj_t *s_bat_fill;
static lv_obj_t *s_bat_cap;
static lv_obj_t *s_bat_pct;
static lv_obj_t *s_bat_src;
static lv_obj_t *s_link_dot;
static lv_obj_t *s_link_lbl;
static lv_obj_t *s_quad_rotor[4];
static lv_obj_t *s_quad_body;
static lv_obj_t *s_arrow_n;
static lv_obj_t *s_arrow_e;
static lv_obj_t *s_arrow_s;
static lv_obj_t *s_arrow_w;
static lv_obj_t *s_head_lbl;
static lv_obj_t *s_arm_arc;
static lv_obj_t *s_lock_shackle;
static lv_obj_t *s_lock_body;
static lv_obj_t *s_lock_hole;
static lv_obj_t *s_lock_stem;
static lv_obj_t *s_lock_lbl;
static lv_obj_t *s_spd_bar[3];
static lv_obj_t *s_spd_lbl;
static lv_obj_t *s_mode_lbl;
static lv_obj_t *s_laser_val;
static lv_obj_t *s_laser_unit;
static lv_obj_t *s_baro_val;
static lv_obj_t *s_baro_temp;
static lv_obj_t *s_hint_lbl;

/* 菜单对象 */
#define MENU_NUM 8
static lv_obj_t *s_menu_item[MENU_NUM];
static lv_obj_t *s_menu_icon[MENU_NUM];
static lv_obj_t *s_menu_text[MENU_NUM];
static lv_obj_t *s_menu_val[MENU_NUM];
static int s_menu_sel;

/* 微调页对象 */
static lv_obj_t *s_trim_dot;
static lv_obj_t *s_trim_pitch_lbl;
static lv_obj_t *s_trim_roll_lbl;
static lv_obj_t *s_trim_hint;

/* 传感器页对象 */
static lv_obj_t *s_sen_lbl[10];

/* 校准页对象 */
static lv_obj_t *s_cal_lbl[4];
static lv_obj_t *s_cal_dot;
static lv_obj_t *s_cal_tip;

/* 电池显示 */
static int s_remote_mv;
static int s_remote_pct = -1;
static uint8_t s_fc_bat_pct;
static uint16_t s_fc_bat_mv;
static bool s_fc_bat_valid;

/* 摇杆手势 */
static int s_pose_ms;

/* 提示文字（临时覆盖底部提示） */
static int64_t s_toast_us;

/* ---------------- 通用绘制辅助 ---------------- */
static lv_obj_t *screen_new(lv_color_t bg)
{
    lv_obj_t *scr = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr, bg, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(scr, 0, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    return scr;
}

static lv_obj_t *ui_rect(lv_obj_t *parent, int x, int y, int w, int h,
                         lv_color_t color, int radius, lv_opa_t opa)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_set_size(o, w, h);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_style_radius(o, radius, 0);
    lv_obj_set_style_bg_color(o, color, 0);
    lv_obj_set_style_bg_opa(o, opa, 0);
    lv_obj_set_style_border_width(o, 0, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_CLICKABLE);
    return o;
}

static lv_obj_t *ui_outline(lv_obj_t *parent, int x, int y, int w, int h,
                            int radius, lv_color_t color, int width, lv_opa_t opa)
{
    lv_obj_t *o = ui_rect(parent, x, y, w, h, lv_color_hex(0x000000), radius, LV_OPA_TRANSP);
    lv_obj_set_style_border_width(o, width, 0);
    lv_obj_set_style_border_color(o, color, 0);
    lv_obj_set_style_border_opa(o, opa, 0);
    return o;
}

static lv_obj_t *ui_label(lv_obj_t *parent, int x, int y, const char *text,
                          const lv_font_t *font, lv_color_t color)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_label_set_text(l, text);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, color, 0);
    lv_obj_set_pos(l, x, y);
    return l;
}

static lv_obj_t *ui_label_w(lv_obj_t *parent, int x, int y, int w, const char *text,
                            const lv_font_t *font, lv_color_t color, lv_text_align_t align)
{
    lv_obj_t *l = ui_label(parent, x, y, text, font, color);
    lv_obj_set_width(l, w);
    lv_obj_set_style_text_align(l, align, 0);
    return l;
}

static void ui_arc_setup(lv_obj_t *arc, int width, lv_color_t color)
{
    lv_obj_clear_flag(arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_opa(arc, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_arc_width(arc, width, LV_PART_INDICATOR);
    lv_obj_set_style_arc_color(arc, color, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(arc, LV_OPA_TRANSP, LV_PART_KNOB);
    lv_obj_set_style_pad_all(arc, 0, LV_PART_KNOB);
}

static lv_obj_t *ui_poly(lv_obj_t *parent, const lv_point_t *pts, int n,
                         lv_color_t color, int width)
{
    lv_obj_t *l = lv_line_create(parent);
    lv_line_set_points(l, pts, (uint16_t)n);
    lv_obj_set_pos(l, 0, 0);
    lv_obj_set_style_line_color(l, color, 0);
    lv_obj_set_style_line_width(l, width, 0);
    lv_obj_set_style_line_rounded(l, true, 0);
    lv_obj_clear_flag(l, LV_OBJ_FLAG_CLICKABLE);
    return l;
}

/* 主界面背景网格与装饰线 */
static const lv_point_t P_GRID_V1[] = {{40, 44}, {40, 188}};
static const lv_point_t P_GRID_V2[] = {{80, 44}, {80, 188}};
static const lv_point_t P_GRID_V3[] = {{120, 44}, {120, 188}};
static const lv_point_t P_GRID_V4[] = {{200, 44}, {200, 188}};
static const lv_point_t P_GRID_V5[] = {{240, 44}, {240, 188}};
static const lv_point_t P_GRID_V6[] = {{280, 44}, {280, 188}};
static const lv_point_t P_GRID_H1[] = {{0, 78}, {320, 78}};
static const lv_point_t P_GRID_H2[] = {{0, 118}, {320, 118}};
static const lv_point_t P_GRID_H3[] = {{0, 158}, {320, 158}};
static const lv_point_t P_DIV_TOP[] = {{8, 42}, {250, 42}};
static const lv_point_t P_DIV_BOT[] = {{0, 190}, {320, 190}};
static const lv_point_t P_TOP_MARK[] = {{8, 42}, {58, 42}};
static const lv_point_t P_BOT_MARK[] = {{262, 190}, {312, 190}};

/* 顶部四旋翼 / 方向箭头（屏幕坐标，图标区域 x=258..318, y=0..60） */
static const lv_point_t P_ARM1[] = {{272, 16}, {304, 44}};
static const lv_point_t P_ARM2[] = {{304, 16}, {272, 44}};
static const lv_point_t P_ARR_N[] = {{284, 9}, {288, 4}, {292, 9}};
static const lv_point_t P_ARR_E[] = {{311, 26}, {316, 30}, {311, 34}};
static const lv_point_t P_ARR_S[] = {{284, 51}, {288, 56}, {292, 51}};
static const lv_point_t P_ARR_W[] = {{261, 26}, {256, 30}, {261, 34}};

/* 校准/微调十字线 */
static const lv_point_t P_CROSS_H[] = {{122, 108}, {198, 108}};
static const lv_point_t P_CROSS_V[] = {{160, 50}, {160, 166}};
static const lv_point_t P_CROSS_D1[] = {{136, 76}, {184, 140}};
static const lv_point_t P_CROSS_D2[] = {{184, 76}, {136, 140}};

/* 传感器/激光小图标 */
static const lv_point_t P_LASER_BEAM[] = {{18, 208}, {27, 208}};
static const lv_point_t P_BARO_NEEDLE[] = {{178, 210}, {183, 205}};

/* 启动动画刻度（中心 160,104，半径 78） */
static const int16_t BOOT_TICK_XY[12][2] = {
    {238, 104}, {227, 143}, {199, 171}, {160, 182},
    {121, 171}, {92, 143}, {82, 104}, {92, 65},
    {121, 37}, {160, 26}, {199, 37}, {227, 65},
};

/* 启动动画旋翼臂 */
static const lv_point_t P_BOOT_ARM1[] = {{130, 74}, {190, 134}};
static const lv_point_t P_BOOT_ARM2[] = {{190, 74}, {130, 134}};

/* ================================================================== */
/*                             主界面                                 */
/* ================================================================== */

/* 以下函数在后续片段中实现 */
static void main_create(void);
static void main_refresh_state(void);
static void main_tick(const int v[ADC_CH_NUM]);
static void trim_create(void);
static void trim_refresh(void);
static void menu_create(void);
static void menu_refresh(void);
static void sensors_create(void);
static void sensors_tick(const int v[ADC_CH_NUM]);
static void calib_create(void);
static void calib_tick(const int v[ADC_CH_NUM]);
static void boot_create(void);
static void boot_start(void);
static void boot_tick(lv_timer_t *t);
static void timer_stop(lv_timer_t **t);
static void msg_screen_create(void);
static void settings_defaults(void);
static void ui_show_page(page_t page);
static void toast(const char *text, lv_color_t color);
static void control_tx(const int v[ADC_CH_NUM]);

/* ---------------- 电池 ---------------- */
static int lipo_percent(int mv)
{
    static const int16_t tbl[][2] = {
        {3300, 0}, {3450, 5}, {3550, 10}, {3650, 25}, {3700, 40},
        {3750, 55}, {3850, 70}, {3950, 82}, {4050, 92}, {4150, 100},
    };
    const int n = (int)(sizeof(tbl) / sizeof(tbl[0]));

    if (mv <= tbl[0][0]) {
        return 0;
    }
    for (int i = 1; i < n; i++) {
        if (mv < tbl[i][0]) {
            int m0 = tbl[i - 1][0], p0 = tbl[i - 1][1];
            int m1 = tbl[i][0], p1 = tbl[i][1];
            return p0 + (mv - m0) * (p1 - p0) / (m1 - m0);
        }
    }
    return 100;
}

static void battery_apply(void)
{
    bool fc = (s_arm == ARM_UNLOCKED) && FC_Link_IsUp();
    lv_color_t c = fc ? C_GREEN : C_CYAN;
    int pct = fc ? (s_fc_bat_valid ? (int)s_fc_bat_pct : -1) : s_remote_pct;

    lv_obj_set_style_border_color(s_bat_body, c, 0);
    lv_obj_set_style_bg_color(s_bat_fill, c, 0);
    lv_obj_set_style_bg_color(s_bat_cap, c, 0);
    lv_obj_set_style_text_color(s_bat_pct, c, 0);
    lv_obj_set_style_text_color(s_bat_src, fc ? C_GREEN : C_DIM, 0);
    lv_label_set_text(s_bat_src, fc ? "机载" : "遥控");

    if (pct < 0) {
        lv_obj_set_width(s_bat_fill, 1);
        lv_label_set_text(s_bat_pct, "--%");
    } else {
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        int w = 26 * pct / 100;
        if (w < 2) w = 2;
        lv_obj_set_width(s_bat_fill, w);
        lv_label_set_text_fmt(s_bat_pct, "%d%%", pct);
    }
}

static void link_apply(void)
{
    static int last = -1;
    bool up = FC_Link_IsUp();
    if ((int)up == last) {
        return;
    }
    last = (int)up;
    lv_obj_set_style_bg_color(s_link_dot, up ? C_GREEN : C_RED, 0);
    lv_label_set_text(s_link_lbl, up ? "已连接" : "未连接");
    lv_obj_set_style_text_color(s_link_lbl, up ? C_GREEN : C_DIM, 0);
}

static void speed_apply(void)
{
    static const char *txt[3] = {"低速", "中速", "高速"};
    for (int i = 0; i < 3; i++) {
        lv_obj_set_style_bg_color(s_spd_bar[i],
                                  (i <= (int)s_speed) ? C_CYAN : lv_color_hex(0x123246), 0);
    }
    lv_label_set_text(s_spd_lbl, txt[s_speed]);
    lv_obj_set_style_text_color(s_spd_lbl, C_CYAN, 0);
}

static void mode_apply(void)
{
    static const char *txt[3] = {"悬停", "定高", "手动"};
    lv_label_set_text(s_mode_lbl, txt[s_fmode]);
    lv_obj_set_style_text_color(s_mode_lbl, C_BLUE, 0);
}

static void head_apply(void)
{
    lv_obj_t *arrows[3] = {s_arrow_e, s_arrow_s, s_arrow_w};
    for (int i = 0; i < 3; i++) {
        if (s_headless) {
            lv_obj_clear_flag(arrows[i], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(arrows[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    lv_label_set_text(s_head_lbl, s_headless ? "无头" : "有头");
    lv_obj_set_style_text_color(s_head_lbl, s_headless ? C_CYAN : C_AMBER, 0);
}

static void hint_apply(void)
{
    if (s_toast_us != 0) {
        return;
    }
    if (s_arm == ARM_LOCKED) {
        lv_label_set_text(s_hint_lbl, "摇杆解锁");
        lv_obj_set_style_text_color(s_hint_lbl, C_DIM, 0);
    } else {
        lv_label_set_text(s_hint_lbl, "摇杆上锁");
        lv_obj_set_style_text_color(s_hint_lbl, C_DIM, 0);
    }
}

static void toast(const char *text, lv_color_t color)
{
    lv_label_set_text(s_hint_lbl, text);
    lv_obj_set_style_text_color(s_hint_lbl, color, 0);
    s_toast_us = esp_timer_get_time() + 1400000;
}

static void lock_apply(void)
{
    lv_color_t c = (s_arm == ARM_UNLOCKED) ? C_GREEN : C_AMBER;

    lv_obj_set_style_arc_color(s_lock_shackle, c, LV_PART_INDICATOR);
    lv_obj_set_style_border_color(s_lock_body, c, 0);
    lv_obj_set_style_bg_color(s_lock_hole, c, 0);
    lv_obj_set_style_bg_color(s_lock_stem, c, 0);
    lv_obj_set_style_text_color(s_lock_lbl, c, 0);
    lv_label_set_text(s_lock_lbl, (s_arm == ARM_UNLOCKED) ? "已解锁" : "已上锁");

    if (s_arm == ARM_UNLOCKED) {
        /* 锁钩抬起：开锁 */
        lv_obj_set_pos(s_lock_shackle, 138, 58);
        lv_arc_set_angles(s_lock_shackle, 190, 360);
    } else {
        lv_obj_set_pos(s_lock_shackle, 138, 68);
        lv_arc_set_angles(s_lock_shackle, 180, 360);
    }
}

static void main_refresh_state(void)
{
    lock_apply();
    speed_apply();
    mode_apply();
    head_apply();
    battery_apply();
    link_apply();
    hint_apply();
}

/* ---------------- 主界面创建 ---------------- */
static void main_create(void)
{
    s_main = screen_new(C_BG);

    /* 背景网格与装饰线 */
    ui_poly(s_main, P_GRID_V1, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_V2, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_V3, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_V4, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_V5, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_V6, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_H1, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_H2, 2, C_GRID, 1);
    ui_poly(s_main, P_GRID_H3, 2, C_GRID, 1);
    ui_poly(s_main, P_DIV_TOP, 2, C_LINE, 1);
    ui_poly(s_main, P_TOP_MARK, 2, C_CYAN, 2);
    ui_poly(s_main, P_DIV_BOT, 2, C_LINE, 1);
    ui_poly(s_main, P_BOT_MARK, 2, C_CYAN, 2);

    /* 左上：电量（遥控 / 机载） */
    s_bat_body = ui_outline(s_main, 8, 8, 34, 16, 3, C_CYAN, 2, LV_OPA_COVER);
    s_bat_fill = ui_rect(s_main, 11, 11, 20, 10, C_CYAN, 1, LV_OPA_COVER);
    s_bat_cap = ui_rect(s_main, 43, 13, 3, 6, C_CYAN, 1, LV_OPA_COVER);
    s_bat_pct = ui_label(s_main, 52, 5, "--%", &lv_font_cn16, C_CYAN);
    s_bat_src = ui_label(s_main, 8, 25, "遥控", &lv_font_cn16, C_DIM);

    /* 顶部中间：飞控链路 */
    s_link_dot = ui_rect(s_main, 106, 14, 6, 6, C_RED, 3, LV_OPA_COVER);
    s_link_lbl = ui_label_w(s_main, 116, 5, 72, "未连接", &lv_font_cn16, C_DIM,
                            LV_TEXT_ALIGN_CENTER);

    /* 右上：四旋翼 + 方位箭头（无头 / 有头） */
    ui_poly(s_main, P_ARM1, 2, C_CYAN_DIM, 2);
    ui_poly(s_main, P_ARM2, 2, C_CYAN_DIM, 2);
    s_quad_rotor[0] = ui_outline(s_main, 264, 8, 16, 16, 8, C_CYAN, 2, LV_OPA_COVER);
    s_quad_rotor[1] = ui_outline(s_main, 296, 8, 16, 16, 8, C_CYAN, 2, LV_OPA_COVER);
    s_quad_rotor[2] = ui_outline(s_main, 264, 36, 16, 16, 8, C_CYAN, 2, LV_OPA_COVER);
    s_quad_rotor[3] = ui_outline(s_main, 296, 36, 16, 16, 8, C_CYAN, 2, LV_OPA_COVER);
    s_quad_body = ui_outline(s_main, 282, 24, 12, 12, 6, C_CYAN, 2, LV_OPA_COVER);
    s_arrow_n = ui_poly(s_main, P_ARR_N, 3, C_CYAN, 2);
    s_arrow_e = ui_poly(s_main, P_ARR_E, 3, C_CYAN, 2);
    s_arrow_s = ui_poly(s_main, P_ARR_S, 3, C_CYAN, 2);
    s_arrow_w = ui_poly(s_main, P_ARR_W, 3, C_CYAN, 2);
    s_head_lbl = ui_label_w(s_main, 268, 56, 44, "无头", &lv_font_cn16, C_CYAN,
                            LV_TEXT_ALIGN_RIGHT);

    /* 中间：锁 */
    s_lock_body = ui_rect(s_main, 129, 90, 62, 46, lv_color_hex(0x0A1622), 8, LV_OPA_COVER);
    lv_obj_set_style_border_width(s_lock_body, 3, 0);
    lv_obj_set_style_border_color(s_lock_body, C_AMBER, 0);
    s_lock_shackle = lv_arc_create(s_main);
    lv_obj_set_size(s_lock_shackle, 44, 44);
    lv_obj_set_pos(s_lock_shackle, 138, 68);
    ui_arc_setup(s_lock_shackle, 5, C_AMBER);
    lv_arc_set_angles(s_lock_shackle, 180, 360);

    s_lock_hole = ui_rect(s_main, 154, 102, 12, 12, C_AMBER, 6, LV_OPA_COVER);
    s_lock_stem = ui_rect(s_main, 158, 112, 4, 10, C_AMBER, 2, LV_OPA_COVER);
    s_lock_lbl = ui_label_w(s_main, 100, 142, 120, "已上锁", &lv_font_cn16, C_AMBER,
                            LV_TEXT_ALIGN_CENTER);

    /* 解锁/上锁进度弧（顶部 140° 量程） */
    s_arm_arc = lv_arc_create(s_main);
    lv_obj_set_size(s_arm_arc, 112, 112);
    lv_obj_set_pos(s_arm_arc, 104, 36);
    ui_arc_setup(s_arm_arc, 4, C_CYAN);
    lv_arc_set_angles(s_arm_arc, 200, 200);
    lv_obj_add_flag(s_arm_arc, LV_OBJ_FLAG_HIDDEN);

    /* 左下：速度 */
    s_spd_bar[0] = ui_rect(s_main, 8, 173, 5, 7, C_CYAN, 1, LV_OPA_COVER);
    s_spd_bar[1] = ui_rect(s_main, 15, 169, 5, 11, C_CYAN, 1, LV_OPA_COVER);
    s_spd_bar[2] = ui_rect(s_main, 22, 165, 5, 15, C_CYAN, 1, LV_OPA_COVER);
    s_spd_lbl = ui_label(s_main, 32, 162, "低速", &lv_font_cn16, C_CYAN);

    /* 右下：飞行模式 */
    s_mode_lbl = ui_label_w(s_main, 200, 162, 112, "悬停", &lv_font_cn16, C_BLUE,
                            LV_TEXT_ALIGN_RIGHT);

    /* 底部提示（同时也是临时提示行） */
    s_hint_lbl = ui_label_w(s_main, 0, 174, 320, "摇杆解锁", &lv_font_cn16, C_DIM,
                            LV_TEXT_ALIGN_CENTER);

    /* 底部：激光测距 */
    ui_rect(s_main, 10, 202, 6, 12, lv_color_hex(0x084B5E), 2, LV_OPA_COVER);
    ui_poly(s_main, P_LASER_BEAM, 2, C_AMBER, 1);
    ui_label(s_main, 32, 191, "激光", &lv_font_cn16, C_DIM);
    s_laser_val = ui_label(s_main, 32, 206, "000", &lv_font_num26, C_AMBER);
    s_laser_unit = ui_label(s_main, 84, 216, "mm", &lv_font_cn16, C_DIM);

    /* 底部：气压计 */
    ui_outline(s_main, 172, 202, 12, 12, 6, C_BLUE, 1, LV_OPA_COVER);
    ui_poly(s_main, P_BARO_NEEDLE, 2, C_BLUE, 1);
    ui_label(s_main, 190, 191, "气压", &lv_font_cn16, C_DIM);
    s_baro_val = ui_label(s_main, 190, 206, "----hPa", &lv_font_cn16, C_BLUE);
    s_baro_temp = ui_label_w(s_main, 276, 206, 36, "--C", &lv_font_cn16, C_DIM,
                             LV_TEXT_ALIGN_RIGHT);

    main_refresh_state();
}

/* ---------------- 主界面刷新 ---------------- */
static void laser_apply(void)
{
    static int last_mode = -1;
    static int last_mm = -1;
    int mode;
    int mm = 0;

    if (!s_laser) {
        mode = 0;
    } else {
        uint16_t laser_mm;
        uint8_t st;
        bool ok;
        FC_Link_GetLaser(&laser_mm, &st, &ok);
        if (ok && st == 0) {
            mode = 2;
            mm = laser_mm;
        } else {
            mode = 1;
        }
    }

    if (mode == last_mode && mm == last_mm) {
        return;
    }
    last_mode = mode;
    last_mm = mm;

    if (mode == 0) {
        lv_label_set_text(s_laser_val, "OFF");
        lv_obj_set_style_text_color(s_laser_val, C_DIM, 0);
        lv_obj_set_style_text_color(s_laser_unit, C_DIM, 0);
    } else if (mode == 1) {
        lv_label_set_text(s_laser_val, "---");
        lv_obj_set_style_text_color(s_laser_val, C_CYAN_DIM, 0);
        lv_obj_set_style_text_color(s_laser_unit, C_DIM, 0);
    } else {
        lv_label_set_text_fmt(s_laser_val, "%03u", (unsigned)mm);
        lv_obj_set_style_text_color(s_laser_val, C_AMBER, 0);
        lv_obj_set_style_text_color(s_laser_unit, C_AMBER, 0);
    }
}

static void baro_apply(void)
{
    static int last_pa = -1;
    static int last_temp = -999;

    int32_t pa;
    int16_t temp;
    FC_Link_GetBaro(&pa, &temp);

    if (pa == last_pa && temp == last_temp) {
        return;
    }
    last_pa = pa;
    last_temp = temp;

    if (pa <= 0) {
        lv_label_set_text(s_baro_val, "----hPa");
        lv_obj_set_style_text_color(s_baro_val, C_DIM, 0);
        lv_label_set_text(s_baro_temp, "--C");
    } else {
        lv_label_set_text_fmt(s_baro_val, "%d.%02d hPa", (int)(pa / 100), (int)(pa % 100));
        lv_obj_set_style_text_color(s_baro_val, C_BLUE, 0);
        lv_label_set_text_fmt(s_baro_temp, "%dC", (int)(temp / 10));
    }
}

/* ---------------- 摇杆手势 ---------------- */
#define STICK_TOL_LOW   500
#define STICK_TOL_HIGH  3595
#define ARM_HOLD_MS     500

static void gesture_update(const int v[ADC_CH_NUM])
{
    bool low_lx = v[ADC_STICK_LX] <= STICK_TOL_LOW;
    bool low_ly = v[ADC_STICK_LY] <= STICK_TOL_LOW;
    bool low_rx = v[ADC_STICK_RX] <= STICK_TOL_LOW;
    bool high_ly = v[ADC_STICK_LY] >= STICK_TOL_HIGH;
    bool high_ry = v[ADC_STICK_RY] >= STICK_TOL_HIGH;
    bool low_ry = v[ADC_STICK_RY] <= STICK_TOL_LOW;

    /* 解锁：左摇杆左下 + 右摇杆左上；上锁：左摇杆左上 + 右摇杆左下 */
    bool unlock_pose = low_lx && low_ly && low_rx && high_ry;
    bool lock_pose = low_lx && high_ly && low_rx && low_ry;
    bool pose = (s_arm == ARM_LOCKED) ? unlock_pose : lock_pose;

    if (!pose) {
        if (s_pose_ms) {
            s_pose_ms = 0;
            lv_obj_add_flag(s_arm_arc, LV_OBJ_FLAG_HIDDEN);
        }
        return;
    }

    s_pose_ms += 20;
    if (s_pose_ms > ARM_HOLD_MS) {
        s_pose_ms = ARM_HOLD_MS;
    }
    int p = s_pose_ms * 100 / ARM_HOLD_MS;
    lv_obj_clear_flag(s_arm_arc, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_arc_color(s_arm_arc,
                               (s_arm == ARM_LOCKED) ? C_CYAN : C_AMBER,
                               LV_PART_INDICATOR);
    lv_arc_set_angles(s_arm_arc, 200, (uint16_t)(200 + 140 * p / 100));

    if (s_pose_ms >= ARM_HOLD_MS) {
        s_pose_ms = 0;
        lv_obj_add_flag(s_arm_arc, LV_OBJ_FLAG_HIDDEN);
        s_arm = (s_arm == ARM_LOCKED) ? ARM_UNLOCKED : ARM_LOCKED;
        s_manual_zero = (s_arm == ARM_UNLOCKED && s_fmode == FMODE_MANUAL);
        s_land_cmd_us = 0;          /* 手动上锁/解锁优先，取消降落自动回锁 */

        if (s_arm == ARM_UNLOCKED) {
            static const uint16_t pat[] = {70, 50, 70};
            BEEP_Play(pat, 3);
            toast("已解锁", C_GREEN);
        } else {
            BEEP_Beep(160);
            toast("已上锁", C_AMBER);
        }
        main_refresh_state();
    }
}

/* ---------------- 主界面周期刷新 ---------------- */
static void main_tick(const int v[ADC_CH_NUM])
{
    static int cnt;

    cnt++;

    if ((cnt % 25) == 0) {          /* 500ms */
        int mv = ADC_ReadBatteryMv();
        if (mv > 1500) {
            s_remote_mv = (s_remote_mv == 0) ? mv : (s_remote_mv * 3 + mv) / 4;
            s_remote_pct = lipo_percent(s_remote_mv);
        }
        uint16_t fmv;
        uint8_t fpct;
        bool fvalid;
        FC_Link_GetBattery(&fmv, &fpct, &fvalid);
        s_fc_bat_mv = fmv;
        s_fc_bat_pct = fpct;
        s_fc_bat_valid = fvalid;
        battery_apply();
        link_apply();
        baro_apply();
    }
    if ((cnt % 5) == 0) {           /* 100ms */
        laser_apply();
    }

    gesture_update(v);

    if (s_toast_us != 0 && esp_timer_get_time() > s_toast_us) {
        s_toast_us = 0;
        hint_apply();
    }
}

/* ---------------- 控制帧 ---------------- */
static int axis_map(int raw, int center, int scale)
{
    int d = raw - center;
    if (d > -40 && d < 40) {
        return 0;
    }
    int out = d * 500 / 2047;
    out = out * scale / 100;
    if (out > 500) out = 500;
    if (out < -500) out = -500;
    return out;
}

/* 油门摇杆：以校准中点为 500，满行程 ±500，夹到 0..1000。
 * 定高模式里 500 就是"保持高度"，往上目标升高、往下目标降低。 */
static uint16_t throttle_center(int raw, int center)
{
    int v = 500 + (raw - center) * 500 / 2048;

    if (v < 0) v = 0;
    if (v > 1000) v = 1000;
    return (uint16_t)v;
}

static void control_tx(const int v[ADC_CH_NUM])
{
    fc_control_t c = {0};

    c.arm = (s_arm == ARM_UNLOCKED) ? 1 : 0;
    c.mode = (uint8_t)s_fmode;
    c.headless = s_headless ? 1 : 0;
    c.speed = (uint8_t)s_speed;
    c.laser = s_laser ? 1 : 0;
    c.trim_pitch = s_trim_pitch;
    c.trim_roll = s_trim_roll;

    /* 解锁后不管停在哪个页面都持续发送摇杆值：
     * 按 IO45 切到传感器页只是看数据，不能把油门/摇杆清 0 而打断飞行 */
    if (s_arm == ARM_UNLOCKED && s_pose_ms == 0) {
        /* 左摇杆上下 = 定高模式的升降（中位 500 不动），左右 = 偏航；
         * 右摇杆 = 前后左右。
         * 摇杆量按满量程发，低/中/高只把档位带给飞控，由飞控按档位限幅
         * （最大倾角 / 最大偏航角速度），避免两端各缩放一次。 */
        uint16_t thr = throttle_center(v[ADC_STICK_LY], s_center.left_y);
        if (s_fmode == FMODE_MANUAL && s_manual_zero) {
            /* 手动模式一键“起飞”只解锁，不自动转电机：
             * 油门必须先回到最低附近，之后推杆才真正输出 */
            if (thr <= 20) {
                s_manual_zero = false;
            } else {
                thr = 0;
            }
        }
        c.throttle = thr;
        c.yaw = (int16_t)axis_map(v[ADC_STICK_LX], s_center.left_x, 100);
        c.pitch = (int16_t)axis_map(v[ADC_STICK_RY], s_center.right_y, 100);
        c.roll = (int16_t)axis_map(v[ADC_STICK_RX], s_center.right_x, 100);
    }

    FC_Link_SetControl(&c);
}

/* ================================================================== */
/*                          开机动画 / 关机                            */
/* ================================================================== */

static void set_opa(lv_obj_t *obj, int opa)
{
    if (opa < 0) opa = 0;
    if (opa > 255) opa = 255;
    lv_obj_set_style_opa(obj, (lv_opa_t)opa, 0);
}

static void boot_create(void)
{
    s_boot_screen = screen_new(lv_color_hex(0x03050A));

    s_boot_ring1 = ui_outline(s_boot_screen, 76, 20, 168, 168, 84, C_CYAN_DIM, 1, LV_OPA_COVER);
    s_boot_ring2 = ui_outline(s_boot_screen, 90, 34, 140, 140, 70, lv_color_hex(0x123A55), 1,
                              LV_OPA_COVER);

    s_boot_arc_a = lv_arc_create(s_boot_screen);
    lv_obj_set_size(s_boot_arc_a, 168, 168);
    lv_obj_set_pos(s_boot_arc_a, 76, 20);
    ui_arc_setup(s_boot_arc_a, 3, C_CYAN);
    lv_arc_set_angles(s_boot_arc_a, 0, 80);

    s_boot_arc_b = lv_arc_create(s_boot_screen);
    lv_obj_set_size(s_boot_arc_b, 140, 140);
    lv_obj_set_pos(s_boot_arc_b, 90, 34);
    ui_arc_setup(s_boot_arc_b, 2, C_BLUE);
    lv_arc_set_angles(s_boot_arc_b, 280, 340);

    for (int i = 0; i < 12; i++) {
        s_boot_tick[i] = ui_rect(s_boot_screen,
                                 BOOT_TICK_XY[i][0] - 1, BOOT_TICK_XY[i][1] - 1,
                                 3, 3, C_CYAN_DIM, 1, LV_OPA_COVER);
    }

    s_boot_arm[0] = ui_poly(s_boot_screen, P_BOOT_ARM1, 2, C_CYAN_DIM, 2);
    s_boot_arm[1] = ui_poly(s_boot_screen, P_BOOT_ARM2, 2, C_CYAN_DIM, 2);
    s_boot_rotor[0] = ui_outline(s_boot_screen, 121, 64, 18, 18, 9, C_CYAN, 2, LV_OPA_COVER);
    s_boot_rotor[1] = ui_outline(s_boot_screen, 181, 64, 18, 18, 9, C_CYAN, 2, LV_OPA_COVER);
    s_boot_rotor[2] = ui_outline(s_boot_screen, 121, 124, 18, 18, 9, C_CYAN, 2, LV_OPA_COVER);
    s_boot_rotor[3] = ui_outline(s_boot_screen, 181, 124, 18, 18, 9, C_CYAN, 2, LV_OPA_COVER);
    s_boot_body = ui_outline(s_boot_screen, 147, 91, 26, 26, 13, C_CYAN, 2, LV_OPA_COVER);

    s_boot_scan = ui_rect(s_boot_screen, 0, 20, 320, 2, C_CYAN, 1, LV_OPA_40);

    s_boot_title = ui_label_w(s_boot_screen, 0, 190, 320, "四轴遥控器", &lv_font_cn16, C_TEXT,
                              LV_TEXT_ALIGN_CENTER);
    s_boot_sub = ui_label(s_boot_screen, 10, 8, "V1.0", &lv_font_cn16, C_DIM);
    s_boot_status = ui_label(s_boot_screen, 10, 208, "系统自检", &lv_font_cn16, C_CYAN);
    s_boot_pct = ui_label_w(s_boot_screen, 240, 208, 70, "0%", &lv_font_cn16, C_CYAN,
                            LV_TEXT_ALIGN_RIGHT);

    s_boot_bar = lv_bar_create(s_boot_screen);
    lv_obj_set_size(s_boot_bar, 320, 2);
    lv_obj_set_pos(s_boot_bar, 0, 230);
    lv_bar_set_range(s_boot_bar, 0, 100);
    lv_bar_set_value(s_boot_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_radius(s_boot_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_boot_bar, lv_color_hex(0x0A1B2A), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_boot_bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_boot_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(s_boot_bar, 0, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_boot_bar, C_CYAN, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(s_boot_bar, LV_OPA_COVER, LV_PART_INDICATOR);

    s_boot_flash = ui_rect(s_boot_screen, 0, 0, 320, 240, lv_color_hex(0xFFFFFF), 0,
                           LV_OPA_TRANSP);
}

static void boot_start(void)
{
    timer_stop(&s_boot_timer);

    s_boot_t = 0;
    s_boot_pct_val = 0;
    s_boot_stage = -1;
    s_boot_ticks_on = 0;
    s_boot_pct_ui = 0;

    lv_bar_set_value(s_boot_bar, 0, LV_ANIM_OFF);
    lv_label_set_text(s_boot_pct, "0%");
    lv_label_set_text(s_boot_status, "系统自检");
    lv_obj_set_style_opa(s_boot_flash, LV_OPA_TRANSP, 0);
    lv_obj_set_pos(s_boot_scan, 0, 20);

    for (int i = 0; i < 12; i++) {
        lv_obj_set_style_bg_color(s_boot_tick[i], C_CYAN_DIM, 0);
    }
    set_opa(s_boot_ring1, 0);
    set_opa(s_boot_ring2, 0);
    set_opa(s_boot_arc_a, 0);
    set_opa(s_boot_arc_b, 0);
    set_opa(s_boot_arm[0], 0);
    set_opa(s_boot_arm[1], 0);
    set_opa(s_boot_rotor[0], 0);
    set_opa(s_boot_rotor[1], 0);
    set_opa(s_boot_rotor[2], 0);
    set_opa(s_boot_rotor[3], 0);
    set_opa(s_boot_body, 0);
    set_opa(s_boot_title, 0);
    set_opa(s_boot_sub, 0);
    set_opa(s_boot_scan, 0);

    lv_scr_load(s_boot_screen);
    s_boot_timer = lv_timer_create(boot_tick, 20, NULL);
}

static void boot_tick(lv_timer_t *t)
{
    (void)t;
    s_boot_t += 20;
    int ms = s_boot_t;

    /* 环与旋转弧淡入 */
    int fade = (ms < 300) ? ms * 255 / 300 : 255;
    static int last_fade = -1;
    if (fade != last_fade) {
        last_fade = fade;
        set_opa(s_boot_ring1, fade);
        set_opa(s_boot_ring2, fade);
        set_opa(s_boot_arc_a, fade);
        set_opa(s_boot_arc_b, fade);
    }

    int a = (ms / 3) % 360;
    int e = (a + 80) % 360;
    lv_arc_set_angles(s_boot_arc_a, (uint16_t)a, (uint16_t)e);

    int b = (360 - (ms / 5) % 360) % 360;
    int b2 = (b + 55) % 360;
    lv_arc_set_angles(s_boot_arc_b, (uint16_t)b, (uint16_t)b2);

    /* 刻度逐点点亮 */
    int lit = (ms - 400) / 70;
    if (lit > 12) lit = 12;
    if (lit < 0) lit = 0;
    while (s_boot_ticks_on < lit) {
        lv_obj_set_style_bg_color(s_boot_tick[s_boot_ticks_on], C_CYAN, 0);
        s_boot_ticks_on++;
    }

    /* 四旋翼标志淡入 */
    int qf = (ms < 500) ? 0 : (ms < 900 ? (ms - 500) * 255 / 400 : 255);
    static int last_qf = -1;
    if (qf != last_qf) {
        last_qf = qf;
        set_opa(s_boot_arm[0], qf);
        set_opa(s_boot_arm[1], qf);
        set_opa(s_boot_rotor[0], qf);
        set_opa(s_boot_rotor[1], qf);
        set_opa(s_boot_rotor[2], qf);
        set_opa(s_boot_rotor[3], qf);
        set_opa(s_boot_body, qf);
    }

    /* 扫描线 */
    if (ms > 200) {
        int p = ((ms - 200) % 1400) * 168 / 1400;
        lv_obj_set_y(s_boot_scan, 20 + p);
        set_opa(s_boot_scan, 90);
    }

    /* 标题淡入 */
    set_opa(s_boot_title, ms < 600 ? 0 : (ms < 900 ? (ms - 600) * 255 / 300 : 255));
    set_opa(s_boot_sub, ms < 600 ? 0 : 200);

    /* 进度与状态 */
    if (ms >= 1200) {
        int pct = (ms - 1200) * 100 / 900;
        if (pct > 100) pct = 100;
        if (pct != s_boot_pct_val) {
            s_boot_pct_val = pct;
            lv_bar_set_value(s_boot_bar, pct, LV_ANIM_OFF);
            if ((uint8_t)pct != s_boot_pct_ui) {
                s_boot_pct_ui = (uint8_t)pct;
                lv_label_set_text_fmt(s_boot_pct, "%d%%", pct);
            }
        }
    }
    int stage = (ms < 900) ? 0 : (ms < 1500) ? 1 : (ms < 2100) ? 2 : 3;
    if (stage != s_boot_stage) {
        static const char *st[] = {"系统自检", "射频链路", "传感器校准", "准备就绪"};
        s_boot_stage = stage;
        lv_label_set_text(s_boot_status, st[stage]);
    }

    if (ms >= 2150) {
        set_opa(s_boot_flash, 50);
    }

    if (ms >= 2280) {
        timer_stop(&s_boot_timer);
        set_opa(s_boot_flash, 0);
        s_pwr = PWR_ON;
        s_page = PAGE_MAIN;
        main_refresh_state();
        lv_scr_load_anim(s_main, LV_SCR_LOAD_ANIM_FADE_ON, 250, 0, false);
        ESP_LOGI(TAG, "开机完成");
    }
}

static void off_screen_create(void)
{
    s_off_screen = screen_new(lv_color_hex(0x000000));
}

static void msg_screen_create(void)
{
    s_msg_screen = screen_new(C_BG);

    ui_label_w(s_msg_screen, 0, 96, 320, "正在关机", &lv_font_cn16, C_TEXT,
               LV_TEXT_ALIGN_CENTER);

    s_msg_bar = lv_bar_create(s_msg_screen);
    lv_obj_set_size(s_msg_bar, 180, 4);
    lv_obj_set_pos(s_msg_bar, 70, 126);
    lv_bar_set_range(s_msg_bar, 0, 100);
    lv_bar_set_value(s_msg_bar, 0, LV_ANIM_OFF);
    lv_obj_set_style_radius(s_msg_bar, 2, LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_msg_bar, lv_color_hex(0x1C2432), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_msg_bar, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_msg_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(s_msg_bar, 2, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_msg_bar, C_CYAN, LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(s_msg_bar, LV_OPA_COVER, LV_PART_INDICATOR);
}

static void timer_stop(lv_timer_t **t)
{
    if (*t != NULL) {
        lv_timer_del(*t);
        *t = NULL;
    }
}

static void enter_standby(void)
{
    lv_scr_load(s_off_screen);
    LCD_BLK_L;
    if (lcd_panel != NULL) {
        esp_lcd_panel_disp_on_off(lcd_panel, false);
    }
    s_pwr = PWR_OFF;
    power_latch_set(false);
    ESP_LOGI(TAG, "已进入关机状态");
}

static void settings_defaults(void)
{
    s_arm = ARM_LOCKED;
    s_manual_zero = false;
    s_fmode = FMODE_HOVER;
    s_speed = SPEED_LOW;
    s_headless = true;
    s_laser = true;
    s_trim_pitch = 0;
    s_trim_roll = 0;
    s_pose_ms = 0;
    s_toast_us = 0;
    s_menu_sel = 0;
    s_center.left_x = 2048;
    s_center.left_y = 2048;
    s_center.right_x = 2048;
    s_center.right_y = 2048;
}

static void msg_timer_cb(lv_timer_t *t)
{
    (void)t;
    s_msg_pct += 4;
    if (s_msg_pct >= 100) {
        timer_stop(&s_msg_timer);
        enter_standby();
        return;
    }
    if (s_msg_bar != NULL) {
        lv_bar_set_value(s_msg_bar, s_msg_pct, LV_ANIM_OFF);
    }
}

static void power_on(void)
{
    s_pwr = PWR_BOOTING;
    power_latch_set(true);
    settings_defaults();
    ESP_LOGI(TAG, "电源键长按2秒，开始开机");
    BEEP_Beep(80);

    timer_stop(&s_msg_timer);
    if (lcd_panel != NULL) {
        esp_lcd_panel_disp_on_off(lcd_panel, true);
    }
    LCD_BLK_H;

    boot_start();
}

static void power_off(void)
{
    s_pwr = PWR_SHUTTING;
    LED0_OFF();
    LED1_OFF();
    if (Video_IsActive()) {
        Video_Stop();
        FC_Link_CameraStop();
    }
    ESP_LOGI(TAG, "电源键长按1秒，开始关机");
    BEEP_Beep(120);

    s_msg_pct = 0;
    timer_stop(&s_msg_timer);
    if (s_msg_bar != NULL) {
        lv_bar_set_value(s_msg_bar, 0, LV_ANIM_OFF);
    }
    lv_scr_load(s_msg_screen);
    s_msg_timer = lv_timer_create(msg_timer_cb, 25, NULL);
}

static void system_reset(void)
{
    ESP_LOGW(TAG, "IO42 + IO15 长按2秒，恢复出厂设置");
    BEEP_Beep(200);
    if (Video_IsActive()) {
        Video_Stop();
        FC_Link_CameraStop();
    }
    FC_Link_SendCommand(FC_CMD_ESTOP);
    settings_defaults();
    s_pwr = PWR_BOOTING;
    boot_start();
}

/* ================================================================== */
/*                          微调 / 菜单 / 传感器                        */
/* ================================================================== */

static const lv_point_t P_CAL_H[] = {{178, 84}, {294, 84}};
static const lv_point_t P_CAL_V[] = {{236, 26}, {236, 142}};

/* ---------------- 微调页 ---------------- */
static void trim_refresh(void)
{
    lv_label_set_text_fmt(s_trim_pitch_lbl, "前后 %+d", s_trim_pitch);
    lv_label_set_text_fmt(s_trim_roll_lbl, "左右 %+d", s_trim_roll);

    int dx = s_trim_roll * 5 / 2;
    int dy = -(s_trim_pitch * 5 / 2);
    if (dx > 50) dx = 50;
    if (dx < -50) dx = -50;
    if (dy > 50) dy = 50;
    if (dy < -50) dy = -50;
    lv_obj_set_pos(s_trim_dot, 160 + dx - 7, 108 + dy - 7);
}

static void trim_create(void)
{
    s_trim_screen = screen_new(C_BG);

    ui_poly(s_trim_screen, P_GRID_V2, 2, C_GRID, 1);
    ui_poly(s_trim_screen, P_GRID_V4, 2, C_GRID, 1);
    ui_poly(s_trim_screen, P_GRID_H1, 2, C_GRID, 1);
    ui_poly(s_trim_screen, P_GRID_H3, 2, C_GRID, 1);

    ui_label(s_trim_screen, 10, 4, "微调", &lv_font_cn16, C_CYAN);
    ui_label_w(s_trim_screen, 60, 4, 250, "IO17前 IO18后 IO0左 IO8右", &lv_font_cn16, C_DIM,
               LV_TEXT_ALIGN_RIGHT);

    ui_outline(s_trim_screen, 100, 48, 120, 120, 60, C_CYAN_DIM, 1, LV_OPA_COVER);
    ui_poly(s_trim_screen, P_CROSS_H, 2, C_LINE, 1);
    ui_poly(s_trim_screen, P_CROSS_V, 2, C_LINE, 1);
    ui_poly(s_trim_screen, P_CROSS_D1, 2, C_GRID, 1);
    ui_poly(s_trim_screen, P_CROSS_D2, 2, C_GRID, 1);

    s_trim_dot = ui_rect(s_trim_screen, 153, 101, 14, 14, C_AMBER, 7, LV_OPA_COVER);

    s_trim_pitch_lbl = ui_label(s_trim_screen, 10, 176, "前后 +0", &lv_font_cn16, C_AMBER);
    s_trim_roll_lbl = ui_label(s_trim_screen, 10, 196, "左右 +0", &lv_font_cn16, C_AMBER);
    s_trim_hint = ui_label_w(s_trim_screen, 0, 218, 320, "IO15保存 IO16返回", &lv_font_cn16,
                             C_DIM, LV_TEXT_ALIGN_CENTER);

    trim_refresh();
}

/* ---------------- 菜单页 ---------------- */
static const char *const MENU_TEXT[MENU_NUM] = {
    "摇杆校准", "微调", "传感器", "飞行模式",
    "速度档位", "无头模式", "激光测距", "摄像头",
};

static const char *menu_value_text(int idx)
{
    static const char *const fmode_txt[3] = {"悬停", "定高", "手动"};
    static const char *const speed_txt[3] = {"低速", "中速", "高速"};

    switch (idx) {
    case 3: return fmode_txt[s_fmode];
    case 4: return speed_txt[s_speed];
    case 5: return s_headless ? "无头" : "有头";
    case 6: return s_laser ? "开" : "关";
    default: return ">";
    }
}

static void menu_refresh(void)
{
    for (int i = 0; i < MENU_NUM; i++) {
        bool sel = (i == s_menu_sel);
        lv_obj_set_style_bg_color(s_menu_item[i],
                                  sel ? lv_color_hex(0x0E2C3C) : lv_color_hex(0x0A111C), 0);
        lv_obj_set_style_border_width(s_menu_item[i], sel ? 2 : 0, 0);
        lv_obj_set_style_bg_color(s_menu_icon[i], sel ? C_CYAN : C_DIM, 0);
        lv_obj_set_style_text_color(s_menu_text[i], sel ? C_TEXT : C_DIM, 0);
        lv_label_set_text(s_menu_val[i], menu_value_text(i));
        lv_obj_set_style_text_color(s_menu_val[i], sel ? C_CYAN : C_DIM, 0);
    }
}

static void menu_create(void)
{
    s_menu_screen = screen_new(C_BG);
    ui_label(s_menu_screen, 10, 4, "菜单", &lv_font_cn16, C_CYAN);

    for (int i = 0; i < MENU_NUM; i++) {
        lv_obj_t *bg = ui_rect(s_menu_screen, 8, 26 + i * 23, 304, 21,
                               lv_color_hex(0x0A111C), 4, LV_OPA_COVER);
        lv_obj_set_style_border_side(bg, LV_BORDER_SIDE_LEFT, 0);
        lv_obj_set_style_border_color(bg, C_CYAN, 0);

        s_menu_item[i] = bg;
        s_menu_icon[i] = ui_rect(bg, 8, 6, 9, 9, C_DIM, 2, LV_OPA_COVER);
        s_menu_text[i] = ui_label(bg, 24, 2, MENU_TEXT[i], &lv_font_cn16, C_TEXT);
        s_menu_val[i] = ui_label_w(bg, 180, 2, 110, ">", &lv_font_cn16, C_DIM,
                                   LV_TEXT_ALIGN_RIGHT);
    }

    ui_label_w(s_menu_screen, 0, 216, 320, "IO17上 IO18下 IO15确定 IO16返回", &lv_font_cn16,
               C_DIM, LV_TEXT_ALIGN_CENTER);

    s_menu_sel = 0;
    menu_refresh();
}

/* ---------------- 传感器页 ---------------- */
static void sensors_tick(const int v[ADC_CH_NUM])
{
    static int cnt;
    if (++cnt < 5) {
        return;
    }
    cnt = 0;

    lv_label_set_text_fmt(s_sen_lbl[0], "左摇杆 X:%4d Y:%4d", v[ADC_STICK_LX], v[ADC_STICK_LY]);
    lv_label_set_text_fmt(s_sen_lbl[1], "右摇杆 X:%4d Y:%4d", v[ADC_STICK_RX], v[ADC_STICK_RY]);

    int16_t gx, gy, gz;
    FC_Link_GetGyro(&gx, &gy, &gz);
    lv_label_set_text_fmt(s_sen_lbl[2], "陀螺 X:%5d Y:%5d Z:%5d", gx, gy, gz);

    int8_t ar, ap;
    bool aok;
    FC_Link_GetAttitude(&ar, &ap, &aok);
    if (aok) {
        lv_label_set_text_fmt(s_sen_lbl[3], "ATT R:%4d P:%4d", ar, ap);
    } else {
        lv_label_set_text(s_sen_lbl[3], "ATT ----");
    }

    uint16_t mm;
    uint8_t st;
    bool ok;
    FC_Link_GetLaser(&mm, &st, &ok);
    if (!s_laser) {
        lv_label_set_text(s_sen_lbl[4], "激光 OFF");
    } else if (ok && st == 0) {
        lv_label_set_text_fmt(s_sen_lbl[4], "激光 %umm st:%u", mm, st);
    } else {
        lv_label_set_text(s_sen_lbl[4], "激光 ----");
    }

    int32_t pa;
    int16_t temp;
    FC_Link_GetBaro(&pa, &temp);
    if (pa > 0) {
        lv_label_set_text_fmt(s_sen_lbl[5], "气压 %d.%02dhPa %dC",
                              (int)(pa / 100), (int)(pa % 100), (int)(temp / 10));
    } else {
        lv_label_set_text(s_sen_lbl[5], "气压 ----");
    }

    lv_label_set_text_fmt(s_sen_lbl[6], "链路 %s %lu帧/s",
                          FC_Link_IsUp() ? "已连接" : "未连接",
                          (unsigned long)FC_Link_GetGyroRate());

    int mv = ADC_ReadBatteryMv();
    if (mv > 1500) {
        s_remote_mv = (s_remote_mv == 0) ? mv : (s_remote_mv * 3 + mv) / 4;
        s_remote_pct = lipo_percent(s_remote_mv);
    }
    lv_label_set_text_fmt(s_sen_lbl[7], "遥控 %d.%dV %d%%",
                          s_remote_mv / 1000, (s_remote_mv % 1000) / 100, s_remote_pct);

    uint16_t fmv;
    uint8_t fpct;
    bool fvalid;
    FC_Link_GetBattery(&fmv, &fpct, &fvalid);
    if (fvalid) {
        lv_label_set_text_fmt(s_sen_lbl[8], "机载 %d.%dV %u%%",
                              fmv / 1000, (fmv % 1000) / 100, fpct);
    } else {
        lv_label_set_text(s_sen_lbl[8], "机载 ----");
    }

    uint8_t mot[4];
    bool mvalid;
    FC_Link_GetMotors(mot, &mvalid);
    if (mvalid) {
        lv_label_set_text_fmt(s_sen_lbl[9], "电机 M1:%u M2:%u M3:%u M4:%u",
                              mot[0], mot[1], mot[2], mot[3]);
    } else {
        lv_label_set_text(s_sen_lbl[9], "电机 ----");
    }
}

static void sensors_create(void)
{
    s_sensor_screen = screen_new(C_BG);
    ui_label(s_sensor_screen, 8, 2, "传感器数据", &lv_font_cn16, C_CYAN);

    for (int i = 0; i < 10; i++) {
        s_sen_lbl[i] = ui_label(s_sensor_screen, 8, 22 + i * 20, "----", &lv_font_cn16, C_TEXT);
    }
    ui_label_w(s_sensor_screen, 0, 218, 312, "IO16返回", &lv_font_cn16, C_DIM,
               LV_TEXT_ALIGN_RIGHT);
}

/* ---------------- 摇杆校准页 ---------------- */
static void calib_tick(const int v[ADC_CH_NUM])
{
    static int cnt;

    int dx = (v[ADC_STICK_LX] - 2048) * 50 / 2048;
    int dy = -(v[ADC_STICK_LY] - 2048) * 50 / 2048;
    lv_obj_set_pos(s_cal_dot, 236 + dx - 6, 84 + dy - 6);

    if (++cnt < 5) {
        return;
    }
    cnt = 0;

    lv_label_set_text_fmt(s_cal_lbl[0], "左 X: %4d", v[ADC_STICK_LX]);
    lv_label_set_text_fmt(s_cal_lbl[1], "左 Y: %4d", v[ADC_STICK_LY]);
    lv_label_set_text_fmt(s_cal_lbl[2], "右 X: %4d", v[ADC_STICK_RX]);
    lv_label_set_text_fmt(s_cal_lbl[3], "右 Y: %4d", v[ADC_STICK_RY]);
}

static void calib_save(void)
{
    int v[ADC_CH_NUM];
    ADC_ReadAll(v);
    s_center.left_x = v[ADC_STICK_LX];
    s_center.left_y = v[ADC_STICK_LY];
    s_center.right_x = v[ADC_STICK_RX];
    s_center.right_y = v[ADC_STICK_RY];

    lv_label_set_text(s_cal_tip, "已保存中点");
    lv_obj_set_style_text_color(s_cal_tip, C_GREEN, 0);
    BEEP_Beep(60);
    ESP_LOGI(TAG, "center saved: L(%d,%d) R(%d,%d)",
             s_center.left_x, s_center.left_y, s_center.right_x, s_center.right_y);
}

static void calib_create(void)
{
    s_calib_screen = screen_new(C_BG);
    ui_label(s_calib_screen, 8, 2, "摇杆校准", &lv_font_cn16, C_CYAN);

    for (int i = 0; i < 4; i++) {
        s_cal_lbl[i] = ui_label(s_calib_screen, 8, 26 + i * 20, "----", &lv_font_cn16, C_TEXT);
    }

    ui_outline(s_calib_screen, 176, 24, 120, 120, 8, C_GREEN, 1, LV_OPA_COVER);
    ui_poly(s_calib_screen, P_CAL_H, 2, C_LINE, 1);
    ui_poly(s_calib_screen, P_CAL_V, 2, C_LINE, 1);
    s_cal_dot = ui_rect(s_calib_screen, 230, 78, 12, 12, C_RED, 6, LV_OPA_COVER);

    s_cal_tip = ui_label(s_calib_screen, 8, 160, "IO15保存 IO16返回", &lv_font_cn16, C_DIM);
}

/* ================================================================== */
/*                      页面切换 / 按键 / 初始化                        */
/* ================================================================== */

static void camera_enter(void)
{
    /* 不再强制上锁：进入摄像头页只是切显示，摇杆/控制帧必须继续发送。
     * 之前这里把 s_arm 改成 ARM_LOCKED，相当于一进摄像头就把飞机锁停，
     * 既影响飞行，也会让飞控进入降落流程。 */
    /* 先让本地视频页准备好，再请求飞控推流；
     * 本地 PSRAM 分配失败时不要白白占用图传带宽。 */
    Video_Start();
    if (Video_IsActive()) {
        FC_Link_CameraStart();
    }
    s_page = PAGE_VIDEO;
    lv_scr_load(Video_GetScreen());
}

static void camera_exit(void)
{
    Video_Stop();
    FC_Link_CameraStop();
    ui_show_page(s_page_before_video == PAGE_VIDEO ? PAGE_MAIN : s_page_before_video);
}

static void ui_show_page(page_t page)
{
    /* 进入摄像头页时记住来源页面，退出摄像头后回到原页面 */
    if (page == PAGE_VIDEO && s_page != PAGE_VIDEO) {
        s_page_before_video = s_page;
    }

    /* 切页时终止摇杆手势进度 */
    s_pose_ms = 0;
    lv_obj_add_flag(s_arm_arc, LV_OBJ_FLAG_HIDDEN);

    /* 切页不再自动上锁：飞到一半按 IO45 看数据不应该把飞机停掉 */
    s_page = page;

    switch (page) {
    case PAGE_MAIN:
        main_refresh_state();
        laser_apply();
        baro_apply();
        lv_scr_load(s_main);
        break;
    case PAGE_TRIM:
        trim_refresh();
        lv_scr_load(s_trim_screen);
        break;
    case PAGE_MENU:
        s_menu_sel = 0;
        menu_refresh();
        lv_scr_load(s_menu_screen);
        break;
    case PAGE_SENSORS:
        lv_scr_load(s_sensor_screen);
        break;
    case PAGE_CALIB:
        lv_label_set_text(s_cal_tip, "IO15保存 IO16返回");
        lv_obj_set_style_text_color(s_cal_tip, C_DIM, 0);
        lv_scr_load(s_calib_screen);
        break;
    case PAGE_VIDEO:
        camera_enter();
        break;
    default:
        break;
    }
}

static void menu_activate(void)
{
    switch (s_menu_sel) {
    case 0:
        ui_show_page(PAGE_CALIB);
        break;
    case 1:
        ui_show_page(PAGE_TRIM);
        break;
    case 2:
        ui_show_page(PAGE_SENSORS);
        break;
    case 3:
        /* 飞行模式只能在解锁前切换：飞行中换模式会瞬间改变高度/水平自动控制的参与程度 */
        if (s_arm != ARM_LOCKED) {
            BEEP_Beep(160);
            menu_refresh();
            break;
        }
        s_fmode = (fmode_t)((s_fmode + 1) % 3);
        s_manual_zero = false;
        BEEP_Beep(40);
        menu_refresh();
        break;
    case 4:
        s_speed = (speed_t)((s_speed + 1) % 3);
        BEEP_Beep(40);
        menu_refresh();
        break;
    case 5:
        /* 无头/有头只能在解锁前切换：飞行中换了会瞬间改变摇杆的参考系 */
        if (s_arm != ARM_LOCKED) {
            BEEP_Beep(160);
            menu_refresh();
            break;
        }
        s_headless = !s_headless;
        BEEP_Beep(40);
        head_apply();
        menu_refresh();
        break;
    case 6:
        s_laser = !s_laser;
        BEEP_Beep(40);
        menu_refresh();
        break;
    case 7:
        BEEP_Beep(40);
        ui_show_page(PAGE_VIDEO);
        break;
    default:
        break;
    }
}

/* 紧急停机：主页面和传感器页（IO45）都要能触发 */
static void do_estop(void)
{
    FC_Link_SendCommand(FC_CMD_ESTOP);
    s_arm = ARM_LOCKED;
    s_manual_zero = false;
    s_pose_ms = 0;
    s_land_cmd_us = 0;
    lv_obj_add_flag(s_arm_arc, LV_OBJ_FLAG_HIDDEN);

    static const uint16_t stop_pat[] = {120, 60, 120};
    BEEP_Play(stop_pat, 3);
    main_refresh_state();
    toast("紧急停机", C_RED);
}

static void main_key(key_event_t ev)
{
    static const char *const speed_txt[3] = {"低速", "中速", "高速"};
    static const char *const fmode_txt[3] = {"悬停", "定高", "手动"};

    switch (ev) {
    case KEY_EVENT_SPEED:
        s_speed = (speed_t)((s_speed + 1) % 3);
        BEEP_Beep(40);
        speed_apply();
        toast(speed_txt[s_speed], C_CYAN);
        break;

    case KEY_EVENT_LASER:
        BEEP_Beep(80);
        if (s_arm == ARM_UNLOCKED) {
            s_laser = !s_laser;
            toast(s_laser ? "激光打开" : "激光关闭", s_laser ? C_AMBER : C_DIM);
        } else {
            toast("激光需解锁", C_AMBER);
        }
        break;

    case KEY_EVENT_FMODE:
        BEEP_Beep(40);
        if (s_arm == ARM_LOCKED) {
            s_fmode = (fmode_t)((s_fmode + 1) % 3);
            s_manual_zero = false;
            mode_apply();
            toast(fmode_txt[s_fmode], C_BLUE);
        } else {
            toast("上锁后可调模式", C_AMBER);
        }
        break;

    case KEY_EVENT_HEAD_TOGGLE:
        BEEP_Beep(80);
        if (s_arm == ARM_LOCKED) {
            s_headless = !s_headless;
            head_apply();
            toast(s_headless ? "无头模式" : "有头模式", s_headless ? C_CYAN : C_AMBER);
        } else {
            toast("上锁后可调模式", C_AMBER);
        }
        break;

    case KEY_EVENT_OK:
    {
        /* 只有飞控固件真的在跑才允许解锁。
         * 飞控上电要 ~11s 自检：电调解锁 4s + 四轴依次自检 7.2s，这段时间
         * STM32 的 USART2 接收中断是关的（见 main.c usart2_irq_cfg），
         * 命令发出去没人收。但飞机上的 ESP32 桥早已在回 ACK，链路灯是亮的，
         * 光看 FC_Link_IsUp() 会误判。所以再用 STM32 的 20Hz 电机遥测确认：
         * 收到过电机帧才说明调度器已启动、状态机在跑。
         * 以前这里不看这些，直接切"已解锁"：命令丢了界面却变了，下一次
         * 按键实际发的是"降落"，表现就是一键起飞没反应。 */
        bool fc_ok;
        FC_Link_GetMotors(NULL, &fc_ok);
        if (!FC_Link_IsUp() || !fc_ok) {
            BEEP_Beep(200);
            toast("飞控未就绪", C_RED);
            break;
        }
        if (s_fmode == FMODE_MANUAL) {
            /* 手动模式：一键起飞只做解锁，不发 FC_CMD_TAKEOFF。
             * 解锁后油门强制 0，用户把油门推起来才转电机。 */
            if (s_arm == ARM_LOCKED) {
                s_arm = ARM_UNLOCKED;
                s_manual_zero = true;
                s_land_cmd_us = 0;
                static const uint16_t up_pat[] = {60, 40, 60};
                BEEP_Play(up_pat, 3);
                main_refresh_state();
                toast("手动已解锁，油门回底后加油", C_GREEN);
            } else {
                s_arm = ARM_LOCKED;
                s_manual_zero = false;
                s_land_cmd_us = 0;
                BEEP_Beep(120);
                main_refresh_state();
                toast("手动已上锁", C_AMBER);
            }
            break;
        }
        if (s_arm == ARM_LOCKED) {
            FC_Link_SendCommand(FC_CMD_TAKEOFF);
            s_arm = ARM_UNLOCKED;
            s_land_cmd_us = 0;
            static const uint16_t up_pat[] = {60, 40, 60};
            BEEP_Play(up_pat, 3);
            main_refresh_state();
            toast("一键起飞 200mm", C_GREEN);
        } else {
            FC_Link_SendCommand(FC_CMD_LAND);
            s_land_cmd_us = esp_timer_get_time();
            BEEP_Beep(120);
            toast("缓慢降落", C_AMBER);
        }
        break;
    }

    case KEY_EVENT_UP:      /* 紧急停机 */
        do_estop();
        break;

    case KEY_EVENT_BACK:
        ui_show_page(PAGE_TRIM);
        break;

    case KEY_EVENT_MENU:
        BEEP_Beep(80);
        ui_show_page(PAGE_MENU);
        break;

    case KEY_EVENT_SENSOR:
        BEEP_Beep(40);
        ui_show_page(PAGE_SENSORS);
        break;

    default:
        break;
    }
}

static void trim_key(key_event_t ev)
{
    bool changed = true;

    switch (ev) {
    case KEY_EVENT_UP:      /* IO17：前 */
        if (s_trim_pitch < 20) s_trim_pitch++;
        break;
    case KEY_EVENT_DOWN:    /* IO18：后 */
        if (s_trim_pitch > -20) s_trim_pitch--;
        break;
    case KEY_EVENT_SPEED:   /* IO0：左 */
        if (s_trim_roll > -20) s_trim_roll--;
        break;
    case KEY_EVENT_FMODE:   /* IO8：右 */
        if (s_trim_roll < 20) s_trim_roll++;
        break;
    case KEY_EVENT_OK:      /* 保存并返回 */
        BEEP_Beep(60);
        ui_show_page(PAGE_MAIN);
        toast("微调已保存", C_GREEN);
        return;
    case KEY_EVENT_BACK:
        ui_show_page(PAGE_MAIN);
        return;
    default:
        changed = false;
        break;
    }

    if (changed) {
        BEEP_Beep(20);
        trim_refresh();
    }
}

static void menu_key(key_event_t ev)
{
    switch (ev) {
    case KEY_EVENT_UP:
        s_menu_sel = (s_menu_sel + MENU_NUM - 1) % MENU_NUM;
        BEEP_Beep(20);
        menu_refresh();
        break;
    case KEY_EVENT_DOWN:
        s_menu_sel = (s_menu_sel + 1) % MENU_NUM;
        BEEP_Beep(20);
        menu_refresh();
        break;
    case KEY_EVENT_OK:
        BEEP_Beep(40);
        menu_activate();
        break;
    case KEY_EVENT_BACK:
        ui_show_page(PAGE_MAIN);
        break;
    default:
        break;
    }
}

/* ---------------- 按键分发 ---------------- */
static void ui_handle_key(key_event_t ev)
{
    switch (ev) {
    case KEY_EVENT_POWER_HOLD_2S:
        if (s_pwr == PWR_OFF) {
            power_on();
        }
        return;
    case KEY_EVENT_POWER_HOLD_1S:
        if (s_pwr == PWR_ON) {
            power_off();
        }
        return;
    case KEY_EVENT_RESET:
        if (s_pwr == PWR_OFF) {
            power_on();
        } else if (s_pwr == PWR_ON || s_pwr == PWR_BOOTING) {
            system_reset();
        }
        return;
    default:
        break;
    }

    if (s_pwr != PWR_ON) {
        return;
    }

    /* IO9：任何页面都可进入/退出摄像头画面，摇杆控制不受影响 */
    if (ev == KEY_EVENT_VIDEO) {
        if (s_page == PAGE_VIDEO) {
            camera_exit();
        } else {
            s_page_before_video = s_page;
            camera_enter();
        }
        return;
    }

    switch (s_page) {
    case PAGE_MAIN:
        main_key(ev);
        break;
    case PAGE_TRIM:
        trim_key(ev);
        break;
    case PAGE_MENU:
        menu_key(ev);
        break;
    case PAGE_SENSORS:
        if (ev == KEY_EVENT_BACK || ev == KEY_EVENT_SENSOR) {
            ui_show_page(PAGE_MAIN);
        } else if (ev == KEY_EVENT_UP) {
            do_estop();     /* 传感器页上 STOP 也要能急停 */
        }
        break;
    case PAGE_CALIB:
        if (ev == KEY_EVENT_OK) {
            calib_save();
        } else if (ev == KEY_EVENT_BACK) {
            ui_show_page(PAGE_MENU);
        }
        break;
    case PAGE_VIDEO:
        if (ev == KEY_EVENT_BACK) {
            camera_exit();
        } else if (ev == KEY_EVENT_OK || ev == KEY_EVENT_UP) {
            /* 看摄像头时仍允许一键起飞/降落和急停，避免必须退出画面才能操作 */
            main_key(ev);
        }
        break;
    default:
        break;
    }
}

static void ui_key_task(void *arg)
{
    (void)arg;
    while (1) {
        key_event_t ev = KEY_Scan();
        if (ev != KEY_EVENT_NONE) {
            lvgl_port_lock(portMAX_DELAY);
            ui_handle_key(ev);
            lvgl_port_unlock();
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void ui_tick(lv_timer_t *t)
{
    (void)t;
    if (s_pwr != PWR_ON) {
        return;
    }

    int v[ADC_CH_NUM];
    ADC_ReadAll(v);

    /* 一键降落 2.5s 后自动回上锁：飞控此时已完成 2s 油门斜坡并自己上锁，
     * 界面跟着回到"已上锁"，再按 IO15 才是重新起飞 */
    if (s_land_cmd_us != 0 && esp_timer_get_time() - s_land_cmd_us > LAND_RELOCK_US) {
        s_land_cmd_us = 0;
        s_arm = ARM_LOCKED;
        s_manual_zero = false;
        main_refresh_state();
    }

    if (s_page == PAGE_MAIN) {
        main_tick(v);
    } else if (s_page == PAGE_SENSORS) {
        sensors_tick(v);
    } else if (s_page == PAGE_CALIB) {
        calib_tick(v);
    }

    control_tx(v);
}

/* ---------------- 初始化 ---------------- */
void UI_Init(void)
{
    /* 电源锁存引脚先置低；电池开机时由按住的电源键维持供电 */
    power_latch_init();

    ADC_Init();

    const lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_ERROR_CHECK(lvgl_port_init(&port_cfg));

    lvgl_port_display_cfg_t disp_cfg = {
        .io_handle     = lcd_io,
        .panel_handle  = lcd_panel,
        .buffer_size   = LCD_H_RES * 20,
        .double_buffer = true,
        .hres          = LCD_H_RES,
        .vres          = LCD_V_RES,
        .monochrome    = false,
        .rotation      = {
            .swap_xy  = true,    /* 240x320 -> 横向 320x240 */
            .mirror_x = false,
            .mirror_y = true,
        },
        .flags = {
            .buff_dma = true,
        },
    };
    lv_disp_t *disp = lvgl_port_add_disp(&disp_cfg);
    if (disp == NULL) {
        ESP_LOGE(TAG, "lvgl_port_add_disp failed");
        return;
    }

    lvgl_port_lock(portMAX_DELAY);

    off_screen_create();
    boot_create();
    msg_screen_create();
    main_create();
    trim_create();
    menu_create();
    sensors_create();
    calib_create();
    Video_Init();

    settings_defaults();
    main_refresh_state();
    lv_scr_load(s_off_screen);

    s_tick_timer = lv_timer_create(ui_tick, 20, NULL);

    lvgl_port_unlock();

    /* 上电默认待机：关闭显示与背光，长按电源键 2 秒开机 */
    LCD_BLK_L;
    if (lcd_panel != NULL) {
        esp_lcd_panel_disp_on_off(lcd_panel, false);
    }
    s_pwr = PWR_OFF;

    xTaskCreate(ui_key_task, "ui_key", 3072, NULL, 4, NULL);
    ESP_LOGI(TAG, "UI ready (待机中，长按电源键2秒开机)");
}

bool UI_IsPoweredOn(void)
{
    return s_pwr == PWR_BOOTING || s_pwr == PWR_ON;
}

const ui_stick_center_t *UI_GetStickCenter(void)
{
    return &s_center;
}
