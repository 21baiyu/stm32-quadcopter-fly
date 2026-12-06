#include "adc.h"
#include <stdbool.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"

static const char *TAG = "adc";

#define ADC_BAT_CHANNEL   ADC_CHANNEL_1   /* IO2_ADC_BAT -> GPIO2 */
/* R3/R6 = 49.9K/49.9K 分压，恢复系数 = (49.9+49.9)/49.9 ≈ 2 */
#define ADC_BAT_DIV_NUM   999
#define ADC_BAT_DIV_DEN   499

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static bool s_inited;
static bool s_cali_ok;

/* 与 adc_stick_ch_t 一一对应。
 * 实测两个摇杆的 X/Y 是接反的（左摇杆上下动的是"左 X"，右摇杆左右动的是"右 Y"），
 * 表现是一键起飞后推左摇杆往上变成原地旋转、右摇杆往左变成后退。
 * 这里按物理方向重新对应：竖轴给 Y，横轴给 X。 */
static const adc_channel_t s_ch_map[ADC_CH_NUM] = {
    ADC_CHANNEL_6,   /* 左 X（左右）-> GPIO7 */
    ADC_CHANNEL_5,   /* 左 Y（上下）-> GPIO6 */
    ADC_CHANNEL_4,   /* 右 X（左右）-> GPIO5 */
    ADC_CHANNEL_3,   /* 右 Y（上下）-> GPIO4 */
};

void ADC_Init(void)
{
    if (s_inited) {
        return;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));

    adc_oneshot_chan_cfg_t ch_cfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    for (int i = 0; i < ADC_CH_NUM; i++) {
        ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_ch_map[i], &ch_cfg));
    }
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_BAT_CHANNEL, &ch_cfg));

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    s_cali_ok = (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) == ESP_OK);

    s_inited = true;
    ESP_LOGI(TAG, "ADC_Init done (cali %s)", s_cali_ok ? "on" : "off");
}

int ADC_Read(adc_stick_ch_t ch)
{
    if (!s_inited || ch < 0 || ch >= ADC_CH_NUM) {
        return 0;
    }
    int raw = 0;
    adc_oneshot_read(s_adc, s_ch_map[ch], &raw);
    return raw;
}

void ADC_ReadAll(int out[ADC_CH_NUM])
{
    if (out == NULL) {
        return;
    }
    for (int i = 0; i < ADC_CH_NUM; i++) {
        out[i] = ADC_Read((adc_stick_ch_t)i);
    }
}

int ADC_ReadBatteryMv(void)
{
    if (!s_inited) {
        return 0;
    }

    int raw = 0;
    if (adc_oneshot_read(s_adc, ADC_BAT_CHANNEL, &raw) != ESP_OK) {
        return 0;
    }

    int mv = 0;
    if (s_cali_ok) {
        if (adc_cali_raw_to_voltage(s_cali, raw, &mv) != ESP_OK) {
            mv = raw * 3100 / 4095;
        }
    } else {
        mv = raw * 3100 / 4095;     /* 12dB 衰减满量程约 3.1V */
    }

    return mv * ADC_BAT_DIV_NUM / ADC_BAT_DIV_DEN;
}
