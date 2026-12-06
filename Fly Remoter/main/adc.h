#ifndef __ADC_H
#define __ADC_H

/* 摇杆 ADC 通道（原理图：右摇杆 GPIO4/5，左摇杆 GPIO6/7）
 * 注意：硬件上每个摇杆的 X/Y 与常规命名相反（竖轴接在"X"那一路），
 * 实际映射以 adc.c 的 s_ch_map 为准：竖轴=Y，横轴=X。 */
typedef enum {
    ADC_STICK_LX = 0,   /* 左摇杆 横轴（左右）-> GPIO7 (ADC1_CH6) */
    ADC_STICK_LY,       /* 左摇杆 竖轴（上下）-> GPIO6 (ADC1_CH5) */
    ADC_STICK_RX,       /* 右摇杆 横轴（左右）-> GPIO5 (ADC1_CH4) */
    ADC_STICK_RY,       /* 右摇杆 竖轴（上下）-> GPIO4 (ADC1_CH3) */
    ADC_CH_NUM
} adc_stick_ch_t;

void ADC_Init(void);

/* 读取指定摇杆通道，返回 0~4095 */
int ADC_Read(adc_stick_ch_t ch);

/* 一次读取四路，out 按 adc_stick_ch_t 顺序存放 */
void ADC_ReadAll(int out[ADC_CH_NUM]);

/* 遥控器电池（IO2_ADC_BAT，49.9K/49.9K 分压），返回还原后的电池电压 mV */
int ADC_ReadBatteryMv(void);

#endif
