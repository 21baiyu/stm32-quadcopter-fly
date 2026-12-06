#include "led.h"

void LED_Init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << LED0_GPIO) | (1ULL << LED1_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);

    LED0_OFF();
    LED1_OFF();
}
