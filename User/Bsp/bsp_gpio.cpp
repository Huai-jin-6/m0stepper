/**
 * @file bsp_gpio.cpp
 * @brief BSP GPIO — MSPM0 实现
 *
 * 引脚映射（SysConfig 自动生成宏）：
 *   CS  → PB6  (SPI_CS_SPI_CS0_PIN / SPI_CS_PORT)
 *   DIR → PA27 (STP_pins_Dir_PIN)
 *   LED → PA0  (LED_LED22_PIN / LED_PORT)
 */

#include "bsp_gpio.h"
#include "ti_msp_dl_config.h"

void bsp_cs_high(void)
{
    DL_GPIO_setPins(GPIOB, DL_GPIO_PIN_6);   // PB6
}

void bsp_cs_low(void)
{
    DL_GPIO_clearPins(GPIOB, DL_GPIO_PIN_6); // PB6
}

void bsp_dir_high(void)
{
    DL_GPIO_setPins(GPIOA, STP_pins_Dir_PIN);
}

void bsp_dir_low(void)
{
    DL_GPIO_clearPins(GPIOA, STP_pins_Dir_PIN);
}

void bsp_led_toggle(void)
{
    DL_GPIO_togglePins(LED_PORT, LED_LED22_PIN);
}

void bsp_delay_us(uint32_t us)
{
    /* 80MHz 下每 us ~80 个 NOP，粗略估算 */
    for (volatile uint32_t i = 0; i < us * 60; i++)
        __asm("nop");
}

int bsp_btn_ok(void)
{
    /* PB14, 内部上拉: 按下=0, 松开=1 */
    return (DL_GPIO_readPins(KEY_PORT, KEY_key_PIN) == 0) ? 0 : 1;
}

void bsp_led_on(void)
{
    DL_GPIO_clearPins(LED_PORT, LED_LED22_PIN);
}

void bsp_led_off(void)
{
    DL_GPIO_setPins(LED_PORT, LED_LED22_PIN);
}
