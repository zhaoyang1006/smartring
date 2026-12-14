/*
 * bsp_led.h - RGB LED driver for the Fire "Zhizhe" (Guide) board, STM32F103VET6
 *
 * Hardware (from the Fire Zhizhe schematic, 2020-05-06):
 *   LED_R = PB5 (TIM3_CH2), LED_G = PB0 (TIM3_CH3), LED_B = PB1 (TIM3_CH4)
 *   RGBLED_5MM common pin is tied to 3V3 -> common anode, GPIO LOW = LED on
 *
 * Provides exactly the four functions the key module calls:
 *   LED_GPIO_Config(), LED_Delay_ms(), LED_NextColor(), LED_SetColor()
 *
 * NO main() in bsp_led.c.  Pure ASCII, safe with any Keil editor encoding.
 */

#ifndef __BSP_LED_H
#define __BSP_LED_H

#include <stdint.h>
#include "stm32f10x.h"

/* ---- RGB LED pins ---- */
#define LED_GPIO_PORT   GPIOB
#define LED_GPIO_CLK    RCC_APB2Periph_GPIOB
#define LED_R_PIN       GPIO_Pin_5
#define LED_G_PIN       GPIO_Pin_0
#define LED_B_PIN       GPIO_Pin_1

/* ---- Common anode: LOW level turns the LED on ---- */
#define LED_R_ON        GPIO_ResetBits(LED_GPIO_PORT, LED_R_PIN)
#define LED_R_OFF       GPIO_SetBits(LED_GPIO_PORT, LED_R_PIN)
#define LED_G_ON        GPIO_ResetBits(LED_GPIO_PORT, LED_G_PIN)
#define LED_G_OFF       GPIO_SetBits(LED_GPIO_PORT, LED_G_PIN)
#define LED_B_ON        GPIO_ResetBits(LED_GPIO_PORT, LED_B_PIN)
#define LED_B_OFF       GPIO_SetBits(LED_GPIO_PORT, LED_B_PIN)

/* ---- Public functions ---- */
void LED_GPIO_Config(void);                          /* PB5/PB0/PB1 push-pull, all off */
void LED_Delay_ms(uint32_t ms);                      /* SysTick polling delay, no interrupt */
void LED_SetColor(uint8_t r, uint8_t g, uint8_t b);  /* 1 = on, 0 = off */
void LED_NextColor(void);                            /* red -> yellow -> ... -> white -> red */
void LED_ColorCycle(uint16_t hold_ms);               /* run the 7-color sequence once */

#endif /* __BSP_LED_H */
