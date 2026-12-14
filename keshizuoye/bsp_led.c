/*
 * bsp_led.c - RGB LED driver for the Fire "Zhizhe" (Guide) board, STM32F103VET6
 * NO main() in this file.
 *
 * LED_R = PB5, LED_G = PB0, LED_B = PB1
 * Common anode: GPIO LOW = on, HIGH = off.
 *
 * Defines the four symbols the key module needs:
 *   LED_GPIO_Config(), LED_Delay_ms(), LED_NextColor(), LED_SetColor()
 *
 * No do{...}while(0) macros, no C99-only syntax: compiles cleanly with
 * Keil MDK (ARMCC / AC5 / AC6) in C90 mode as well.
 *
 * Pure ASCII, safe with any Keil editor encoding.
 */

#include "bsp_led.h"

#define LED_SYSCLK          72000000UL      /* Fire Zhizhe runs at 72 MHz */
#define LED_COLOR_COUNT     7

/* Seven colors: R, G, B. 1 = on, 0 = off */
static const uint8_t LED_COLORS[LED_COLOR_COUNT][3] = {
    {1, 0, 0},   /* red */
    {1, 1, 0},   /* yellow   = red + green */
    {0, 1, 0},   /* green */
    {0, 1, 1},   /* cyan     = green + blue */
    {0, 0, 1},   /* blue */
    {1, 0, 1},   /* magenta  = red + blue */
    {1, 1, 1}    /* white    = all three */
};

static uint8_t s_led_index = 0;

/* Polling delay on SysTick, no interrupt, safe with an existing handler */
void LED_Delay_ms(uint32_t ms)
{
    uint32_t i;

    SysTick->LOAD = (LED_SYSCLK / 1000) - 1;        /* 1 ms reload value */
    SysTick->VAL  = 0;
    SysTick->CTRL = (1 << 2) | (1 << 0);            /* core clock, enable, no IRQ */

    for (i = 0; i < ms; i++) {
        while ((SysTick->CTRL & (1 << 16)) == 0) {  /* wait COUNTFLAG */
        }
    }

    SysTick->CTRL = 0;                              /* stop SysTick */
}

/* Set one color: r/g/b = 1 on, 0 off */
void LED_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
    if (r != 0) { LED_R_ON; } else { LED_R_OFF; }
    if (g != 0) { LED_G_ON; } else { LED_G_OFF; }
    if (b != 0) { LED_B_ON; } else { LED_B_OFF; }
}

void LED_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LED_GPIO_CLK, ENABLE);

    /* Drive all pins HIGH (LEDs off) before switching to output mode */
    LED_R_OFF;
    LED_G_OFF;
    LED_B_OFF;

    GPIO_InitStructure.GPIO_Pin   = LED_R_PIN | LED_G_PIN | LED_B_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO_PORT, &GPIO_InitStructure);

    LED_R_OFF;
    LED_G_OFF;
    LED_B_OFF;

    s_led_index = 0;
}

/* Step to the next color, non-blocking: the caller sets the pace */
void LED_NextColor(void)
{
    LED_SetColor(LED_COLORS[s_led_index][0],
                 LED_COLORS[s_led_index][1],
                 LED_COLORS[s_led_index][2]);

    s_led_index++;
    if (s_led_index >= LED_COLOR_COUNT) {
        s_led_index = 0;
    }
}

/* Run the seven-color sequence once; hold_ms is the time per color */
void LED_ColorCycle(uint16_t hold_ms)
{
    uint8_t i;

    for (i = 0; i < LED_COLOR_COUNT; i++) {
        LED_SetColor(LED_COLORS[i][0], LED_COLORS[i][1], LED_COLORS[i][2]);
        LED_Delay_ms(hold_ms);
    }
}
