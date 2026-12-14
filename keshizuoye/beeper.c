/*
 * beeper.c - buzzer driver for the Fire "Zhizhe" (Guide) board, STM32F103VET6
 * NO main() in this file. Call BEEP_Init() once, then BEEP_Play() when needed.
 *
 * Pattern: three short beeps -> three long beeps -> three short beeps, repeat three times then stop
 *         The only difference between short and long beeps is the buzzer on-time;
 *         all intervals are identical, and the pattern is not told apart by gap length.
 *
 * Hardware connections (based on the Fire Zhizhe schematic, 2020-05-06):
 *   PA8 (net label BEEP) connects through R19 (1K) to the base of transistor Q4
 *   Q4 is an S8550 PNP transistor; its emitter goes through the buzzer to 3V3, collector to GND
 *   R12 (10K) pulls the base down to GND
 *   Therefore, PA8 low turns the buzzer on, and PA8 high turns it off
 *
 * Note: This file contains plain ASCII text, so it opens cleanly in Keil uVision
 *       with no encoding issues. Do not paste non-ASCII text into it;
 *       simply open this file directly in Keil.
 */

#include "beeper.h"

/* ---- Buzzer pin ---- */
#define BEEP_GPIO_PORT   GPIOA
#define BEEP_GPIO_CLK    RCC_APB2Periph_GPIOA
#define BEEP_GPIO_PIN    GPIO_Pin_8

/* ---- Active level: PNP driver, low level = on ---- */
#define BEEP_ON          GPIO_ResetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)
#define BEEP_OFF         GPIO_SetBits(BEEP_GPIO_PORT, BEEP_GPIO_PIN)

/*
 * System clock in Hz.
 * Delays are calculated directly from this value instead of SystemCoreClock,
 * so a project that never sets that variable will not have all its timings
 * compressed and make short/long beeps indistinguishable.
 * Fire Zhizhe runs at 72MHz; change this if you use another board or clock.
 */
#define BEEP_SYSCLK      72000000UL

/* ---- Timing parameters (ms); adjust only here if the sound is off ---- */
#define SHORT_MS     150        /* Short beep: buzzer on-time */
#define LONG_MS      2000       /* Long beep: 2 seconds on-time per beep */
#define LONG_GAP     500        /* Gap between long beeps, no longer equal to the long on-time */
#define GAP_MS       150        /* Interval between every two beeps, all uniform */
#define GROUP_GAP    1000       /* Interval between groups (3 short + 3 long + 3 short) */
#define BEEP_ROUNDS  3          /* How many times the whole pattern is repeated */

/*
 * Polling delay based on SysTick (interrupts disabled)
 * Does not conflict with an existing SysTick_Handler in the project
 */
static void BEEP_Delay_ms(uint32_t ms)
{
    uint32_t i;

    SysTick->LOAD = (BEEP_SYSCLK / 1000) - 1;       /* Reload value for 1 ms */
    SysTick->VAL  = 0;
    SysTick->CTRL = (1 << 2) | (1 << 0);            /* Core clock, enable, no interrupt */

    for (i = 0; i < ms; i++) {
        while ((SysTick->CTRL & (1 << 16)) == 0) {  /* Wait for count flag */
        }
    }

    SysTick->CTRL = 0;                              /* Stop SysTick */
}

void BEEP_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(BEEP_GPIO_CLK, ENABLE);

    /*
     * R12 pulls the base low, so a floating pin would turn the buzzer on.
     * Set the output data register high first, then configure as push-pull,
     * to avoid a spurious beep at power-on.
     */
    BEEP_OFF;

    GPIO_InitStructure.GPIO_Pin   = BEEP_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(BEEP_GPIO_PORT, &GPIO_InitStructure);

    BEEP_OFF;
}

/* One beep of on_ms milliseconds, followed by GAP_MS of silence */
void BEEP_Beep(uint32_t on_ms)
{
    BEEP_ON;   BEEP_Delay_ms(on_ms);   BEEP_OFF;
}

/* Direct level control; used by a non-blocking sequence in app_key.c */
void BEEP_On(void)
{
    BEEP_ON;
}

void BEEP_Off(void)
{
    BEEP_OFF;
}

/* Play the whole pattern once (BEEP_ROUNDS rounds), then return */
void BEEP_Play(void)
{
    uint8_t i;

    for (i = 0; i < BEEP_ROUNDS; i++) {  /* Repeat three times */
        /* Three short beeps: each on for SHORT_MS */
        BEEP_ON;  BEEP_Delay_ms(SHORT_MS);  BEEP_OFF;  BEEP_Delay_ms(GAP_MS);
        BEEP_ON;  BEEP_Delay_ms(SHORT_MS);  BEEP_OFF;  BEEP_Delay_ms(GAP_MS);
        BEEP_ON;  BEEP_Delay_ms(SHORT_MS);  BEEP_OFF;  BEEP_Delay_ms(GAP_MS);

        /* Three long beeps: 2 seconds each, short gaps between */
        BEEP_ON;  BEEP_Delay_ms(LONG_MS);   BEEP_OFF;  BEEP_Delay_ms(LONG_GAP);
        BEEP_ON;  BEEP_Delay_ms(LONG_MS);   BEEP_OFF;  BEEP_Delay_ms(LONG_GAP);
        BEEP_ON;  BEEP_Delay_ms(LONG_MS);   BEEP_OFF;  BEEP_Delay_ms(GAP_MS);

        /* Three short beeps: again, each on for SHORT_MS */
        BEEP_ON;  BEEP_Delay_ms(SHORT_MS);  BEEP_OFF;  BEEP_Delay_ms(GAP_MS);
        BEEP_ON;  BEEP_Delay_ms(SHORT_MS);  BEEP_OFF;  BEEP_Delay_ms(GAP_MS);
        BEEP_ON;  BEEP_Delay_ms(SHORT_MS);  BEEP_OFF;  BEEP_Delay_ms(GROUP_GAP);
    }
}
