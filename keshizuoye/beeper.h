/*
 * beeper.h - buzzer driver for the Fire "Zhizhe" (Guide) board, STM32F103VET6
 *
 * This module has NO main(). Add beeper.c to your project and call these
 * functions from your own main():
 *
 *     #include "beeper.h"
 *
 *     int main(void)
 *     {
 *         BEEP_Init();
 *         while (1) {
 *             BEEP_Play();      // blocks until the whole pattern ends
 *         }
 *     }
 *
 * Pattern: three short beeps -> three long beeps -> three short beeps,
 *          repeated three times, then it returns.
 *
 * Pure ASCII, safe with any Keil editor encoding.
 */

#ifndef __BEEPER_H
#define __BEEPER_H

#include <stdint.h>
#include "stm32f10x.h"

/* Configure PA8 as push-pull output and keep the buzzer silent. */
void BEEP_Init(void);

/* Play the whole pattern once (3 rounds). Blocking: returns when finished. */
void BEEP_Play(void);

/* Optional single beep, on_ms milliseconds. Useful for key feedback. */
void BEEP_Beep(uint32_t on_ms);

/* Direct level control, for building your own non-blocking sequence. */
void BEEP_On(void);
void BEEP_Off(void);

#endif /* __BEEPER_H */
