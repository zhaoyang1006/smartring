/*
 * app_key.c - K1 -> bsp_led (RGB), K2 -> beeper (buzzer), both toggle style
 * Fire "Zhizhe" (Guide) board, STM32F103VET6.  NO main() in this file.
 *
 *   K1 (PA0)  : press once = start the 7-color LED cycle,
 *               press again = stop and turn the LED off
 *   K2 (PC13) : press once = start the buzzer pattern,
 *               press again = stop it immediately
 *
 * The buzzer pattern runs as a step machine inside APP_KEY_Task(), so the
 * keys stay responsive while it plays (no long blocking delay).
 *
 * It only calls public functions of bsp_led / beeper:
 *   bsp_led.h : LED_GPIO_Config(), LED_NextColor(), LED_SetColor(),
 *               LED_Delay_ms()
 *   beeper.h  : BEEP_Init(), BEEP_On(), BEEP_Off()
 *
 * Keys (from the Fire Zhizhe schematic, 2020-05-06):
 *   The other side of each key goes to 3V3, so a pressed key reads HIGH.
 *   No external pull-down on the key line -> use GPIO_Mode_IPD.
 *
 * Pure ASCII, safe with any Keil editor encoding.
 */

#include "app_key.h"
#include "bsp_led.h"
#include "beeper.h"

#define KEY1_PORT           GPIOA
#define KEY1_CLK            RCC_APB2Periph_GPIOA
#define KEY1_PIN            GPIO_Pin_0

#define KEY2_PORT           GPIOC
#define KEY2_CLK            RCC_APB2Periph_GPIOC
#define KEY2_PIN            GPIO_Pin_13

#define KEY1_DOWN           (GPIO_ReadInputDataBit(KEY1_PORT, KEY1_PIN) == 1)
#define KEY2_DOWN           (GPIO_ReadInputDataBit(KEY2_PORT, KEY2_PIN) == 1)

#define KEY_DEBOUNCE_MS     20
#define LOOP_TICK_MS        20
#define COLOR_HOLD_MS       500

/* ---- buzzer pattern: three short, three long, three short, x3 ---- */
typedef struct {
    uint16_t on_ms;     /* buzzer on time */
    uint16_t off_ms;    /* silence after it */
} BEEP_STEP;

static const BEEP_STEP BEEP_STEPS[9] = {
    {150,  150},        /* short 1 */
    {150,  150},        /* short 2 */
    {150,  150},        /* short 3 */
    {2000, 500},        /* long 1 */
    {2000, 500},        /* long 2 */
    {2000, 150},        /* long 3 */
    {150,  150},        /* short 4 */
    {150,  150},        /* short 5 */
    {150,  1000}        /* short 6 + group gap */
};

#define BEEP_STEP_COUNT     9
#define BEEP_ROUNDS         3

static uint8_t  s_beep_running = 0;     /* 1 = user switched the buzzer on */
static uint8_t  s_beep_step = 0;
static uint8_t  s_beep_round = 0;
static uint8_t  s_beep_phase_on = 0;    /* 1 = currently sounding */
static uint16_t s_beep_left = 0;        /* ms left in the current phase */

static void KEY_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(KEY1_CLK, ENABLE);
    RCC_APB2PeriphClockCmd(KEY2_CLK, ENABLE);

    /* Pressed = HIGH, so pull the pin down and read the level */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;

    GPIO_InitStructure.GPIO_Pin = KEY1_PIN;
    GPIO_Init(KEY1_PORT, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = KEY2_PIN;
    GPIO_Init(KEY2_PORT, &GPIO_InitStructure);
}

/* Return 1 once per press-and-release (edge triggered, with debounce) */
static uint8_t KEY1_Pressed(void)
{
    if (!KEY1_DOWN) {
        return 0;
    }

    LED_Delay_ms(KEY_DEBOUNCE_MS);
    if (!KEY1_DOWN) {
        return 0;
    }

    while (KEY1_DOWN) {                 /* wait until released */
        LED_Delay_ms(5);
    }

    return 1;
}

static uint8_t KEY2_Pressed(void)
{
    if (!KEY2_DOWN) {
        return 0;
    }

    LED_Delay_ms(KEY_DEBOUNCE_MS);
    if (!KEY2_DOWN) {
        return 0;
    }

    while (KEY2_DOWN) {                 /* wait until released */
        LED_Delay_ms(5);
    }

    return 1;
}

/* ---- buzzer step machine (non-blocking) ---- */
static void BEEP_SeqStart(void)
{
    s_beep_running  = 1;
    s_beep_step     = 0;
    s_beep_round    = 0;
    s_beep_phase_on = 1;
    s_beep_left     = BEEP_STEPS[0].on_ms;
    BEEP_On();
}

static void BEEP_SeqStop(void)
{
    s_beep_running  = 0;
    s_beep_phase_on = 0;
    s_beep_left     = 0;
    s_beep_step     = 0;
    s_beep_round    = 0;
    BEEP_Off();
}

/* Advance the pattern by dt milliseconds; call it once per loop tick */
static void BEEP_SeqTick(uint16_t dt)
{
    if (!s_beep_running) {
        return;
    }

    if (s_beep_left > dt) {
        s_beep_left = (uint16_t)(s_beep_left - dt);
        return;
    }

    if (s_beep_phase_on) {
        /* end of a beep -> switch to the gap */
        BEEP_Off();
        s_beep_phase_on = 0;
        s_beep_left = BEEP_STEPS[s_beep_step].off_ms;
    } else {
        /* end of a gap -> move to the next step */
        s_beep_step++;
        if (s_beep_step >= BEEP_STEP_COUNT) {
            s_beep_step = 0;
            s_beep_round++;
            if (s_beep_round >= BEEP_ROUNDS) {   /* pattern finished */
                BEEP_SeqStop();
                return;
            }
        }
        s_beep_phase_on = 1;
        s_beep_left = BEEP_STEPS[s_beep_step].on_ms;
        BEEP_On();
    }
}

void APP_KEY_Init(void)
{
    LED_GPIO_Config();      /* PB5 / PB0 / PB1 */
    BEEP_Init();            /* PA8, stays silent */
    KEY_GPIO_Config();      /* PA0 / PC13 */

    BEEP_SeqStop();         /* make sure the buzzer is quiet at power-on */
}

void APP_KEY_Task(void)
{
    static uint8_t  led_running = 0;
    static uint16_t tick = 0;

    /* K1: press once to start, press again to stop */
    if (KEY1_Pressed()) {
        led_running = (led_running == 0) ? 1 : 0;
        tick = 0;
        if (led_running == 0) {
            LED_SetColor(0, 0, 0);      /* all channels off */
        } else {
            LED_NextColor();            /* show a color at once */
        }
    }

    /* K2: press once to start the buzzer, press again to stop it */
    if (KEY2_Pressed()) {
        if (s_beep_running) {
            BEEP_SeqStop();
        } else {
            BEEP_SeqStart();
        }
    }

    /* Buzzer pattern timing */
    BEEP_SeqTick(LOOP_TICK_MS);

    /* Advance the LED color every COLOR_HOLD_MS without any timer */
    if (led_running) {
        tick += LOOP_TICK_MS;
        if (tick >= COLOR_HOLD_MS) {
            tick = 0;
            LED_NextColor();
        }
    }

    LED_Delay_ms(LOOP_TICK_MS);
}
