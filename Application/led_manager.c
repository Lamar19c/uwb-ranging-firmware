/**
 * @file    led_manager.c
 * @brief   LED manager implementation.
 *
 * Tracks per-LED state (on/off, blink phase, flash progress) and
 * toggles GPIO pins through the HAL.  Designed to be driven from the
 * 1-kHz tick hook in the main loop.
 */

#include "led_manager.h"

/* ==========================================================================
 * Module state
 * ========================================================================== */

static led_ctx_t leds[LED_COUNT];

/* ==========================================================================
 * Internal helpers
 * ========================================================================== */

/**
 * @brief  Write the logical state of a single LED to its GPIO pin.
 */
static void led_write(led_id_t id, bool on)
{
    GPIO_PinState state = on ? GPIO_PIN_SET : GPIO_PIN_RESET;

    switch (id) {
    case LED_RUN:
        HAL_GPIO_WritePin(LED_RUN_Port, LED_RUN_Pin, state);
        break;
    case LED_UWB:
        HAL_GPIO_WritePin(LED_UWB_Port, LED_UWB_Pin, state);
        break;
    case LED_FIX:
        HAL_GPIO_WritePin(LED_FIX_Port, LED_FIX_Pin, state);
        break;
    default:
        break;
    }
}

/* ==========================================================================
 * Public API
 * ========================================================================== */

void led_init(void)
{
    for (int i = 0; i < LED_COUNT; i++) {
        leds[i].last_toggle = HAL_GetTick();
        leds[i].is_on       = false;
        leds[i].flash_count = 0;
        leds[i].flash_done  = 0;
    }

    /* Start with RUN LED heartbeat: 500 ms on, 500 ms off */
    led_set_blink(LED_RUN, 500, 500);
}

void led_set_blink(led_id_t id, uint32_t on_ms, uint32_t off_ms)
{
    if (id >= LED_COUNT) return;

    leds[id].on_ms       = on_ms;
    leds[id].off_ms      = off_ms;
    leds[id].flash_count = 0;   /* cancel any active flash */
}

void led_flash(led_id_t id, uint8_t count, uint32_t duration_ms)
{
    if (id >= LED_COUNT) return;

    leds[id].flash_count  = count;
    leds[id].flash_done   = 0;
    leds[id].flash_on_ms  = duration_ms;
    leds[id].on_ms        = duration_ms;
    leds[id].off_ms       = duration_ms;
}

void led_on(led_id_t id)
{
    if (id >= LED_COUNT) return;
    leds[id].on_ms = 0xFFFFFFFF;
    leds[id].off_ms = 0;
    leds[id].flash_count = 0;
    leds[id].is_on = true;
    led_write(id, true);
}

void led_off(led_id_t id)
{
    if (id >= LED_COUNT) return;
    leds[id].on_ms = 0;
    leds[id].off_ms = 0xFFFFFFFF;
    leds[id].flash_count = 0;
    leds[id].is_on = false;
    led_write(id, false);
}

void led_tick(void)
{
    uint32_t now = HAL_GetTick();

    for (int i = 0; i < LED_COUNT; i++) {
        led_ctx_t *l = &leds[i];

        /* ---- flash sequence exhausted ---- */
        if (l->flash_count > 0 && l->flash_done >= l->flash_count) {
            continue;
        }

        /* ---- interval is a sentinel: infinite on or infinite off ---- */
        uint32_t interval = l->is_on ? l->on_ms : l->off_ms;
        if (interval == 0 || interval == 0xFFFFFFFF) {
            continue;
        }

        if ((now - l->last_toggle) >= interval) {
            l->is_on = !l->is_on;
            led_write((led_id_t)i, l->is_on);
            l->last_toggle = now;

            /* count a flash every time we turn the led *off* */
            if (l->flash_count > 0 && !l->is_on) {
                l->flash_done++;
            }
        }
    }
}
