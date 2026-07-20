/**
 * @file    led_manager.h
 * @brief   LED manager interface for STM32F103CBT6 UWB firmware.
 *
 * Manages three software-controllable LEDs (RUN, UWB, FIX) on PB8, PB9,
 * and PB11. Supports continuous blink patterns and one-shot flash sequences.
 *
 * Call led_tick() every 1 ms from the main loop to advance LED state.
 */

#ifndef LED_MANAGER_H
#define LED_MANAGER_H

#include "../shared/shared_config.h"

/* ==========================================================================
 * Types
 * ========================================================================== */

typedef enum {
    LED_RUN,
    LED_UWB,
    LED_FIX,
    LED_COUNT
} led_id_t;

typedef struct {
    uint32_t on_ms;         /**< Millis led stays on per cycle          */
    uint32_t off_ms;        /**< Millis led stays off per cycle         */
    uint32_t last_toggle;   /**< HAL_GetTick() snapshot of last toggle  */
    bool     is_on;         /**< Current output state                   */
    uint8_t  flash_count;   /**< Number of flashes requested (0 = none) */
    uint8_t  flash_done;    /**< Number of flashes completed so far     */
    uint32_t flash_on_ms;   /**< On-time per flash (same as on_ms)     */
} led_ctx_t;

/* ==========================================================================
 * Public API
 * ========================================================================== */

/** Initialise all LEDs to off and start the RUN heartbeat (500 ms on/off). */
void led_init(void);

/** Configure a continuous blink pattern. */
void led_set_blink(led_id_t id, uint32_t on_ms, uint32_t off_ms);

/** Trigger a one-shot flash sequence (blocks blink until finished). */
void led_flash(led_id_t id, uint8_t count, uint32_t duration_ms);

/** Turn a LED solid on. */
void led_on(led_id_t id);

/** Turn a LED solid off. */
void led_off(led_id_t id);

/** Advance LED state machine — call every 1 ms from main loop. */
void led_tick(void);

#endif /* LED_MANAGER_H */
