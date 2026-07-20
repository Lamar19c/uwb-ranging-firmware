/**
 * @file    anchor_config.h
 * @brief   Anchor-specific compile-time configuration.
 *
 * All shared UWB and topology settings live in shared/shared_config.h.
 * This file only carries parameters that are unique to anchor firmware builds.
 */

#ifndef ANCHOR_CONFIG_H
#define ANCHOR_CONFIG_H

/** Anchor heartbeat LED blink interval (milliseconds). */
#define ANCHOR_LED_HEARTBEAT_MS  1000

/**
 * @brief  Unique anchor identifier (1..ANCHOR_COUNT).
 *
 * Change this value when flashing each physical anchor unit.
 * It determines the anchor's short address via ANCHOR_ADDR(ANCHOR_ID).
 */
#ifndef ANCHOR_ID
#define ANCHOR_ID  1
#endif

#endif /* ANCHOR_CONFIG_H */
