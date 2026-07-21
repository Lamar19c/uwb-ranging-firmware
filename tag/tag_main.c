/**
 * @file    tag_main.c
 * @brief   Tag (initiator) firmware entry-point and main-loop glue.
 *
 * Initialises the UWB radio, LED subsystem, and TWR state machine,
 * then enters the ranging superloop driven by tag_twr_process().
 */

#include "../shared/shared_config.h"
#include "../Application/led_manager.h"
#include "../Application/config_store.h"
#include "../Application/Positioning/positioning.h"
#include "../Drivers/UWB/uwb_radio.h"
#include "../Drivers/UWB/uwb_twr.h"
#include "tag_config.h"

#include <stdio.h>

/* Range callback context: route sample to positioning module */
static void tag_range_cb(uint8_t anchor_id, float distance_m,
                          uint32_t timestamp_ms, bool valid, void *context)
{
    (void)context;
    positioning_on_range(anchor_id, distance_m, timestamp_ms, valid);
}

/* ==========================================================================
 * Public API — forward declarations
 * ========================================================================== */

void tag_main_init(void);
void tag_main_loop(void);

/* ==========================================================================
 * Public API — implementations
 * ========================================================================== */

void tag_main_init(void)
{
    device_config_t cfg;

    printf("Tag: Starting...\r\n");

    if (!uwb_radio_init()) {
        printf("Tag: DWM3000 init FAILED!\r\n");
        while (1) {
            led_flash(LED_FIX, 5, 100);
            HAL_Delay(200);
        }
    }

    /* Load saved config or use defaults */
    if (!config_load(&cfg)) {
        config_set_defaults(&cfg, ROLE_TAG, 1);
        printf("Config: using defaults\r\n");
    }

    /* Validate role — force TAG if config is wrong */
    if (cfg.role != ROLE_TAG) {
        printf("Tag: WARNING config role=%u, forcing ROLE_TAG\r\n",
               (unsigned)cfg.role);
        cfg.role = ROLE_TAG;
    }

    if (!uwb_radio_configure_channel(cfg.channel)) {
        printf("Tag: channel config FAILED!\r\n");
        while (1) {
            led_flash(LED_FIX, 5, 100);
            HAL_Delay(200);
        }
    }
    uwb_radio_set_antenna_delay(cfg.tx_ant_delay, cfg.rx_ant_delay);
    uwb_radio_enable_interrupts();

    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_set_range_callback(tag_range_cb, NULL);

    positioning_init();

    led_set_blink(LED_RUN, 500, 500);

    printf("Tag: Ready\r\n");
}

void tag_main_loop(void)
{
    tag_twr_process();
    positioning_process(HAL_GetTick());
}
