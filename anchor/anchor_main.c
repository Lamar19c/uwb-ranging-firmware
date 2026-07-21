/**
 * @file    anchor_main.c
 * @brief   Anchor (responder) firmware entry-point and main-loop glue.
 *
 * Initialises the UWB radio, LED subsystem, and TWR state machine,
 * then enters the listening superloop driven by anchor_twr_process().
 */

#include "../shared/shared_config.h"
#include "../Application/led_manager.h"
#include "../Application/config_store.h"
#include "../Drivers/UWB/uwb_radio.h"
#include "../Drivers/UWB/uwb_twr.h"
#include "anchor_config.h"

#include <stdio.h>

/* ==========================================================================
 * Public API — forward declarations
 * ========================================================================== */

void anchor_main_init(void);
void anchor_main_loop(void);

/* ==========================================================================
 * Public API — implementations
 * ========================================================================== */

void anchor_main_init(void)
{
    device_config_t cfg;

    printf("Anchor: Starting...\r\n");

    if (!uwb_radio_init()) {
        printf("Anchor: DWM3000 init FAILED!\r\n");
        while (1) {
            led_flash(LED_FIX, 5, 100);
            HAL_Delay(200);
        }
    }

    /* Load saved config or use defaults */
    if (!config_load(&cfg)) {
        config_set_defaults(&cfg, ROLE_ANCHOR, ANCHOR_ID);
        printf("Config: using defaults\r\n");
    }

    /* Validate role — force ANCHOR if config is wrong */
    if (cfg.role != ROLE_ANCHOR) {
        printf("Anchor: WARNING config role=%u, forcing ROLE_ANCHOR\r\n",
               (unsigned)cfg.role);
        cfg.role = ROLE_ANCHOR;
    }

    if (!uwb_radio_configure_channel(cfg.channel)) {
        printf("Anchor: channel config FAILED!\r\n");
        while (1) {
            led_flash(LED_FIX, 5, 100);
            HAL_Delay(200);
        }
    }
    uwb_radio_set_antenna_delay(cfg.tx_ant_delay, cfg.rx_ant_delay);
    uwb_radio_enable_interrupts();

    /* Use the device ID from EEPROM config to set the radio short address */
    anchor_twr_init(cfg.device_id);

    led_set_blink(LED_RUN, 1000, 1000);

    printf("Anchor: Ready (ID=%d)\r\n", cfg.device_id);
}

void anchor_main_loop(void)
{
    anchor_twr_process();
}
