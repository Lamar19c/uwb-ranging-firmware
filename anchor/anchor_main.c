/**
 * @file    anchor_main.c
 * @brief   Anchor (responder) firmware entry-point and main-loop glue.
 *
 * Initialises the UWB radio, LED subsystem, and TWR state machine,
 * then enters the listening superloop driven by anchor_twr_process().
 */

#include "../shared/shared_config.h"
#include "../Application/led_manager.h"
#include "../Drivers/UWB/uwb_radio.h"
#include "../Drivers/UWB/uwb_twr.h"
#include "anchor_config.h"

#include <stdio.h>

/* ==========================================================================
 * Public API
 * ========================================================================== */

void anchor_main_init(void)
{
    printf("Anchor: Starting...\r\n");

    if (!uwb_radio_init()) {
        printf("Anchor: DWM3000 init FAILED!\r\n");
        while (1) {
            led_flash(LED_FIX, 5, 100);
            HAL_Delay(200);
        }
    }

    uwb_radio_configure_channel(UWB_CHANNEL);
    uwb_radio_set_antenna_delay(TX_ANT_DLY_DEFAULT, RX_ANT_DLY_DEFAULT);
    uwb_radio_enable_interrupts();

    anchor_twr_init();

    led_set_blink(LED_RUN, 1000, 1000);

    printf("Anchor: Ready (ID=%d)\r\n", ANCHOR_ID);
}

void anchor_main_loop(void)
{
    anchor_twr_process();
}
