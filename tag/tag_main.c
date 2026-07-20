/**
 * @file    tag_main.c
 * @brief   Tag (initiator) firmware entry-point and main-loop glue.
 *
 * Initialises the UWB radio, LED subsystem, and TWR state machine,
 * then enters the ranging superloop driven by tag_twr_process().
 */

#include "../shared/shared_config.h"
#include "../Application/led_manager.h"
#include "../Drivers/UWB/uwb_radio.h"
#include "../Drivers/UWB/uwb_twr.h"
#include "tag_config.h"

#include <stdio.h>

/* ==========================================================================
 * Public API
 * ========================================================================== */

void tag_main_init(void)
{
    printf("Tag: Starting...\r\n");

    if (!uwb_radio_init()) {
        printf("Tag: DWM3000 init FAILED!\r\n");
        while (1) {
            led_flash(LED_FIX, 5, 100);
            HAL_Delay(200);
        }
    }

    uwb_radio_configure_channel(UWB_CHANNEL);
    uwb_radio_set_antenna_delay(TX_ANT_DLY_DEFAULT, RX_ANT_DLY_DEFAULT);
    uwb_radio_enable_interrupts();

    tag_twr_init();

    led_set_blink(LED_RUN, 500, 500);

    printf("Tag: Ready\r\n");
}

void tag_main_loop(void)
{
    tag_twr_process();
}
