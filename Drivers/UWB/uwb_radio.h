/**
 * @file    uwb_radio.h
 * @brief   DWM3000 radio initialisation and IRQ handling module.
 *
 * Provides the top-level radio bring-up sequence, configuration helpers,
 * and interrupt service dispatch. This module sits between the application
 * layer (TWR task) and the lower-level Qorvo device API + SPI port layer.
 *
 * Target:  STM32F103CBT6 + DWM3000 on SPI1
 */

#ifndef UWB_RADIO_H
#define UWB_RADIO_H

#include "../../shared/shared_config.h"
#include "deca_device_api.h"
#include <stdbool.h>

/* ==========================================================================
 * FCS-aware air-length conversion (testable utility)
 * ========================================================================== */

/**
 * @brief  Convert an over-the-air frame length (including FCS) to payload
 *         length, with bounds checking.
 * @param  air_len     Over-the-air length as reported by the DW3000 RX callback.
 * @param  capacity    Size of the payload buffer (prevents overflow).
 * @param  payload_len Output: resulting payload byte count.
 * @return true on success (payload_len written), false if air_len < FCS_LEN,
 *         payload would exceed capacity, or payload_len is NULL.
 */
static inline bool uwb_radio_air_len_to_payload(uint16_t air_len,
                                                 uint16_t capacity,
                                                 uint16_t *payload_len)
{
    if (payload_len == NULL)  return false;
    if (air_len < (uint16_t)FCS_LEN)  return false;

    uint16_t len = (uint16_t)(air_len - (uint16_t)FCS_LEN);
    if (len > capacity)  return false;

    *payload_len = len;
    return true;
}

/* ==========================================================================
 * Public API
 * ========================================================================== */

/**
 * @brief  Full DWM3000 bring-up: hardware reset, driver probe, DEV_ID check.
 * @return true if the DWM3000 was successfully initialised,
 *         false on communication failure or ID mismatch.
 */
bool uwb_radio_init(void);

/**
 * @brief  Configure the DWM3000 RF channel and associated parameters.
 * @param  channel  UWB channel number (5 or 9 for DWM3000).
 *
 * Applies the channel-specific dwt_config_t preset and updates the
 * internal channel tracker.
 */
bool uwb_radio_configure_channel(uint8_t channel);

/**
 * @brief  Set TX and RX antenna delay calibration values.
 * @param  tx_dly  TX antenna delay in DWM3000 units.
 * @param  rx_dly  RX antenna delay in DWM3000 units.
 */
void uwb_radio_set_antenna_delay(uint16_t tx_dly, uint16_t rx_dly);

/**
 * @brief  Enable PB0 EXTI0 interrupt (DWM3000 IRQ line).
 *
 * Configures EXTI0 on PB0 (falling-edge by default) so the firmware
 * can respond to DWM3000 events (TX done, RX good, RX timeout, etc.).
 */
void uwb_radio_enable_interrupts(void);

/**
 * @brief  Process a pending DWM3000 interrupt.
 *
 * Delegates to dwt_isr() which handles all SYS_STATUS register parsing,
 * interrupt clearing, and callback dispatch to the TWR state machine.
 * Must be called from the main loop or the EXTI ISR deferred-processing
 * path.
 */
void uwb_radio_process_irq(void);

#endif /* UWB_RADIO_H */
