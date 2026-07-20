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
#include <stdbool.h>

/* ==========================================================================
 * Public API
 * ========================================================================== */

/**
 * @brief  Full DWM3000 bring-up: hardware reset, SPI init, DEV_ID check.
 * @return true if the DWM3000 responded with the expected device ID,
 *         false on communication failure or ID mismatch.
 */
bool uwb_radio_init(void);

/**
 * @brief  Read the 32-bit DEV_ID register (SPI register 0x00).
 * @return Raw 32-bit device ID. DWM3000 expected value: 0xDECA3000.
 *
 * This function performs a raw SPI read and can be used as a quick
 * connectivity / presence check even when the full Qorvo driver is not
 * loaded.
 */
uint32_t uwb_radio_read_dev_id(void);

/**
 * @brief  Configure the DWM3000 RF channel and associated parameters.
 * @param  channel  UWB channel number (5 or 9 for DWM3000).
 *
 * Applies the channel-specific dwt_config_t preset and updates the
 * internal channel tracker.
 */
void uwb_radio_configure_channel(uint8_t channel);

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
 * Reads the DWM3000 status register and dispatches to the appropriate
 * handler (TWR state machine, error logger). Must be called from the
 * main loop or the EXTI ISR deferred-processing path.
 *
 * When the real Qorvo driver is integrated this function will call
 * dwt_isr() and then route to the TWR handler based on event flags.
 * With stubs it reads the raw SPI status register.
 */
void uwb_radio_process_irq(void);

#endif /* UWB_RADIO_H */
