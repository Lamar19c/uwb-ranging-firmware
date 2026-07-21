/**
 * @file    deca_platform.h
 * @brief   Platform adapter — initialises the Qorvo DW3000 real driver.
 *
 * Provides:
 *  - deca_platform_init()  — set up SPI interface and call dwt_probe()
 *  - deca_platform_get_dw() — get the dw pointer for low-level register access
 *  - uwb_reg_read32() / uwb_reg_write32() — raw register access shims
 */

#ifndef DECA_PLATFORM_H
#define DECA_PLATFORM_H

#include "deca_device_api.h"
#include "deca_interface.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Initialise the real Qorvo DW3000 driver.
 *
 * This fills in the SPI function pointers, build the driver list, calls
 * dwt_probe() and returns the probe result.
 *
 * @return DWT_SUCCESS (0) or DWT_ERROR (-1).
 */
int32_t deca_platform_init(void);

/**
 * @brief  Return the global dw pointer that the compat layer uses.
 *
 * Can be used for low-level register access via
 * dwt_read32bitoffsetreg() / dwt_write32bitoffsetreg().
 */
struct dwchip_s *deca_platform_get_dw(void);

/**
 * @brief  Read a 32-bit register by its file ID (e.g. SYS_STATUS_ID = 0x44).
 *
 * Uses the internal dwt_read32bitoffsetreg() from deca_ull.h.
 *
 * @param regFileID  Register file ID
 * @return Register value (0 if dw is NULL)
 */
uint32_t uwb_reg_read32(uint32_t regFileID);

/**
 * @brief  Write a 32-bit register by its file ID (e.g. SYS_STATUS_ID = 0x44).
 *
 * Uses the internal dwt_write32bitoffsetreg() from deca_ull.h.
 *
 * @param regFileID  Register file ID
 * @param value      Value to write
 */
void uwb_reg_write32(uint32_t regFileID, uint32_t value);

#ifdef __cplusplus
}
#endif

#endif /* DECA_PLATFORM_H */
