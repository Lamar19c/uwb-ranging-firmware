/**
 * @file    deca_platform.h
 * @brief   Platform adapter — initialises the Qorvo DW3000 real driver.
 *
 * Provides:
 *  - deca_platform_init()  — set up SPI interface and call dwt_probe()
 */

#ifndef DECA_PLATFORM_H
#define DECA_PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  Initialise the real Qorvo DW3000 driver.
 *
 * This fills in the SPI function pointers, builds the driver list, calls
 * dwt_probe() and returns the probe result.
 *
 * @return DWT_SUCCESS (0) or DWT_ERROR (-1).
 */
int32_t deca_platform_init(void);

#ifdef __cplusplus
}
#endif

#endif /* DECA_PLATFORM_H */
