/**
 * @file    deca_platform.c
 * @brief   Platform adapter — bridges our dw3000_port SPI functions to the
 *          Qorvo DW3000 real driver's dwt_spi_s interface.
 *
 * Hardware bindings (from shared_config.h / dw3000_port.h):
 *   - SPI1  (PA4=CS, PA5=SCK, PA6=MISO, PA7=MOSI)
 *   - RSTN  (PB1)   — active-low reset
 *   - WAKEUP(PB10)  — active-high wakeup pulse
 */

#include "deca_platform.h"
#include "deca_device_api.h"
#include "deca_interface.h"
#include "deca_port.h"
#include "dw3000_port.h"

#include <stddef.h>

/* ==========================================================================
 * Static device object — passed to dwt_probe() so the driver uses our
 * externally-allocated dwchip_s instead of an internal static.
 * ========================================================================== */

static struct dwchip_s dw3000_chip;

/* ==========================================================================
 * SPI wrapper functions — match the dwt_spi_s function pointer signatures
 * ========================================================================== */

/**
 * @brief  SPI read — send header bytes, then read body bytes.
 *
 * Matches: int32_t (*readfromspi)(uint16_t headerLength, uint8_t *headerBuffer,
 *                                  uint16_t readlength, uint8_t *readBuffer)
 */
static int32_t dw3000_spi_read_for_driver(uint16_t headerLength,
                                          uint8_t *headerBuffer,
                                          uint16_t readlength,
                                          uint8_t *readBuffer)
{
    int ret = dw3000_spi_read(headerBuffer, (size_t)headerLength,
                              readBuffer, (size_t)readlength);
    return (ret == 0) ? (int32_t)DWT_SUCCESS : (int32_t)DWT_ERROR;
}

/**
 * @brief  SPI write — send header bytes, then body bytes.
 *
 * Matches: int32_t (*writetospi)(uint16_t headerLength,
 *                                 const uint8_t *headerBuffer,
 *                                 uint16_t bodyLength,
 *                                 const uint8_t *bodyBuffer)
 */
static int32_t dw3000_spi_write_for_driver(uint16_t headerLength,
                                           const uint8_t *headerBuffer,
                                           uint16_t bodyLength,
                                           const uint8_t *bodyBuffer)
{
    int ret = dw3000_spi_write(headerBuffer, (size_t)headerLength,
                               bodyBuffer, (size_t)bodyLength);
    return (ret == 0) ? (int32_t)DWT_SUCCESS : (int32_t)DWT_ERROR;
}

/**
 * @brief  SPI write with CRC — not used (returns error).
 */
static int32_t dw3000_spi_write_crc_for_driver(uint16_t headerLength,
                                               const uint8_t *headerBuffer,
                                               uint16_t bodyLength,
                                               const uint8_t *bodyBuffer,
                                               uint8_t crc8)
{
    (void)headerLength;
    (void)headerBuffer;
    (void)bodyLength;
    (void)bodyBuffer;
    (void)crc8;
    return (int32_t)DWT_ERROR;
}

/* ==========================================================================
 * SPI rate control
 * ========================================================================== */

static void dw3000_spi_setslowrate(void)
{
    dw3000_spi_slow_rate();
}

static void dw3000_spi_setfastrate(void)
{
    dw3000_spi_fast_rate();
}

/* ==========================================================================
 * dwt_spi_s instance — SPI function table given to the Qorvo driver
 * ========================================================================== */

static struct dwt_spi_s dw3000_spi_iface = {
    .readfromspi      = dw3000_spi_read_for_driver,
    .writetospi        = dw3000_spi_write_for_driver,
    .writetospiwithcrc = dw3000_spi_write_crc_for_driver,
    .setslowrate       = dw3000_spi_setslowrate,
    .setfastrate       = dw3000_spi_setfastrate,
};

/* ==========================================================================
 * Driver list — matches dw3000_device.c's exported driver descriptor
 * ========================================================================== */

/* Declared extern in deca_device_api.h when USE_DRV_DW3000 is defined */
extern const struct dwt_driver_s dw3000_driver;

static const struct dwt_driver_s *driver_list[] = {
    &dw3000_driver,
};

/* ==========================================================================
 * Platform init
 * ========================================================================== */

int32_t deca_platform_init(void)
{
    struct dwt_probe_s probe = {
        .dw                    = &dw3000_chip,
        .spi                   = (void *)&dw3000_spi_iface,
        .wakeup_device_with_io = wakeup_device_with_io,
        .driver_list           = (struct dwt_driver_s **)driver_list,
        .dw_driver_num         = (uint8_t)(sizeof(driver_list) / sizeof(driver_list[0])),
    };

    return dwt_probe(&probe);
}
