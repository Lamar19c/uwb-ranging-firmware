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
#include "dw3000_port.h"
#include "deca_ull.h"
#include "dw3000_deca_regs.h"

#include <stddef.h>

/* Platform functions — implemented in deca_port.c */
extern void reset_DWIC(void);
extern void wakeup_device_with_io(void);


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
        .dw                    = NULL,  /* use static_dw inside compat layer */
        .spi                   = (void *)&dw3000_spi_iface,
        .wakeup_device_with_io = wakeup_device_with_io,
        .driver_list           = (struct dwt_driver_s **)driver_list,
        .dw_driver_num         = (uint8_t)(sizeof(driver_list) / sizeof(driver_list[0])),
    };

    return dwt_probe(&probe);
}

struct dwchip_s *deca_platform_get_dw(void)
{
    /* dwt_update_dw(NULL) returns the current dw without changing it */
    return dwt_update_dw(NULL);
}

/* ==========================================================================
 * Register-level access shims — for use by uwb_radio.c IRQ handler
 * ========================================================================== */

/**
 * @brief  Read a 32-bit register by its file ID.
 *
 * Uses the public dwt_read32bitoffsetreg() from deca_ull.h.
 *
 * @param regFileID  Register file ID (e.g. SYS_STATUS_ID = 0x44)
 * @return Register value
 */
uint32_t uwb_reg_read32(uint32_t regFileID)
{
    struct dwchip_s *dw = deca_platform_get_dw();
    if (dw == NULL) {
        return 0U;
    }
    return dwt_read32bitoffsetreg(dw, regFileID, 0U);
}

/**
 * @brief  Write a 32-bit register by its file ID.
 *
 * @param regFileID  Register file ID (e.g. SYS_STATUS_ID = 0x44)
 * @param value      Value to write
 */
void uwb_reg_write32(uint32_t regFileID, uint32_t value)
{
    struct dwchip_s *dw = deca_platform_get_dw();
    if (dw == NULL) {
        return;
    }
    dwt_write32bitoffsetreg(dw, regFileID, 0U, value);
}

