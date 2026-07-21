/**
 * @file    deca_stub.c
 * @brief   Qorvo DW3000 Device API — stub implementations for no-RF builds.
 *
 * When UWB_STUB_MODE is defined, these stubs return success / expected values
 * without touching hardware. All signatures match the real driver API.
 *
 * The stub is compiled only in stub mode; the real driver files provide
 * the full implementation in normal builds.
 */

#include "deca_device_api.h"
#include "deca_interface.h"
#include "deca_platform.h"
#include "deca_ull.h"
#include "dw3000_deca_regs.h"

#ifdef UWB_STUB_MODE

#include <string.h>

/* ==========================================================================
 * Platform / probe
 * ========================================================================== */

int32_t deca_platform_init(void)
{
    return DWT_SUCCESS;  /* stub: pretend probe succeeded */
}

struct dwchip_s *deca_platform_get_dw(void)
{
    return NULL;  /* stub: no real dw */
}

/* ==========================================================================
 * Register access shims
 * ========================================================================== */

uint32_t uwb_reg_read32(uint32_t regFileID)
{
    (void)regFileID;
    if (regFileID == SYS_STATUS_ID) {
        return 0U;  /* no events pending */
    }
    if (regFileID == RX_FINFO_ID) {
        return 0U;  /* no RX data */
    }
    return 0U;
}

void uwb_reg_write32(uint32_t regFileID, uint32_t value)
{
    (void)regFileID;
    (void)value;
}

/* ==========================================================================
 * Initialisation
 * ========================================================================== */

int32_t dwt_initialise(int32_t mode)
{
    (void)mode;
    return DWT_SUCCESS;
}

int32_t dwt_configure(dwt_config_t *config)
{
    (void)config;
    return DWT_SUCCESS;
}

int32_t dwt_probe(struct dwt_probe_s *probe_interf)
{
    (void)probe_interf;
    return DWT_SUCCESS;
}

struct dwchip_s *dwt_update_dw(struct dwchip_s *new_dw)
{
    (void)new_dw;
    return NULL;
}

/* ==========================================================================
 * Device identification
 * ========================================================================== */

uint8_t dwt_geticrefvolt(void)
{
    return 0U;
}

uint8_t dwt_geticreftemp(void)
{
    return 0U;
}

uint32_t dwt_getpartid(void)
{
    return 0U;
}

uint64_t dwt_getlotid(void)
{
    return 0ULL;
}

uint32_t dwt_readdevid(void)
{
    return (uint32_t)DWT_DW3000_DEV_ID;
}

uint8_t dwt_otprevision(void)
{
    return 0U;
}

/* ==========================================================================
 * Timing configuration
 * ========================================================================== */

void dwt_setrxaftertxdelay(uint32_t rxDelayTime)
{
    (void)rxDelayTime;
}

void dwt_setrxtimeout(uint32_t rx_time)
{
    (void)rx_time;
}

void dwt_setrxantennadelay(uint16_t antennaDly)
{
    (void)antennaDly;
}

uint16_t dwt_getrxantennadelay(void)
{
    return 0U;
}

void dwt_settxantennadelay(uint16_t antennaDly)
{
    (void)antennaDly;
}

uint16_t dwt_gettxantennadelay(void)
{
    return 0U;
}

/* ==========================================================================
 * Addressing / frame filtering
 * ========================================================================== */

void dwt_setpanid(uint16_t panID)
{
    (void)panID;
}

void dwt_setaddress16(uint16_t shortAddress)
{
    (void)shortAddress;
}

void dwt_configureframefilter(uint16_t enabletype, uint16_t filtermode)
{
    (void)enabletype;
    (void)filtermode;
}

void dwt_setdblrxbuffmode(dwt_dbl_buff_state_e dbl_buff_state,
                          dwt_dbl_buff_mode_e dbl_buff_mode)
{
    (void)dbl_buff_state;
    (void)dbl_buff_mode;
}

void dwt_setpreambledetecttimeout(uint16_t timeout)
{
    (void)timeout;
}

void dwt_setreferencetrxtime(uint32_t reftime)
{
    (void)reftime;
}

/* ==========================================================================
 * TX / RX — frame operations
 * ========================================================================== */

int32_t dwt_writetxdata(uint16_t txDataLength, uint8_t *txDataBytes,
                        uint16_t txBufferOffset)
{
    (void)txDataLength;
    (void)txDataBytes;
    (void)txBufferOffset;
    return DWT_SUCCESS;
}

void dwt_writetxfctrl(uint16_t txFrameLength, uint16_t txBufferOffset,
                      uint8_t ranging)
{
    (void)txFrameLength;
    (void)txBufferOffset;
    (void)ranging;
}

int32_t dwt_starttx(uint8_t mode)
{
    (void)mode;
    return DWT_SUCCESS;
}

int32_t dwt_rxenable(int32_t mode)
{
    (void)mode;
    return DWT_SUCCESS;
}

void dwt_readrxdata(uint8_t *buffer, uint16_t length, uint16_t rxBufferOffset)
{
    (void)buffer;
    (void)length;
    (void)rxBufferOffset;
}

void dwt_forcetrxoff(void)
{
    /* no-op */
}

void dwt_setdelayedtrxtime(uint32_t starttime)
{
    (void)starttime;
}

/* ==========================================================================
 * Timestamp reading
 * ========================================================================== */

uint32_t dwt_readtxtimestamplo32(void)
{
    return 0U;
}

uint32_t dwt_readrxtimestamplo32(dwt_ip_sts_segment_e segment)
{
    (void)segment;
    return 0U;
}

/* ==========================================================================
 * Interrupts
 * ========================================================================== */

void dwt_setinterrupt(uint32_t bitmask_lo, uint32_t bitmask_hi,
                      dwt_INT_options_e INT_options)
{
    (void)bitmask_lo;
    (void)bitmask_hi;
    (void)INT_options;
}

void dwt_writesysstatuslo(uint32_t mask)
{
    (void)mask;
}

void dwt_writesysstatushi(uint32_t mask)
{
    (void)mask;
}

/* ==========================================================================
 * Misc — stubs for functions our code does not call but the linker may need
 * ========================================================================== */

int32_t dwt_apiversion(void)
{
    return 0;
}

const char *dwt_version_string(void)
{
    return "stub";
}

void dwt_setcallbacks(dwt_callbacks_s *callbacks)
{
    (void)callbacks;
}

uint8_t dwt_checkirq(void)
{
    return 0U;
}

#endif /* UWB_STUB_MODE */
