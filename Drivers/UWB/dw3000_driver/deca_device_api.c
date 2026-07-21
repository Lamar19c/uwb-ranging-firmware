/**
 * @file    deca_device_api.c
 * @brief   Qorvo DW3000 Device API — stub or real implementations.
 *
 * When UWB_STUB_MODE is defined, minimal stubs are compiled that return
 * success / expected values.  Otherwise the file emits a compile-time
 * error to remind you to integrate the real Qorvo driver.
 */

#include "deca_device_api.h"

#ifdef UWB_STUB_MODE

/* ==========================================================================
 * Initialisation
 * ========================================================================== */

int dwt_initialise(int config)
{
    (void)config;
    return 0;  /* DWT_SUCCESS */
}

int dwt_configure(dwt_config_t *config)
{
    (void)config;
    return 0;  /* DWT_SUCCESS */
}

/* ==========================================================================
 * Device identification
 * ========================================================================== */

uint32 dwt_readdevid(void)
{
    return DWT_DEVICE_ID;
}

/* ==========================================================================
 * Timing configuration
 * ========================================================================== */

void dwt_setrxaftertxdelay(uint32 rxAfterTxDelay)
{
    (void)rxAfterTxDelay;
}

void dwt_setrxtimeout(uint16 timeout)
{
    (void)timeout;
}

void dwt_setrxantennadelay(uint16 rxDelay)
{
    (void)rxDelay;
}

void dwt_settxantennadelay(uint16 txDelay)
{
    (void)txDelay;
}

/* ==========================================================================
 * Addressing / frame filtering
 * ========================================================================== */

void dwt_setpanid(uint16 panid)
{
    (void)panid;
}

void dwt_setaddress16(uint16 shortAddr)
{
    (void)shortAddr;
}

void dwt_enableframefilter(uint16 enable)
{
    (void)enable;
}

void dwt_setdblrxbuffmode(bool enable)
{
    (void)enable;
}

void dwt_setpreambledetecttimeout(uint16 timeout)
{
    (void)timeout;
}

/* ==========================================================================
 * TX / RX
 * ========================================================================== */

int dwt_writetxdata(uint16 txFrameLength, uint8 *txFrameBytes, uint16 txBufferOffset)
{
    (void)txFrameLength;
    (void)txFrameBytes;
    (void)txBufferOffset;
    return 0;  /* DWT_SUCCESS */
}

int dwt_writetxfctrl(uint16 txFrameLength, uint16 txBufferOffset, bool ranging)
{
    (void)txFrameLength;
    (void)txBufferOffset;
    (void)ranging;
    return 0;  /* DWT_SUCCESS */
}

int dwt_starttx(uint8 mode)
{
    (void)mode;
    return 0;  /* DWT_SUCCESS */
}

int dwt_rxenable(int mode)
{
    (void)mode;
    return 0;  /* DWT_SUCCESS */
}

int dwt_readrxdata(uint8 *buffer, uint16 length, uint16 rxBufferOffset)
{
    (void)buffer;
    (void)length;
    (void)rxBufferOffset;
    return 0;  /* DWT_SUCCESS */
}

int dwt_forcetrxoff(void)
{
    return 0;  /* DWT_SUCCESS */
}

int dwt_setdelayedtrxtime(uint32 starttime)
{
    (void)starttime;
    return 0;  /* DWT_SUCCESS */
}

uint32 dwt_readrxtimestamplo32(void)
{
    return 0u;
}

uint32 dwt_readtxtimestamplo32(void)
{
    return 0u;
}

/* ==========================================================================
 * Register-level access
 * ========================================================================== */

uint32 dwt_read32bitreg(uint32 regID)
{
    (void)regID;
    return 0u;
}

void dwt_write32bitreg(uint32 regID, uint32 regval)
{
    (void)regID;
    (void)regval;
}

void dwt_writetodevice(uint16 recordNumber, uint16 index,
                       uint32 regID, uint8 subAddr,
                       const uint8 *buffer, uint16 length)
{
    (void)recordNumber;
    (void)index;
    (void)regID;
    (void)subAddr;
    (void)buffer;
    (void)length;
}

void dwt_readfromdevice(uint16 recordNumber, uint16 index,
                        uint32 regID, uint8 subAddr,
                        uint8 *buffer, uint16 length)
{
    (void)recordNumber;
    (void)index;
    (void)regID;
    (void)subAddr;
    (void)buffer;
    (void)length;
}

/* ==========================================================================
 * Interrupts
 * ========================================================================== */

void dwt_write32bitoffsetreg(int regFileID, int regOffset, uint32 regval)
{
    (void)regFileID;
    (void)regOffset;
    (void)regval;
}

void dwt_write16bitoffsetreg(int regFileID, int regOffset, uint16 regval)
{
    (void)regFileID;
    (void)regOffset;
    (void)regval;
}

void dwt_enableinterrupt(uint32 mask)
{
    (void)mask;
}

uint32 dwt_read32bitoffsetreg(int regFileID, int regOffset)
{
    (void)regFileID;
    (void)regOffset;
    return 0u;
}

#else

#error "Real Qorvo DW3000 driver required. Define UWB_STUB_MODE=1 for stub."

#endif
