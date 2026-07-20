/**
 * @file    deca_device_api.h
 * @brief   Stub header — Qorvo DW3000 Device API type definitions and function
 *          declarations.
 *
 * This is a minimal stub that provides the types and signatures our firmware
 * references. When the real Qorvo `decawave-uwb-dw3000-c` driver is integrated,
 * replace this file with the official `deca_device_api.h` from the SDK.
 *
 * Integration guide:
 *   1. Clone / copy the Qorvo DW3000 driver into Drivers/UWB/dw3000_driver/
 *   2. Remove this stub header and deca_device_api.c
 *   3. Verify include paths in the Makefile point to the real driver
 */

#ifndef DECA_DEVICE_API_H
#define DECA_DEVICE_API_H

#include <stdint.h>
#include <stdbool.h>

/* ==========================================================================
 * Qorvo-style type aliases
 * ========================================================================== */

typedef uint8_t   uint8;
typedef uint16_t  uint16;
typedef uint32_t  uint32;
typedef uint64_t  uint64;

typedef int8_t    int8;
typedef int16_t   int16;
typedef int32_t   int32;
typedef int64_t   int64;

/* ==========================================================================
 * Device ID
 * ========================================================================== */

/** Expected DEV_ID register value for DWM3000 (0xDECA3000). */
#define DWT_DEVICE_ID           0xDECA3000

/* ==========================================================================
 * DWT constants — preamble / PRF / data-rate enums
 * ========================================================================== */

#define DWT_LOADUCODE           0x01u   /**< Load LDE microcode on init       */
#define DWT_LOADNONE            0x00u   /**< Skip microcode (persistent)      */

#define DWT_PRF_16M             16
#define DWT_PRF_64M             64

#define DWT_PLEN_4096           0x0Cu
#define DWT_PLEN_2048           0x28u
#define DWT_PLEN_1536           0x18u
#define DWT_PLEN_1024           0x08u
#define DWT_PLEN_512            0x34u
#define DWT_PLEN_256            0x24u
#define DWT_PLEN_128            0x14u
#define DWT_PLEN_64             0x04u

#define DWT_PAC8                8
#define DWT_PAC16               16
#define DWT_PAC32               32
#define DWT_PAC64               64

#define DWT_SFD_TX_STANDARD     0x00u
#define DWT_SFD_RX_STANDARD     0x00u

#define DWT_BR_110K             0
#define DWT_BR_850K             1
#define DWT_BR_6M8              2

#define DWT_PHRMODE_STD         0x00u
#define DWT_PHRMODE_EXT         0x02u

/* ==========================================================================
 * TX / RX mode flags
 * ========================================================================== */

#define DWT_START_TX_IMMEDIATE   0x00u
#define DWT_START_TX_DELAYED     0x01u
#define DWT_START_RX_IMMEDIATE   0x00u
#define DWT_RESPONSE_EXPECTED    0x02u

/* Frame filter enable bits (dwt_enableframefilter argument) */
#define DWT_FF_DATA_EN            0x04u    /**< Enable data frame reception    */
#define DWT_FF_ACK_EN             0x02u    /**< Enable ACK frame reception     */
#define DWT_FF_BEACON_EN          0x01u    /**< Enable beacon frame reception  */
#define DWT_FF_ALL_EN             0x07u    /**< Enable all frame types         */

/* ==========================================================================
 * Register file IDs (DWM3000 register space)
 * ========================================================================== */

#define SYS_STATUS_ID             0x0Fu   /**< System event status register        */
#define RX_FINFO_ID               0x10u   /**< RX frame info (length, etc.)        */

/* SYS_STATUS bit masks */
#define SYS_STATUS_RXFCG_BIT_MASK   (1u << 0)   /**< RX frame good (FCS OK)       */
#define SYS_STATUS_TXFRS_BIT_MASK   (1u << 7)   /**< TX frame sent                */
#define SYS_STATUS_ALL_RX_ERR       (0x0001u)   /**< RX error summary mask        */
#define SYS_STATUS_ALL_RX_TO        (0x2000u)   /**< RX timeout summary mask      */

/* RX_FINFO bit masks */
#define RX_FINFO_RXFLEN_MASK        0x07FFu     /**< RX frame length (11 bits)    */

/* ==========================================================================
 * Channel default configurations (stubs)
 * ========================================================================== */

/** Default configuration for DWM3000 channel 5 (6.5 GHz, 850 kbps). */
#define DWT_CH5_PRF64                                                                  \
    {                                                                                  \
        5,                 /* .chan           */                                       \
        DWT_PRF_64M,       /* .prf            */                                       \
        DWT_PLEN_128,      /* .txPreambLength */                                       \
        DWT_PAC8,          /* .rxPAC          */                                       \
        DWT_SFD_TX_STANDARD,  /* .txCode      */                                       \
        DWT_SFD_RX_STANDARD,  /* .rxCode      */                                       \
        DWT_BR_850K,       /* .dataRate       */                                       \
        DWT_PHRMODE_STD,   /* .phrMode        */                                       \
        129                 /* .sfdTO          */                                       \
    }

/** Default configuration for DWM3000 channel 9 (8 GHz, 850 kbps). */
#define DWT_CH9_PRF64                                                                  \
    {                                                                                  \
        9,                 /* .chan           */                                       \
        DWT_PRF_64M,       /* .prf            */                                       \
        DWT_PLEN_128,      /* .txPreambLength */                                       \
        DWT_PAC8,          /* .rxPAC          */                                       \
        DWT_SFD_TX_STANDARD,  /* .txCode      */                                       \
        DWT_SFD_RX_STANDARD,  /* .rxCode      */                                       \
        DWT_BR_850K,       /* .dataRate       */                                       \
        DWT_PHRMODE_STD,   /* .phrMode        */                                       \
        129                 /* .sfdTO          */                                       \
    }

/* ==========================================================================
 * Struct: dwt_config_t
 * ========================================================================== */

typedef struct {
    uint8  chan;            /**< UWB channel number (5 or 9 for DWM3000)       */
    uint8  prf;             /**< Pulse Repetition Frequency (16 or 64 MHz)     */
    uint8  txPreambLength;  /**< TX preamble length (code, not symbols)        */
    uint8  rxPAC;           /**< RX preamble acquisition chunk size            */
    uint8  txCode;          /**< TX preamble code (SFD)                        */
    uint8  rxCode;          /**< RX preamble code (SFD)                        */
    uint8  dataRate;        /**< Data rate (110k, 850k, 6.8M)                  */
    uint8  phrMode;         /**< PHR mode (standard or extended)               */
    uint16 sfdTO;           /**< SFD timeout in symbols                        */
} dwt_config_t;

/* ==========================================================================
 * Qorvo Device API — function declarations (stubs in deca_device_api.c)
 * ========================================================================== */

int      dwt_initialise(int config);
int      dwt_configure(dwt_config_t *config);
uint32   dwt_readdevid(void);
void     dwt_setrxaftertxdelay(uint32 rxAfterTxDelay);
void     dwt_setrxtimeout(uint16 timeout);
void     dwt_setrxantennadelay(uint16 rxDelay);
void     dwt_settxantennadelay(uint16 txDelay);
void     dwt_setpanid(uint16 panid);
void     dwt_setaddress16(uint16 shortAddr);
void     dwt_enableframefilter(uint16 enable);
void     dwt_setdblrxbuffmode(bool enable);
void     dwt_setpreambledetecttimeout(uint16 timeout);

/* TX / RX */
int      dwt_writetxdata(uint16 txFrameLength, uint8 *txFrameBytes, uint16 txBufferOffset);
int      dwt_writetxfctrl(uint16 txFrameLength, uint16 txBufferOffset, bool ranging);
int      dwt_starttx(uint8 mode);
int      dwt_rxenable(int mode);
int      dwt_readrxdata(uint8 *buffer, uint16 length, uint16 rxBufferOffset);
int      dwt_forcetrxoff(void);
int      dwt_setdelayedtrxtime(uint32 starttime);
uint32   dwt_readrxtimestamplo32(void);
uint32   dwt_readtxtimestamplo32(void);

/* Register read/write (for register-level HAL access) */
uint32   dwt_read32bitreg(uint32 regID);
void     dwt_write32bitreg(uint32 regID, uint32 regval);
void     dwt_writetodevice(uint16 recordNumber, uint16 index,
                           uint32 regID, uint8 subAddr,
                           const uint8 *buffer, uint16 length);
void     dwt_readfromdevice(uint16 recordNumber, uint16 index,
                            uint32 regID, uint8 subAddr,
                            uint8 *buffer, uint16 length);

/* Interrupts */
void     dwt_write32bitoffsetreg(int regFileID, int regOffset, uint32 regval);
void     dwt_write16bitoffsetreg(int regFileID, int regOffset, uint16 regval);
void     dwt_enableinterrupt(uint32 mask);
uint32   dwt_read32bitoffsetreg(int regFileID, int regOffset);

/* ==========================================================================
 * Port / platform functions — implemented in deca_port.c
 * ========================================================================== */

void     writetospi(uint16 headerLength, const uint8 *headerBuffer,
                    uint32 bodyLength, const uint8 *bodyBuffer);
void     readfromspi(uint16 headerLength, const uint8 *headerBuffer,
                     uint32 readlength, uint8 *readBuffer);
void     deca_sleep(unsigned int time_ms);
void     deca_usleep(unsigned int time_us);
void     deca_mtx_lock(void);
void     deca_mtx_unlock(void);
void     reset_DWIC(void);
void     wakeup_device_with_io(void);

#endif /* DECA_DEVICE_API_H */
