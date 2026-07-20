/**
 * @file    config_store.h
 * @brief   EEPROM-backed device configuration store for UWB firmware.
 *
 * Stores and retrieves device configuration (role, ID, channel, antenna
 * delays, anchor positions, GPS origin, etc.) from an external I2C EEPROM
 * at address 0x50. Uses CRC32 for integrity verification.
 */

#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include "../shared/shared_config.h"

#define CONFIG_MAGIC     0x55424230  /* "UWB0" */
#define CONFIG_VERSION   1
#define EEPROM_ADDR      0x50
#define EEPROM_PAGE_SIZE 32
#define EEPROM_I2C_TIMEOUT 100

typedef enum { ROLE_TAG = 0, ROLE_ANCHOR = 1 } device_role_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t length;
    uint8_t  role;
    uint8_t  device_id;
    uint8_t  channel;
    uint8_t  reserved;
    uint16_t tx_ant_delay;
    uint16_t rx_ant_delay;
    float    anchor_x[4];
    float    anchor_y[4];
    float    anchor_z[4];
    double   origin_lat;
    double   origin_lon;
    float    origin_alt;
    uint32_t gps_baud;
    uint32_t crc32;
} device_config_t;

bool config_load(device_config_t *cfg);
bool config_save(const device_config_t *cfg);
void config_set_defaults(device_config_t *cfg, device_role_t role, uint8_t id);

#endif
