/**
 * @file    deca_port.h
 * @brief   Declarations for platform-specific hardware control functions.
 *
 * Functions such as decamutexon/off, deca_sleep, and deca_usleep are declared
 * by the Qorvo driver (deca_device_api.h) — this header only covers the
 * hardware-level functions that the driver does not declare itself.
 */

#ifndef DECA_PORT_H
#define DECA_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

void reset_DWIC(void);
void wakeup_device_with_io(void);

#ifdef __cplusplus
}
#endif

#endif /* DECA_PORT_H */
