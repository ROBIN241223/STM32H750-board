#ifndef DEVSCAN_HAL_H
#define DEVSCAN_HAL_H

#include "fc_devscan.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Scan SPI1, SPI2 (IMU WHO_AM_I) and I2C1 (all addresses). Task context only (blocking,
 * ~50 ms). Never call while armed: it occupies the buses the sensors share. */
uint32_t DevScan_Hal_Run(devscan_entry_t *out, uint32_t max);

#ifdef __cplusplus
}
#endif

#endif /* DEVSCAN_HAL_H */
