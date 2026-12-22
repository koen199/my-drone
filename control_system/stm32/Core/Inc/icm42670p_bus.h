#ifndef ICM42670P_BUS_H
#define ICM42670P_BUS_H

#include <stdint.h>
#include "main.h"

//Register transport, implemented by icm42670p_spi.c or icm42670p_i2c.c (IMU_BUS in CMakeLists.txt)

#define IMU_BUS_TIMEOUT_MS 100

HAL_StatusTypeDef icm42670p_bus_init(void);
HAL_StatusTypeDef icm42670p_bus_read(uint8_t reg, uint8_t *pData, uint16_t size);
HAL_StatusTypeDef icm42670p_bus_write(uint8_t reg, uint8_t *pData, uint16_t size);

#endif
