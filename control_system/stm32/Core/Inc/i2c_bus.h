#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdint.h>
#include "main.h"

//I2C1, shared by the sensors. Blocking: do not call from interrupts.

//Safe to call more than once
HAL_StatusTypeDef i2c_bus_init(void);

//addr: 7-bit address, not shifted
HAL_StatusTypeDef i2c_bus_read(uint8_t addr, uint8_t reg, uint8_t *pData, uint16_t size, uint32_t timeout_ms);
HAL_StatusTypeDef i2c_bus_write(uint8_t addr, uint8_t reg, uint8_t *pData, uint16_t size, uint32_t timeout_ms);

#endif
