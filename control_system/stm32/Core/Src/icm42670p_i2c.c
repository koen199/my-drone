#include "main.h"
#include <stdint.h>
#include "i2c_bus.h"
#include "icm42670p_bus.h"

//6DOF IMU 22 Click: ADDR SEL jumper left -> 0x68, right -> 0x69
#define ICM42670P_I2C_ADDR 0x68

HAL_StatusTypeDef icm42670p_bus_init(void){
    return i2c_bus_init();
}

HAL_StatusTypeDef icm42670p_bus_read(uint8_t reg, uint8_t *pData, uint16_t size){
    return i2c_bus_read(ICM42670P_I2C_ADDR, reg, pData, size, IMU_BUS_TIMEOUT_MS);
}

HAL_StatusTypeDef icm42670p_bus_write(uint8_t reg, uint8_t *pData, uint16_t size){
    return i2c_bus_write(ICM42670P_I2C_ADDR, reg, pData, size, IMU_BUS_TIMEOUT_MS);
}
