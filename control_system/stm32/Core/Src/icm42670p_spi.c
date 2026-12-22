#include "main.h"
#include "stm32h7xx_hal.h"
#include <spi.h>
#include <stdint.h>
#include "icm42670p_bus.h"

static void cs_select(void){
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
}

static void cs_deselect(void){
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
}

//SPI1 is set up by MX_SPI1_Init
HAL_StatusTypeDef icm42670p_bus_init(void){
    return HAL_OK;
}

HAL_StatusTypeDef icm42670p_bus_read(uint8_t reg, uint8_t *pData, uint16_t size){
    uint8_t read_reg = reg | (1 << 7);
    HAL_StatusTypeDef status;
    cs_select();
    status = HAL_SPI_Transmit(&hspi1, &read_reg, 1, IMU_BUS_TIMEOUT_MS);
    if(status == HAL_OK){
        status = HAL_SPI_Receive(&hspi1, pData, size, IMU_BUS_TIMEOUT_MS);
    }
    cs_deselect();
    return status;
}

HAL_StatusTypeDef icm42670p_bus_write(uint8_t reg, uint8_t *pData, uint16_t size){
    HAL_StatusTypeDef status;
    cs_select();
    status = HAL_SPI_Transmit(&hspi1, &reg, 1, IMU_BUS_TIMEOUT_MS); //Set the address to write to
    if(status == HAL_OK){
        status = HAL_SPI_Transmit(&hspi1, pData, size, IMU_BUS_TIMEOUT_MS); //write the actual data
    }
    cs_deselect();
    return status;
}
