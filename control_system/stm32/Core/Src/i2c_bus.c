#include "main.h"
#include "stm32h7xx_hal.h"
#include <stdint.h>
#include "i2c_bus.h"

//I2C1 on the Nucleo Arduino header: SCL = PB8 (D15), SDA = PB9 (D14)
#define I2C_BUS_SCL_PIN GPIO_PIN_8
#define I2C_BUS_SDA_PIN GPIO_PIN_9
#define I2C_BUS_GPIO_PORT GPIOB

//400 kHz fast mode for an 80 MHz I2C kernel clock (PCLK1)
#define I2C_BUS_TIMING 0x10721D3A

static I2C_HandleTypeDef hi2c;
static uint8_t initialized = 0;

static void delay_half_clock(void){
    for(volatile int i = 0; i < 200; i++){}
}

//A reset in the middle of a read can leave a sensor holding SDA low: clock it out and send a STOP
static void bus_recover(void){
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = I2C_BUS_SCL_PIN | I2C_BUS_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(I2C_BUS_GPIO_PORT, I2C_BUS_SCL_PIN | I2C_BUS_SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_Init(I2C_BUS_GPIO_PORT, &gpio);
    delay_half_clock();

    for(int i = 0; i < 9 && HAL_GPIO_ReadPin(I2C_BUS_GPIO_PORT, I2C_BUS_SDA_PIN) == GPIO_PIN_RESET; i++){
        HAL_GPIO_WritePin(I2C_BUS_GPIO_PORT, I2C_BUS_SCL_PIN, GPIO_PIN_RESET);
        delay_half_clock();
        HAL_GPIO_WritePin(I2C_BUS_GPIO_PORT, I2C_BUS_SCL_PIN, GPIO_PIN_SET);
        delay_half_clock();
    }

    HAL_GPIO_WritePin(I2C_BUS_GPIO_PORT, I2C_BUS_SCL_PIN, GPIO_PIN_RESET);
    delay_half_clock();
    HAL_GPIO_WritePin(I2C_BUS_GPIO_PORT, I2C_BUS_SDA_PIN, GPIO_PIN_RESET);
    delay_half_clock();
    HAL_GPIO_WritePin(I2C_BUS_GPIO_PORT, I2C_BUS_SCL_PIN, GPIO_PIN_SET);
    delay_half_clock();
    HAL_GPIO_WritePin(I2C_BUS_GPIO_PORT, I2C_BUS_SDA_PIN, GPIO_PIN_SET);
    delay_half_clock();
}

HAL_StatusTypeDef i2c_bus_init(void){
    if(initialized) return HAL_OK;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    bus_recover();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = I2C_BUS_SCL_PIN | I2C_BUS_SDA_PIN;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(I2C_BUS_GPIO_PORT, &gpio);

    hi2c.Instance = I2C1;
    hi2c.Init.Timing = I2C_BUS_TIMING;
    hi2c.Init.OwnAddress1 = 0;
    hi2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c.Init.OwnAddress2 = 0;
    hi2c.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_StatusTypeDef status = HAL_I2C_Init(&hi2c);
    if(status != HAL_OK) return status;

    status = HAL_I2CEx_ConfigAnalogFilter(&hi2c, I2C_ANALOGFILTER_ENABLE);
    if(status != HAL_OK) return status;
    status = HAL_I2CEx_ConfigDigitalFilter(&hi2c, 0);
    if(status != HAL_OK) return status;

    initialized = 1;
    return HAL_OK;
}

HAL_StatusTypeDef i2c_bus_read(uint8_t addr, uint8_t reg, uint8_t *pData, uint16_t size, uint32_t timeout_ms){
    return HAL_I2C_Mem_Read(&hi2c, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, pData, size, timeout_ms);
}

HAL_StatusTypeDef i2c_bus_write(uint8_t addr, uint8_t reg, uint8_t *pData, uint16_t size, uint32_t timeout_ms){
    return HAL_I2C_Mem_Write(&hi2c, addr << 1, reg, I2C_MEMADD_SIZE_8BIT, pData, size, timeout_ms);
}
