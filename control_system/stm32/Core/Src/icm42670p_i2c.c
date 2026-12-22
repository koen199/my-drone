#include "main.h"
#include "stm32h7xx_hal.h"
#include <stdint.h>
#include "icm42670p_bus.h"

//6DOF IMU 22 Click: ADDR SEL jumper left -> 0x68, right -> 0x69
#define ICM42670P_I2C_ADDR (0x68 << 1)

//I2C1 on the Nucleo Arduino header: SCL = PB8 (D15), SDA = PB9 (D14)
#define IMU_I2C_SCL_PIN GPIO_PIN_8
#define IMU_I2C_SDA_PIN GPIO_PIN_9
#define IMU_I2C_GPIO_PORT GPIOB

//400 kHz fast mode for an 80 MHz I2C kernel clock (PCLK1)
#define IMU_I2C_TIMING 0x10721D3A

static I2C_HandleTypeDef hi2c_imu;

static void delay_half_clock(void){
    for(volatile int i = 0; i < 200; i++){}
}

//A reset in the middle of a read can leave the IMU holding SDA low: clock it out and send a STOP
static void bus_recover(void){
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_WritePin(IMU_I2C_GPIO_PORT, IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    HAL_GPIO_Init(IMU_I2C_GPIO_PORT, &gpio);
    delay_half_clock();

    for(int i = 0; i < 9 && HAL_GPIO_ReadPin(IMU_I2C_GPIO_PORT, IMU_I2C_SDA_PIN) == GPIO_PIN_RESET; i++){
        HAL_GPIO_WritePin(IMU_I2C_GPIO_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_RESET);
        delay_half_clock();
        HAL_GPIO_WritePin(IMU_I2C_GPIO_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
        delay_half_clock();
    }

    HAL_GPIO_WritePin(IMU_I2C_GPIO_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_RESET);
    delay_half_clock();
    HAL_GPIO_WritePin(IMU_I2C_GPIO_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_RESET);
    delay_half_clock();
    HAL_GPIO_WritePin(IMU_I2C_GPIO_PORT, IMU_I2C_SCL_PIN, GPIO_PIN_SET);
    delay_half_clock();
    HAL_GPIO_WritePin(IMU_I2C_GPIO_PORT, IMU_I2C_SDA_PIN, GPIO_PIN_SET);
    delay_half_clock();
}

HAL_StatusTypeDef icm42670p_bus_init(void){
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    bus_recover();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = IMU_I2C_SCL_PIN | IMU_I2C_SDA_PIN;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(IMU_I2C_GPIO_PORT, &gpio);

    hi2c_imu.Instance = I2C1;
    hi2c_imu.Init.Timing = IMU_I2C_TIMING;
    hi2c_imu.Init.OwnAddress1 = 0;
    hi2c_imu.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c_imu.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c_imu.Init.OwnAddress2 = 0;
    hi2c_imu.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c_imu.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c_imu.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_StatusTypeDef status = HAL_I2C_Init(&hi2c_imu);
    if(status != HAL_OK) return status;

    status = HAL_I2CEx_ConfigAnalogFilter(&hi2c_imu, I2C_ANALOGFILTER_ENABLE);
    if(status != HAL_OK) return status;
    return HAL_I2CEx_ConfigDigitalFilter(&hi2c_imu, 0);
}

HAL_StatusTypeDef icm42670p_bus_read(uint8_t reg, uint8_t *pData, uint16_t size){
    return HAL_I2C_Mem_Read(&hi2c_imu, ICM42670P_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, pData, size, IMU_BUS_TIMEOUT_MS);
}

HAL_StatusTypeDef icm42670p_bus_write(uint8_t reg, uint8_t *pData, uint16_t size){
    return HAL_I2C_Mem_Write(&hi2c_imu, ICM42670P_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, pData, size, IMU_BUS_TIMEOUT_MS);
}
