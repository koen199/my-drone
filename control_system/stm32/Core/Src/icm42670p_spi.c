#include "main.h"
#include "stm32h7xx_hal.h"
#include <stdint.h>
#include "icm42670p_bus.h"

//SPI1 on the Nucleo: SCK = PA5, MISO = PA6, MOSI = PD7. CS (PB1) is set up by MX_GPIO_Init
#define IMU_SPI_SCK_MISO_PINS (GPIO_PIN_5 | GPIO_PIN_6)
#define IMU_SPI_SCK_MISO_PORT GPIOA
#define IMU_SPI_MOSI_PIN GPIO_PIN_7
#define IMU_SPI_MOSI_PORT GPIOD

static SPI_HandleTypeDef hspi_imu;

static void cs_select(void){
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
}

static void cs_deselect(void){
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
}

HAL_StatusTypeDef icm42670p_bus_init(void){
    //Kernel clock from PLL1Q (40 MHz): prescaler 32 gives 1.25 MHz SCK
    RCC_PeriphCLKInitTypeDef clk = {0};
    clk.PeriphClockSelection = RCC_PERIPHCLK_SPI1;
    clk.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL;
    HAL_StatusTypeDef status = HAL_RCCEx_PeriphCLKConfig(&clk);
    if(status != HAL_OK) return status;

    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF5_SPI1;
    gpio.Pin = IMU_SPI_SCK_MISO_PINS;
    HAL_GPIO_Init(IMU_SPI_SCK_MISO_PORT, &gpio);
    gpio.Pin = IMU_SPI_MOSI_PIN;
    HAL_GPIO_Init(IMU_SPI_MOSI_PORT, &gpio);

    hspi_imu.Instance = SPI1;
    hspi_imu.Init.Mode = SPI_MODE_MASTER;
    hspi_imu.Init.Direction = SPI_DIRECTION_2LINES;
    hspi_imu.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi_imu.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi_imu.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi_imu.Init.NSS = SPI_NSS_SOFT;
    hspi_imu.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    hspi_imu.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi_imu.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi_imu.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi_imu.Init.CRCPolynomial = 0x0;
    hspi_imu.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
    hspi_imu.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
    hspi_imu.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
    hspi_imu.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi_imu.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
    hspi_imu.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
    hspi_imu.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
    hspi_imu.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
    hspi_imu.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
    hspi_imu.Init.IOSwap = SPI_IO_SWAP_DISABLE;
    return HAL_SPI_Init(&hspi_imu);
}

HAL_StatusTypeDef icm42670p_bus_read(uint8_t reg, uint8_t *pData, uint16_t size){
    uint8_t read_reg = reg | (1 << 7);
    HAL_StatusTypeDef status;
    cs_select();
    status = HAL_SPI_Transmit(&hspi_imu, &read_reg, 1, IMU_BUS_TIMEOUT_MS);
    if(status == HAL_OK){
        status = HAL_SPI_Receive(&hspi_imu, pData, size, IMU_BUS_TIMEOUT_MS);
    }
    cs_deselect();
    return status;
}

HAL_StatusTypeDef icm42670p_bus_write(uint8_t reg, uint8_t *pData, uint16_t size){
    HAL_StatusTypeDef status;
    cs_select();
    status = HAL_SPI_Transmit(&hspi_imu, &reg, 1, IMU_BUS_TIMEOUT_MS); //Set the address to write to
    if(status == HAL_OK){
        status = HAL_SPI_Transmit(&hspi_imu, pData, size, IMU_BUS_TIMEOUT_MS); //write the actual data
    }
    cs_deselect();
    return status;
}
