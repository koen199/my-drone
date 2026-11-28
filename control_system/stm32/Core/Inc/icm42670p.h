#ifndef ICM42670P_H
#define ICM42670P_H

#include <stdint.h>
#include "main.h"
#include "imu_types.h"
#include "constants.h"

#define SPI_TIMEOUT 100

#define IMU_FIFO_WATERMARK_RECORD_COUNT 32

#define GYRO_FS_DPS 500
#if   GYRO_FS_DPS == 2000
  #define GYRO_FS_SEL_BITS  0b00
#elif GYRO_FS_DPS == 1000
  #define GYRO_FS_SEL_BITS  0b01
#elif GYRO_FS_DPS == 500
  #define GYRO_FS_SEL_BITS  0b10
#elif GYRO_FS_DPS == 250
  #define GYRO_FS_SEL_BITS  0b11
#else
  #error "GYRO_FS_DPS must be 250, 500, 1000 or 2000"
#endif

#define ACCEL_FS_G 8
#if   ACCEL_FS_G == 16
  #define ACCEL_FS_SEL_BITS  0b00
#elif ACCEL_FS_G == 8
  #define ACCEL_FS_SEL_BITS  0b01
#elif ACCEL_FS_G == 4
  #define ACCEL_FS_SEL_BITS  0b10
#elif ACCEL_FS_G == 2
  #define ACCEL_FS_SEL_BITS  0b11
#else
  #error "ACCEL_FS_G must be 2, 4, 8 or 16"
#endif

//Registers
#define REG_FIFO_CONFIG1 0x28
#define REG_FIFO_CONFIG2 0x29
#define REG_FIFO_CONFIG3 0x2A
#define REG_INT_SOURCE0  0x2B
#define REG_INTF_CONFIG0 0x35
#define REG_TMST_CONFIG1 0x00
#define REG_BLK_SEL_W 0x79
#define REG_MADDR_W 0x7A
#define REG_M_W 0x7B
#define REG_FIFO_CONFIG5 0x01
#define REG_FIFO_CONFIG6 0x02
#define REG_INT_CONFIG0 0x04
#define REG_PWR_MGMT0 0x1F
#define REG_GYRO_CONFIG0 0x20
#define REG_ACCEL_CONFIG0 0x21
#define REG_INT_CONFIG 0x06
#define REG_MCLK_RDY 0x00
#define REG_FIFO_DATA 0x3F
#define REG_FIFO_COUNTH 0x3D
#define REG_FIFO_COUNTL 0x3E

#define FIFO_MAX_NBR_BYTES 2304
#define FIFO_PACKET_BYTE_SIZE 16   //packet type 3
#define FIFO_MAX_NBR_PACKETS (FIFO_MAX_NBR_BYTES / FIFO_PACKET_BYTE_SIZE)

typedef struct{
    uint8_t nbr_samples;
    ImuSample_t samples[FIFO_MAX_NBR_PACKETS];
} ImuSamples_t;

HAL_StatusTypeDef icm42670p_configure(void);
//Call after icm42670p_configure: MREG1 writes need the internal clock running
HAL_StatusTypeDef icm42670p_configure_fifo(void);
HAL_StatusTypeDef icm42670p_read_fifo(ImuSamples_t *p_imu_samples);

#endif
