#include "main.h"
#include "stm32h7xx_hal.h"
#include <stdint.h>
#include "icm42670p.h"

static HAL_StatusTypeDef wait_mclk_ready(void){
    uint32_t start = HAL_GetTick(); 
    uint8_t data = 0; 
    HAL_StatusTypeDef status;
    while(HAL_GetTick() - start < 10){ //Wait for max 10ms for the sensor to be ready
        status = icm42670p_bus_read(REG_MCLK_RDY, &data, 1); 
        if(status != HAL_OK) return status; 
        if(data & (1 << 3)) return HAL_OK; //If bit 3 is high the sensor is ready        
    }
    return HAL_TIMEOUT;
}

static HAL_StatusTypeDef write_memreg1_register(uint8_t mem_reg, uint8_t *pData, uint16_t size){
    HAL_StatusTypeDef status;
    uint8_t sel_w = 0;
    status = icm42670p_bus_write(REG_BLK_SEL_W, &sel_w, 1); //Enable write to MREG1
    if(status != HAL_OK) return status;
    status = icm42670p_bus_write(REG_MADDR_W, &mem_reg, 1);
    if(status != HAL_OK) return status;
    status = icm42670p_bus_write(REG_M_W, pData, size);
    if(status != HAL_OK) return status;
    HAL_Delay(1);   // wait 1 ms
    return HAL_OK;
}

HAL_StatusTypeDef icm42670p_read_who_am_i(uint8_t *who_am_i){
    return icm42670p_bus_read(REG_WHO_AM_I, who_am_i, 1);
}

HAL_StatusTypeDef icm42670p_configure(void){
    HAL_StatusTypeDef status;
    //Turn Gyro and acc both ON in low noise mode
    uint8_t data = 0;
    //Accelerometer low noise mode
    data |= (1 << 0); 
    data |= (1 << 1);
    // Gyro in low noise mode
    data |= (1 << 2); 
    data |= (1 << 3); 
    status = icm42670p_bus_write(REG_PWR_MGMT0, &data, 1);
    if(status != HAL_OK) return status;
    HAL_Delay(1);

    //Set output data rate (ODR) and range of gyro
    data = IMU_ODR_BITS;
    data |= (GYRO_FS_SEL_BITS << 5); //Full range set by GYRO_FS_DPS
    status = icm42670p_bus_write(REG_GYRO_CONFIG0, &data, 1);
    if(status != HAL_OK) return status;

    //Set output data rate (ODR) and range of accelerometer
    data = IMU_ODR_BITS;
    data |= (ACCEL_FS_SEL_BITS << 5); //Full range set by ACCEL_FS_G
    status = icm42670p_bus_write(REG_ACCEL_CONFIG0, &data, 1);
    if(status != HAL_OK) return status;

    return HAL_OK;
}

HAL_StatusTypeDef icm42670p_configure_fifo(void){
    HAL_StatusTypeDef status;
    //The MREG1 writes below need the internal clock (MCLK) running: wait until it is ready
    status = wait_mclk_ready();
    if(status != HAL_OK) return status;

    //Configure interrupt properties
    uint8_t data = 0;
    data |= (1 << 0); //INT1 active high
    data |= (1 << 1); //INT1 is push/pull
    data |= (1 << 2); //INT1 in latched mode
    status = icm42670p_bus_write(REG_INT_CONFIG, &data, 1);
    if(status != HAL_OK) return status;

    //Interrupt config
    data = (1 << 3); // Clear on FIFO interrupt 1Byte Read after WM is reached
    data |= (1 << 4); //Clear INT_STATUS_DRDY when read
    data |= (1 << 5); //Clear INT_STATUS_DRDY when sensor register is read
    status = write_memreg1_register(REG_INT_CONFIG0, &data, 1);
    if(status != HAL_OK) return status;

    //Set FIFO watermark
    uint8_t fifo_wm_low = IMU_FIFO_WATERMARK_RECORD_COUNT & 0xFF;
    uint8_t fifo_wm_high = (IMU_FIFO_WATERMARK_RECORD_COUNT >> 8) & 0xFF;
    status = icm42670p_bus_write(REG_FIFO_CONFIG2, &fifo_wm_low, 1);
    if(status != HAL_OK) return status;
    status = icm42670p_bus_write(REG_FIFO_CONFIG3, &fifo_wm_high, 1);
    if(status != HAL_OK) return status;

    //Route FIFO watermark reached to INT1
    data = (1 << 2);
    status = icm42670p_bus_write(REG_INT_SOURCE0, &data, 1);
    if(status != HAL_OK) return status;

    //FIFO data settings
    data = (1 << 4); //FIFO Sensor data in big-endian format
    data |= (1 << 5); //FIFO count and lost packet count in big-endian
    data |= (1 << 6); //FIFO count in records not bytes (16 or 8 bytes)
    status = icm42670p_bus_write(REG_INTF_CONFIG0, &data, 1);
    if(status != HAL_OK) return status;

    //Timestamp settings
    data = 1; //Enable timestamp register
    status = write_memreg1_register(REG_TMST_CONFIG1, &data, 1);
    if(status != HAL_OK) return status;

    //FIFO config 5 settings - packet confguration. This configures packet as type 3
    data = 1; //Enable acceleration in packet
    data |= (1 << 1); //Enable gyro in packet
    data |= (1 << 5); //Generate an watermark interrupt everytime a packet is added to the FIFO when it exceeds the FIFO_WM
    status = write_memreg1_register(REG_FIFO_CONFIG5, &data, 1);
    if(status != HAL_OK) return status;

    //FIFO config 6 settings
    data = 1; //Recommended setting when too wake up the system oscilator
    status = write_memreg1_register(REG_FIFO_CONFIG6, &data, 1);
    if(status != HAL_OK) return status;

    //Enable FIFO
    data = 0; //FIFO not bypassed
    status = icm42670p_bus_write(REG_FIFO_CONFIG1, &data, 1);
    if(status != HAL_OK) return status;
    return HAL_OK;
}

//Combine two bytes (big-endian: high byte first) into a signed 16-bit value
static int16_t read_int16_be(const uint8_t *bytes){
    return (int16_t)( (bytes[0] << 8) | bytes[1] );
}

static HAL_StatusTypeDef parse_fifo_packet(ImuSample_t *p_imu_sample, const uint8_t *packet){
    //Read FIFO header to check data is valid
    uint8_t header = packet[0];
    if(header & (1 << 7)) return HAL_ERROR; //FIFO empty marker
    if(!(header & (1 << 6)) || !(header & (1 << 5))) return HAL_ERROR;  // HEADER_ACCEL / HEADER_GYRO are in the packet

    //Gyro and acceleration
    //Raw value -32768..32767 maps to -full scale..+full scale
    const float max_range = 32768.0f;
    const float accel_scale = ACCEL_FS_G * GRAVITY_MAGNITUDE / max_range;   //raw -> m/s^2
    const float gyro_scale = GYRO_FS_DPS * PI / 180.0f / max_range; //raw -> rad/s

    //Accel X, Y, Z at bytes 1-6, gyro X, Y, Z at bytes 7-12
    p_imu_sample->accel = (vec3){
        .x = read_int16_be(&packet[1]) * accel_scale,
        .y = read_int16_be(&packet[3]) * accel_scale,
        .z = read_int16_be(&packet[5]) * accel_scale
    };
    p_imu_sample->gyro = (vec3){
        .x = read_int16_be(&packet[7])  * gyro_scale,
        .y = read_int16_be(&packet[9])  * gyro_scale,
        .z = read_int16_be(&packet[11]) * gyro_scale
    };

    //Temperature
    int8_t temperature_raw = (int8_t)packet[0x0D]; 
    p_imu_sample->temperature = temperature_raw/2.0f + 25.0f;

    //Timestamp
    p_imu_sample->timestamp = (uint16_t) ((packet[0x0E] << 8) | packet[0x0F]);
    return HAL_OK;
}

HAL_StatusTypeDef icm42670p_read_fifo(ImuSamples_t *p_imu_samples){
    HAL_StatusTypeDef status;
    uint8_t fifo_count_bytes[2];

    //One burst from COUNTH: reading COUNTH latches COUNTL
    status = icm42670p_bus_read(REG_FIFO_COUNTH, fifo_count_bytes, 2);
    if(status != HAL_OK) return status;

    p_imu_samples->nbr_samples = 0;
    uint16_t fifo_count = (fifo_count_bytes[0] << 8) | fifo_count_bytes[1];
    if(fifo_count == 0) return HAL_OK;
    if(fifo_count > FIFO_MAX_NBR_PACKETS) fifo_count = FIFO_MAX_NBR_PACKETS;
    static uint8_t fifo_data[FIFO_MAX_NBR_BYTES];
    status = icm42670p_bus_read(REG_FIFO_DATA, fifo_data, fifo_count * FIFO_PACKET_BYTE_SIZE);  
    if(status != HAL_OK) return status;

    
    //Skip invalid or empty-marker packets: one bad packet must not discard the whole batch
    for(uint16_t i = 0; i < fifo_count; i++){
        const uint8_t *packet = &fifo_data[FIFO_PACKET_BYTE_SIZE*i];
        if(parse_fifo_packet(&(p_imu_samples->samples[p_imu_samples->nbr_samples]), packet) == HAL_OK){
            p_imu_samples->nbr_samples++;
        }
    }
    return HAL_OK;
}