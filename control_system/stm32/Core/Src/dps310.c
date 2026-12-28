#include "main.h"
#include <stdint.h>
#include "i2c_bus.h"
#include "dps310.h"

//Registers
#define REG_PSR_B2 0x00
#define REG_PRS_CFG 0x06
#define REG_TMP_CFG 0x07
#define REG_MEAS_CFG 0x08
#define REG_CFG_REG 0x09
#define REG_RESET 0x0C
#define REG_PRODUCT_ID 0x0D
#define REG_COEF 0x10
#define REG_COEF_SRCE 0x28
#define REG_TEMP_FIX_STATUS 0x32

#define DPS310_PRODUCT_ID 0x10
#define SOFT_RESET 0x09

//MEAS_CFG
#define MEAS_PRS_RDY (1 << 4)
#define MEAS_SENSOR_RDY (1 << 6)
#define MEAS_COEF_RDY (1 << 7)
#define MEAS_CONTINUOUS_PRS_TMP 0b111

#define NBR_COEF_BYTES 18
#define BUS_TIMEOUT_MS 5
#define RESET_TIME_MS 50
#define READY_TIMEOUT_MS 100

static struct{
    float c0, c1;
    float c00, c10, c20, c30;
    float c01, c11, c21;
} coef;

static HAL_StatusTypeDef read_registers(uint8_t reg, uint8_t *pData, uint16_t size){
    return i2c_bus_read(DPS310_I2C_ADDR, reg, pData, size, BUS_TIMEOUT_MS);
}

static HAL_StatusTypeDef write_register(uint8_t reg, uint8_t value){
    return i2c_bus_write(DPS310_I2C_ADDR, reg, &value, 1, BUS_TIMEOUT_MS);
}

//Interpret the lowest nbr_bits of value as a two's complement number
static int32_t sign_extend(uint32_t value, int nbr_bits){
    const uint32_t sign_bit = 1UL << (nbr_bits - 1);
    const uint32_t lower_bits = sign_bit - 1;   //All bits below the sign bit
    const uint32_t upper_bits = ~lower_bits;    //The sign bit and all bits above it
    if(value & sign_bit) value |= upper_bits;   //Negative: set all the upper bits to 1
    return (int32_t)value;
}

static float read_int16_be(const uint8_t *bytes){
    return (float)sign_extend(((uint32_t)bytes[0] << 8) | bytes[1], 16);
}

static float read_int24_be(const uint8_t *bytes){
    return (float)sign_extend(((uint32_t)bytes[0] << 16) | ((uint32_t)bytes[1] << 8) | bytes[2], 24);
}

static HAL_StatusTypeDef wait_ready(void){
    const uint8_t ready = MEAS_SENSOR_RDY | MEAS_COEF_RDY;
    const uint32_t start = HAL_GetTick();
    while(HAL_GetTick() - start < READY_TIMEOUT_MS){
        uint8_t data = 0;
        HAL_StatusTypeDef status = read_registers(REG_MEAS_CFG, &data, 1);
        if(status != HAL_OK) return status;
        if((data & ready) == ready) return HAL_OK;
        HAL_Delay(1);
    }
    return HAL_TIMEOUT;
}

static HAL_StatusTypeDef read_coefficients(void){
    uint8_t b[NBR_COEF_BYTES];
    HAL_StatusTypeDef status = read_registers(REG_COEF, b, NBR_COEF_BYTES);
    if(status != HAL_OK) return status;

    coef.c0  = (float)sign_extend(((uint32_t)b[0] << 4) | (b[1] >> 4), 12);
    coef.c1  = (float)sign_extend(((uint32_t)(b[1] & 0x0F) << 8) | b[2], 12);
    coef.c00 = (float)sign_extend(((uint32_t)b[3] << 12) | ((uint32_t)b[4] << 4) | (b[5] >> 4), 20);
    coef.c10 = (float)sign_extend(((uint32_t)(b[5] & 0x0F) << 16) | ((uint32_t)b[6] << 8) | b[7], 20);
    coef.c01 = read_int16_be(&b[8]);
    coef.c11 = read_int16_be(&b[10]);
    coef.c20 = read_int16_be(&b[12]);
    coef.c21 = read_int16_be(&b[14]);
    coef.c30 = read_int16_be(&b[16]);
    return HAL_OK;
}

//Some parts report ~60 degC at room temperature. Undocumented registers, same sequence as the Linux dps310 driver.
static HAL_StatusTypeDef correct_temperature(void){
    uint8_t data = 0;
    HAL_StatusTypeDef status = read_registers(REG_TEMP_FIX_STATUS, &data, 1);
    if(status != HAL_OK) return status;
    if(data & (1 << 1)) return HAL_OK; //Not affected

    static const uint8_t sequence[][2] = {
        {0x0E, 0xA5}, {0x0F, 0x96}, {0x62, 0x02}, {0x0E, 0x00}, {0x0F, 0x00}
    };
    for(unsigned i = 0; i < sizeof(sequence) / sizeof(sequence[0]); i++){
        status = write_register(sequence[i][0], sequence[i][1]);
        if(status != HAL_OK) return status;
    }
    return HAL_OK;
}

HAL_StatusTypeDef dps310_init(void){
    HAL_StatusTypeDef status = i2c_bus_init();
    if(status != HAL_OK) return status;

    uint8_t data = 0;
    status = read_registers(REG_PRODUCT_ID, &data, 1);
    if(status != HAL_OK) return status;
    if(data != DPS310_PRODUCT_ID) return HAL_ERROR;

    status = write_register(REG_RESET, SOFT_RESET);
    if(status != HAL_OK) return status;
    HAL_Delay(RESET_TIME_MS);
    status = wait_ready();
    if(status != HAL_OK) return status;

    status = read_coefficients();
    if(status != HAL_OK) return status;
    status = correct_temperature();
    if(status != HAL_OK) return status;

    status = write_register(REG_PRS_CFG, (DPS310_RATE_BITS << 4) | DPS310_PRESSURE_OSR_BITS);
    if(status != HAL_OK) return status;

    //Bit 7 selects the temperature sensor: use the one the coefficients are based on
    status = read_registers(REG_COEF_SRCE, &data, 1);
    if(status != HAL_OK) return status;
    status = write_register(REG_TMP_CFG, (data & (1 << 7)) | (DPS310_RATE_BITS << 4));
    if(status != HAL_OK) return status;

    //The pressure result must be shifted when oversampling more than 8 times
    status = write_register(REG_CFG_REG, DPS310_PRESSURE_OSR > 8 ? (1 << 2) : 0);
    if(status != HAL_OK) return status;

    return write_register(REG_MEAS_CFG, MEAS_CONTINUOUS_PRS_TMP);
}

HAL_StatusTypeDef dps310_read(Dps310Sample_t *p_sample, int *is_new){
    *is_new = 0;
    uint8_t meas_cfg = 0;
    HAL_StatusTypeDef status = read_registers(REG_MEAS_CFG, &meas_cfg, 1);
    if(status != HAL_OK) return status;
    if(!(meas_cfg & MEAS_PRS_RDY)) return HAL_OK;

    //Pressure at bytes 0-2, temperature at bytes 3-5
    uint8_t raw[6];
    status = read_registers(REG_PSR_B2, raw, sizeof(raw));
    if(status != HAL_OK) return status;

    //Compensation: datasheet section 4.9
    const float p = read_int24_be(&raw[0]) / DPS310_PRESSURE_SCALE;
    const float t = read_int24_be(&raw[3]) / DPS310_TEMPERATURE_SCALE;
    p_sample->pressure = coef.c00 + p * (coef.c10 + p * (coef.c20 + p * coef.c30))
                       + t * coef.c01 + t * p * (coef.c11 + p * coef.c21);
    p_sample->temperature = 0.5f * coef.c0 + coef.c1 * t;
    *is_new = 1;
    return HAL_OK;
}
