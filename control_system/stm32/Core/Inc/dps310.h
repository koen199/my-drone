#ifndef DPS310_H
#define DPS310_H

#include <stdint.h>
#include "main.h"

//7-bit address: 0x77 with SDO high or floating, 0x76 with SDO to GND
#define DPS310_I2C_ADDR 0x77

//"Sports" settings of the datasheet: 4 Hz, 64x pressure oversampling, single temperature
#define DPS310_RATE_HZ 4
#define DPS310_PRESSURE_OSR 64

#define DPS310_PERIOD_MS (1000 / DPS310_RATE_HZ)

#if   DPS310_RATE_HZ == 1
  #define DPS310_RATE_BITS 0b000
#elif DPS310_RATE_HZ == 2
  #define DPS310_RATE_BITS 0b001
#elif DPS310_RATE_HZ == 4
  #define DPS310_RATE_BITS 0b010
#elif DPS310_RATE_HZ == 8
  #define DPS310_RATE_BITS 0b011
#elif DPS310_RATE_HZ == 16
  #define DPS310_RATE_BITS 0b100
#elif DPS310_RATE_HZ == 32
  #define DPS310_RATE_BITS 0b101
#else
  #error "DPS310_RATE_HZ must be 1, 2, 4, 8, 16 or 32"
#endif

//Scale factors: datasheet table 9. Measurement times: table 16.
#if   DPS310_PRESSURE_OSR == 8
  #define DPS310_PRESSURE_OSR_BITS 0b0011
  #define DPS310_PRESSURE_SCALE 7864320.0f
  #define DPS310_PRESSURE_TIME_US 14800
#elif DPS310_PRESSURE_OSR == 16
  #define DPS310_PRESSURE_OSR_BITS 0b0100
  #define DPS310_PRESSURE_SCALE 253952.0f
  #define DPS310_PRESSURE_TIME_US 27600
#elif DPS310_PRESSURE_OSR == 32
  #define DPS310_PRESSURE_OSR_BITS 0b0101
  #define DPS310_PRESSURE_SCALE 516096.0f
  #define DPS310_PRESSURE_TIME_US 53200
#elif DPS310_PRESSURE_OSR == 64
  #define DPS310_PRESSURE_OSR_BITS 0b0110
  #define DPS310_PRESSURE_SCALE 1040384.0f
  #define DPS310_PRESSURE_TIME_US 104400
#else
  #error "DPS310_PRESSURE_OSR must be 8, 16, 32 or 64"
#endif

//Single temperature measurement
#define DPS310_TEMPERATURE_SCALE 524288.0f
#define DPS310_TEMPERATURE_TIME_US 3600

#if DPS310_RATE_HZ * (DPS310_PRESSURE_TIME_US + DPS310_TEMPERATURE_TIME_US) >= 1000000
  #error "DPS310 measurements do not fit in the sample period: lower the rate or the oversampling"
#endif

typedef struct{
    float pressure;     //[Pa]
    float temperature;  //[degC], of the sensor itself
} Dps310Sample_t;

//Resets the sensor, reads its calibration and starts continuous measurements
HAL_StatusTypeDef dps310_init(void);

//Sets is_new to 1 and writes the sample if there is a new measurement, else sets it to 0
HAL_StatusTypeDef dps310_read(Dps310Sample_t *p_sample, int *is_new);

#endif
