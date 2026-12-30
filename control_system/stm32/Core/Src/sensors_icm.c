#include <stdint.h>
#include <stdio.h>
#include "main.h"
#include "icm42670p.h"
#include "dps310.h"
#include "baro.h"
#include "gps.h"
#include "sensors.h"
#include "sensors_icm.h"

//Set from interrupts, cleared when the data is read
static volatile uint8_t imu_ready = 0;
static volatile uint8_t gps_ready = 0;   //TODO: set by the GPS driver once it exists

static ImuSamples_t batch;
static int batch_next = 0;

#define BARO_POLL_PERIOD_MS 10
#define BARO_SETTLE_SAMPLES 2
#define BARO_REF_SAMPLES 8

static float baro_ref_pressure;      //[Pa]
static float baro_ref_temperature;   //[degC]
static float baro_pressure;          //[Pa], latest reading
static uint32_t baro_last_poll_ms = 0;

//Averages the pressure at the start position, which becomes z = 0. Keep the drone still.
static int baro_calibrate(void)
{
    const uint32_t timeout_ms = 2 * (BARO_SETTLE_SAMPLES + BARO_REF_SAMPLES) * DPS310_PERIOD_MS;
    const uint32_t start = HAL_GetTick();
    float pressure_sum = 0.0f;
    float temperature_sum = 0.0f;
    int n = 0;

    while(n < BARO_SETTLE_SAMPLES + BARO_REF_SAMPLES){
        if(HAL_GetTick() - start > timeout_ms) return -1;

        Dps310Sample_t sample;
        int is_new;
        if(dps310_read(&sample, &is_new) != HAL_OK) return -1;
        if(!is_new){
            HAL_Delay(BARO_POLL_PERIOD_MS);
            continue;
        }
        baro_pressure = sample.pressure;
        if(n >= BARO_SETTLE_SAMPLES){
            pressure_sum += sample.pressure;
            temperature_sum += sample.temperature;
        }
        n++;
    }
    baro_ref_pressure = pressure_sum / BARO_REF_SAMPLES;
    baro_ref_temperature = temperature_sum / BARO_REF_SAMPLES;
    return 0;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == IMU_INT_Pin) imu_ready = 1;
}

int sensors_init(void)
{
    if(icm42670p_bus_init() != HAL_OK){
        printf("IMU: bus init failed\r\n");
        return -1;
    }
    uint8_t who_am_i = 0;
    if(icm42670p_read_who_am_i(&who_am_i) != HAL_OK){
        printf("IMU: bus transfer failed\r\n");
        return -1;
    }
    //0x00 or 0xFF: nothing drives MISO (wiring, power or chip select)
    printf("IMU WHO_AM_I: 0x%02X (expected 0x%02X)\r\n", who_am_i, ICM42670P_WHO_AM_I);

    //Baro before the IMU FIFO: its calibration takes seconds, long enough to overflow the IMU FIFO
    if(dps310_init() != HAL_OK){
        printf("Baro: init failed\r\n");
        return -1;
    }
    if(baro_calibrate() != 0){
        printf("Baro: calibration failed\r\n");
        return -1;
    }
    printf("Baro reference: %.1f Pa, %.1f degC\r\n", baro_ref_pressure, baro_ref_temperature);

    if(icm42670p_configure() != HAL_OK || icm42670p_configure_fifo() != HAL_OK){
        printf("IMU: init failed\r\n");
        return -1;
    }
    batch.nbr_samples = 0;
    batch_next = 0;
    return 0;
}

int sensors_read_imu(ImuSample_t *out, int max_samples)
{
    //INT1 is latched: a pin still high means unread data, even if the edge was missed
    const int int_high = HAL_GPIO_ReadPin(IMU_INT_GPIO_Port, IMU_INT_Pin) == GPIO_PIN_SET;
    if(batch_next >= batch.nbr_samples && (imu_ready || int_high)){
        imu_ready = 0;
        batch_next = 0;
        if(icm42670p_read_fifo(&batch) != HAL_OK){
            batch.nbr_samples = 0;
            return 0;
        }
    }

    int n = 0;
    while(n < max_samples && batch_next < batch.nbr_samples){
        out[n++] = batch.samples[batch_next++];
    }
    return n;
}

int sensors_read_gps(vec3 *position, vec3 *velocity)
{
    if(!gps_ready) return 0;
    gps_ready = 0;

    float p[3], v[3];
    if(gps_fetch(p, v) != 0) return 0;
    *position = (vec3){p[0], p[1], p[2]};
    *velocity = (vec3){v[0], v[1], v[2]};
    return 1;
}

//TODO: real magnetometer (needs a separate chip). Until then yaw is gyro only.
int sensors_read_mag(vec3 *field)
{
    (void)field;
    return 0;
}

int sensors_read_baro(float *altitude)
{
    const uint32_t now = HAL_GetTick();
    if(now - baro_last_poll_ms < BARO_POLL_PERIOD_MS) return 0;
    baro_last_poll_ms = now;

    Dps310Sample_t sample;
    int is_new;
    if(dps310_read(&sample, &is_new) != HAL_OK || !is_new) return 0;
    baro_pressure = sample.pressure;
    *altitude = baro_altitude(sample.pressure, baro_ref_pressure, baro_ref_temperature);
    return 1;
}

float sensors_icm_get_pressure(void)
{
    return baro_pressure;
}
