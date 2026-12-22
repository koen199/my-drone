#include <stdint.h>
#include "main.h"
#include "icm42670p.h"
#include "gps.h"
#include "sensors.h"

//Set from interrupts, cleared when the data is read
static volatile uint8_t imu_ready = 0;
static volatile uint8_t gps_ready = 0;   //TODO: set by the GPS driver once it exists

static ImuSamples_t batch;
static int batch_next = 0;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == IMU_INT_Pin) imu_ready = 1;
}

int sensors_init(void)
{
    if(icm42670p_configure() != HAL_OK) return -1;
    if(icm42670p_configure_fifo() != HAL_OK) return -1;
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

//TODO: barometer chip and driver; subtract the start altitude so z shares the filter's origin
int sensors_read_baro(float *altitude)
{
    (void)altitude;
    return 0;
}
