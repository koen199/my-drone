#include "sensors.h"
#include "sim_interface.h"

static ImuSample_t imu_queue[SIM_IMU_QUEUE_SIZE];
static int imu_head = 0;
static int imu_count = 0;

static vec3 gps_position;
static vec3 gps_velocity;
static int gps_new = 0;
static vec3 mag_field;
static int mag_new = 0;
static float baro_altitude;
static int baro_new = 0;

int sensors_init(void)
{
    imu_head = 0;
    imu_count = 0;
    gps_new = 0;
    mag_new = 0;
    baro_new = 0;
    return 0;
}

int sensors_read_imu(ImuSample_t *out, int max_samples)
{
    int n = 0;
    while(n < max_samples && imu_count > 0){
        out[n++] = imu_queue[imu_head];
        imu_head = (imu_head + 1) % SIM_IMU_QUEUE_SIZE;
        imu_count--;
    }
    return n;
}

int sensors_read_gps(vec3 *position, vec3 *velocity)
{
    if(!gps_new) return 0;
    gps_new = 0;
    *position = gps_position;
    *velocity = gps_velocity;
    return 1;
}

int sensors_read_mag(vec3 *field)
{
    if(!mag_new) return 0;
    mag_new = 0;
    *field = mag_field;
    return 1;
}

int sensors_read_baro(float *altitude)
{
    if(!baro_new) return 0;
    baro_new = 0;
    *altitude = baro_altitude;
    return 1;
}

int sim_push_imu(uint32_t timestamp_us,
                 float ax, float ay, float az,
                 float gx, float gy, float gz)
{
    if(imu_count >= SIM_IMU_QUEUE_SIZE) return -1;
    const int tail = (imu_head + imu_count) % SIM_IMU_QUEUE_SIZE;
    imu_queue[tail] = (ImuSample_t){
        .accel = {ax, ay, az},
        .gyro = {gx, gy, gz},
        .temperature = 25.0f,
        .timestamp = (uint16_t)timestamp_us,
    };
    imu_count++;
    return 0;
}

void sim_push_gps(float x, float y, float z, float vx, float vy, float vz)
{
    gps_position = (vec3){x, y, z};
    gps_velocity = (vec3){vx, vy, vz};
    gps_new = 1;
}

void sim_push_mag(float x, float y, float z)
{
    mag_field = (vec3){x, y, z};
    mag_new = 1;
}

void sim_push_baro(float altitude)
{
    baro_altitude = altitude;
    baro_new = 1;
}
