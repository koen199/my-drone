#include <math.h>
#include "baro.h"
#include "constants.h"

//Hypsometric equation, with the air temperature taken constant over the height difference
float baro_altitude(float pressure, float ref_pressure, float ref_temperature)
{
    const float temperature_k = ref_temperature + CELSIUS_TO_KELVIN;
    return GAS_CONSTANT_AIR * temperature_k / GRAVITY_MAGNITUDE * logf(ref_pressure / pressure);
}
