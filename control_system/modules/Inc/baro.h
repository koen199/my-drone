#ifndef BARO_H
#define BARO_H

//Height [m] above the point where ref_pressure [Pa] and ref_temperature [degC] were measured
float baro_altitude(float pressure, float ref_pressure, float ref_temperature);

#endif
