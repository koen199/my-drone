#ifndef GPS_H
#define GPS_H

//Write the latest GPS fix, world frame (ENU): position[0..2] [m] and velocity[0..2] [m/s]
//Returns 0 on success
int gps_fetch(float *position, float *velocity);

#endif
