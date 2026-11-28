#ifndef GPS_H
#define GPS_H

//Write the latest GPS position (x, y, z in the world frame, metres) into position[0..2]
//Returns 0 on success
int gps_fetch_position(float *position);

#endif
