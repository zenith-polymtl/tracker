#ifndef GPS_h
#define GPS_h


#include "definitions.h"
#include "time.h"
#include "TinyGPS++.h"

GpsPacket buildPacket(TinyGPSPlus gps);
time_t gpsEpoch(TinyGPSPlus gps);
void printGPSData(const GpsPacket& gpsData);
void printGpsJson(const GpsPacket& p, float rssi, float snr);

#endif