#include "GPS.h"


// Returns Unix epoch (UTC), or 0 if the GPS date/time isn't valid yet
time_t gpsEpoch(TinyGPSPlus gps) {
  if (!gps.date.isValid() || !gps.time.isValid()) return 0;
  if (gps.date.year() < 2024) return 0;   // sanity check, rejects 2000-era default dates

  struct tm t = {};
  t.tm_year = gps.date.year() - 1900;
  t.tm_mon  = gps.date.month() - 1;
  t.tm_mday = gps.date.day();
  t.tm_hour = gps.time.hour();
  t.tm_min  = gps.time.minute();
  t.tm_sec  = gps.time.second();
  return mktime(&t);
}

GpsPacket buildPacket(TinyGPSPlus gps) {
  static uint16_t seq = 0;

  GpsPacket p = {};
  p.seq = seq++;

  time_t e = gpsEpoch(gps);                      // function from earlier
  if (e) {
    p.flags |= GNSS_UPDATED_EPOCH;
    p.epoch = e + gps.time.age() / 1000;      // epoch at send time
  }
  if (gps.location.isValid() && gps.location.age() < 1500) {
    p.flags |= GNSS_UPDATED_LOCATION;
    p.lat_e7 = lround(gps.location.lat() * 1e7);
    p.lon_e7 = lround(gps.location.lng() * 1e7);
  }
  if (gps.altitude.isValid() && gps.altitude.age() < 1500) {
    p.flags |= GNSS_UPDATED_ALTITUDE;
    p.alt_cm = lround(gps.altitude.meters() * 100);
  }
  if (gps.speed.isValid() && gps.speed.age() < 1500) {
    p.flags |= GNSS_UPDATED_SPEED;
    p.speed_cms = lround(gps.speed.mps() * 100);
  }
  if (gps.course.isValid() && gps.course.age() < 1500) {
    p.flags |= GNSS_UPDATED_COURSE;
    p.course_cdeg = lround(gps.course.deg() * 100);
  }
  p.sats = (gps.satellites.isValid() && gps.satellites.age() < 3000)
         ? gps.satellites.value() : 0;

  p.hdop_x100 = (gps.hdop.isValid() && gps.hdop.age() < 3000 && gps.hdop.value() > 0)
              ? gps.hdop.value() : 0xFFFF;     // 0xFFFF = unknown

  return p;
}

void printGPSData(const GpsPacket& gpsData){
  Serial.print("Epoch: ");
  Serial.println(gpsData.epoch);
  Serial.print("Satellites: ");
  Serial.println(gpsData.sats);
  Serial.print("HDOP: ");
  Serial.println(gpsData.hdop_x100 / 100.0f, 2);
  Serial.print("Latitude: ");
  Serial.println(gpsData.lat_e7 / 10000000.0f, 6);
  Serial.print("Longitude: ");
  Serial.println(gpsData.lon_e7 / 10000000.0f, 6);
  Serial.print("Altitude: ");
  Serial.println(gpsData.alt_cm / 100.0f, 2);
  Serial.print("Speed: ");
  Serial.println(gpsData.speed_cms / 100.0f, 2);
  Serial.print("Course: ");
  Serial.println(gpsData.course_cdeg / 100.0f, 2);
}