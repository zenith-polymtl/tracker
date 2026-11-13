#ifndef definitions_h
#define definitions_h

#include <stdint.h>

#define GNSS_UPDATED_EPOCH 0x01
#define GNSS_UPDATED_LOCATION 0x02
#define GNSS_UPDATED_ALTITUDE 0x04
#define GNSS_UPDATED_SPEED 0x08
#define GNSS_UPDATED_COURSE 0x10

#pragma pack(push, 1)
struct GpsPacket {
  uint8_t  flags;         // bit0 time, bit1 location, bit2 altitude, bit3 speed, bit4 course
  uint16_t seq;           // packet counter, lets the receiver spot losses
  uint32_t epoch;         // UTC Unix time (s)
  int32_t  lat_e7;        // degrees * 1e7
  int32_t  lon_e7;        // degrees * 1e7
  int32_t  alt_cm;        // altitude in cm
  uint16_t speed_cms;     // speed in cm/s
  uint16_t course_cdeg;   // course in 0.01 degrees
  uint8_t  sats;
  uint16_t hdop_x100;     // HDOP * 100 (as TinyGPSPlus value())
};
#pragma pack(pop)           // 27 bytes



#endif