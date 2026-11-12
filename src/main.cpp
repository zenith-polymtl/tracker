#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

#define AIR_NODE

#ifdef AIR_NODE
#define GPS_BAUDRATE 115200
#endif

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);

// flag to indicate that a packet was received
volatile bool FLAG_RX = false;
volatile bool FLAG_TX = false;

void ISR_TX(void)
{
  // we got a packet, set the flag
  FLAG_RX = true;
}

void ISR_RX(void)
{
  // we sent a packet, set the flag
  FLAG_TX = true;
}

void setup()
{
  /*
    IO Initialization
  */
#ifndef AIR_NODE

#else
  pinMode(VEXT_CTRL, OUTPUT);
  digitalWrite(VEXT_CTRL, HIGH);   // power the GNSS
  delay(100);
  pinMode(GNSS_RST, OUTPUT);
  digitalWrite(GNSS_RST, HIGH);
#endif

  /*
    Serial Initialization
  */
  Serial.begin(115200);

  while (!Serial)
  {
  }
  Serial.println("\n==============================");
  Serial.println("\nSetup Start.");

#ifdef AIR_NODE
  Serial1.begin(GPS_BAUDRATE, SERIAL_8N1, GNSS_RX, GNSS_TX);
  Serial.print("[GPS] Serial started at ");
  Serial.print(GPS_BAUDRATE);
  Serial.println(" bauds.");
#endif

  /*
    SPI Initialization
  */
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);

  /*
    Radio Initialization
  */
  Serial.print(F("[SX1262] Initializing ... "));

  ConfigLoRa_t config;
  config.frequency = 910.7;
  config.bandwidth = 125.0;
  config.spreadingFactor = 9;
  config.codingRate = 5;
  config.syncWord = RADIOLIB_LORA_SYNC_WORD_PRIVATE;
  config.power = 5;
  config.preambleLength = 12;

  // Must be before begin().
  radio.tcxoVoltage = 1.8;

  int state = radio.begin(config);
  if (state == RADIOLIB_ERR_NONE) Serial.println(F("success!"));
  else
  {
    Serial.print(F("failed, code "));
    Serial.println(state);
    while (true)
    {
      delay(10);
    }
  }

  // Le module Heltec Wireless Tracker V2 est équipé d'un RF Switch.
  radio.setDio2AsRfSwitch(true);
  
  radio.explicitHeader();
  radio.setPacketReceivedAction(ISR_RX);
  radio.setPacketSentAction(ISR_TX);

  // start listening for LoRa packets
  Serial.print(F("[SX1262] Starting to listen ... "));
  state = radio.startReceive();
  if (state == RADIOLIB_ERR_NONE)Serial.println(F("success!"));
  else
  {
    Serial.print(F("failed, code "));
    Serial.println(state);
    while (true)
    {
      delay(10);
    }
  }


}

#ifdef AIR_NODE
void handle_GPS(){
  static char gps_buffer[128];
  static uint8_t index = 0;
  if(Serial1.available()){
    while(Serial1.available() > 0){
      char c = Serial1.read();
      Serial.print(c);
      gps_buffer[index++] = c;

      if(c == '\n'){
        gps_buffer[index-1] = '\0';
        gps_buffer[index] = '\0';

        // Split the incomming data at the commas.
        char * data[20];
        int i = 0;
        data[i] = strtok(gps_buffer, ",");
        while (data[i] != NULL && i < 20) {
          data[++i] = strtok(NULL, ",");
        }

        // Recommended Minimum Specific GPS/Transit Data (GNRMC) sentence
        if (data[0] != NULL && strcmp(data[0], "$GNRMC") == 0){
          // Get lat long data from the GNRMC sentence
          if (data[3] != NULL && data[5] != NULL){
            float lat = atof(data[3]);
            float lon = atof(data[5]);

            Serial.print("[GPS] Latitude: ");
            Serial.print(data[3]);
            Serial.print(" ");
            Serial.println(data[4]);

            Serial.print("[GPS] Longitude: ");
            Serial.print(data[5]);
            Serial.print(" ");
            Serial.println(data[6]);
          }
        }


        index = 0;
      }
    }
  }
}
#endif


void loop()
{

#ifdef AIR_NODE
  handle_GPS();
#endif

  // check if the flag is set
  if (FLAG_RX)
  {
    // reset flag
    FLAG_RX = false;

    // you can read received data as an Arduino String
    String str;
    int state = radio.readData(str);

    // you can also read received data as byte array
    /*
      byte byteArr[8];
      int numBytes = radio.getPacketLength();
      int state = radio.readData(byteArr, numBytes);
    */

    if (state == RADIOLIB_ERR_NONE)
    {
      // packet was successfully received
      Serial.println(F("[SX1262] Received packet!"));

      // print data of the packet
      Serial.print(F("[SX1262] Data:\t\t"));
      Serial.println(str);

      // print RSSI (Received Signal Strength Indicator)
      Serial.print(F("[SX1262] RSSI:\t\t"));
      Serial.print(radio.getRSSI());
      Serial.println(F(" dBm"));

      // print SNR (Signal-to-Noise Ratio)
      Serial.print(F("[SX1262] SNR:\t\t"));
      Serial.print(radio.getSNR());
      Serial.println(F(" dB"));

      // print frequency error
      Serial.print(F("[SX1262] Frequency error:\t"));
      Serial.print(radio.getFrequencyError());
      Serial.println(F(" Hz"));
    }
    else if (state == RADIOLIB_ERR_CRC_MISMATCH)
    {
      // packet was received, but is malformed
      Serial.println(F("CRC error!"));
    }
    else
    {
      // some other error occurred
      Serial.print(F("failed, code "));
      Serial.println(state);
    }
  }
}