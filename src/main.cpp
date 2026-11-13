#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

#include "definitions.h"
#include "GPS.h"

#ifdef AIR_NODE
#include "TinyGPS++.h"

#define GPS_BAUDRATE 115200

TinyGPSPlus gps;
#endif

SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);

// flag to indicate that a packet was received
volatile bool FLAG_RX = false;
volatile bool FLAG_TX = false;

int transmission_state = RADIOLIB_ERR_NONE;
bool transmission_active = false;

void ISR_RX(void)
{
  // we got a packet, set the receive flag
  FLAG_RX = true;
}

void ISR_TX(void)
{
  // we sent a packet, set the transmit flag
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
  pinMode(USER_BUTTON, INPUT_PULLUP);
#endif

  /*
    Serial Initialization
  */
  Serial.begin(115200);

  while (!Serial && millis() < 5000)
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
#if defined(ARDUINO_ARCH_SAMD)
  SPI.begin();
#else
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
#endif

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
  config.power = 15;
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

  state = radio.setTCXO(1.8, 3840);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.print(F("[SX1262] Failed to configure TCXO, code "));
    Serial.println(state);
    while (true)
    {
      delay(10);
    }
  }

#if defined(ARDUINO_ARCH_ESP32)
  // The Heltec Wireless Tracker uses DIO2 to control its RF switch.
  radio.setDio2AsRfSwitch(true);
#endif
  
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
bool sendGpsPacket() {
  if (transmission_active) {
    return false;
  }

  GpsPacket p = buildPacket(gps);
  printGPSData(p);

  transmission_state = radio.startTransmit((uint8_t*)&p, sizeof(p));
  if (transmission_state != RADIOLIB_ERR_NONE) {
    Serial.print(F("[SX1262] Failed to start transmit, code "));
    Serial.println(transmission_state);
    return false;
  }

  transmission_active = true;
  return true;
}

void handle_GPS(){
  static bool buttonWasPressed = false;
  static unsigned long lastButtonChange = 0;

  // Envoie des données GPS à la librairie TinyGPS++ pour décodage.
  if(Serial1.available()){
    while(Serial1.available() > 0){
      char c = Serial1.read();
      //Serial.print(c);
      gps.encode(c);
    }
  }

  bool buttonPressed = digitalRead(USER_BUTTON) == LOW;
  if (buttonPressed != buttonWasPressed &&
      millis() - lastButtonChange >= 50) {
    lastButtonChange = millis();
    buttonWasPressed = buttonPressed;
    if (buttonPressed) {
      sendGpsPacket();
    }
  }
}
#endif


void loop()
{

#ifdef AIR_NODE
  handle_GPS();
#endif

  // check if a packet was sent.
  if (FLAG_TX)
  {
    // reset flag.
    FLAG_TX = false;

    if (transmission_state != RADIOLIB_ERR_NONE) {
      Serial.print(F("[SX1262] Failed to transmit packet, code "));
      Serial.println(transmission_state);
    } 

    // finish the transmission process.
    radio.finishTransmit();
    transmission_active = false;

    // Retourne à l'écoute après l'envoi d'un paquet.
    int state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) Serial.println(F("[SX1262] Failed to start receiving"));
  }

  // check if a packet was received.
  if (FLAG_RX)
  {
    // reset flag
    FLAG_RX = false;

    // GPS data 
    size_t n = radio.getPacketLength();
    GpsPacket p;
    int state = radio.readData((uint8_t*)&p, sizeof(p));

    if (state == RADIOLIB_ERR_NONE && n == sizeof(p))
    {
      // packet was successfully received
      Serial.println(F("[SX1262] Received packet!"));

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

      // print packet data
      printGPSData(p);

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