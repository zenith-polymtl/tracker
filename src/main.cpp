#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

#include "definitions.h"
#include "GPS.h"

#define LED_FLASH_MS 150

#define LED_ON  HIGH
#define LED_OFF LOW

/*
  ================== HELPER FUNCTIONS ==================
*/
// Prints "<label>OK" or "<label>FAILED (code N)" and halts on failure
static void checkStep(const char* label, int state) {
  Serial.print(label);
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println("OK");
    return;
  }
  Serial.print("FAILED (code ");
  Serial.print(state);
  Serial.println(")");
  Serial.println("System halted.");
  Serial.println("==========================================");
}

void printGpsJson(const GpsPacket& p, float rssi, float snr) {
  Serial.print("{\"seq\":");    Serial.print(p.seq);
  Serial.print(",\"epoch\":");  Serial.print(p.epoch);
  Serial.print(",\"lat\":");    Serial.print(p.lat_e7 / 1e7, 7);
  Serial.print(",\"lon\":");    Serial.print(p.lon_e7 / 1e7, 7);
  Serial.print(",\"alt\":");    Serial.print(p.alt_cm / 100.0, 1);
  Serial.print(",\"speed\":");  Serial.print(p.speed_cms / 100.0, 2);
  Serial.print(",\"course\":"); Serial.print(p.course_cdeg / 100.0, 1);
  Serial.print(",\"sats\":");   Serial.print(p.sats);
  Serial.print(",\"hdop\":");   Serial.print(p.hdop_x100 / 100.0, 2);
  Serial.print(",\"rssi\":");   Serial.print(rssi, 0);
  Serial.print(",\"snr\":");    Serial.print(snr, 1);
  Serial.print(",\"flags\":");  Serial.print(p.flags);
  Serial.println("}");
}

static uint32_t ledOffAt = 0;

static void ledFlash(uint32_t ms = LED_FLASH_MS) {
  digitalWrite(LED_PIN, LED_ON);
  ledOffAt = millis() + ms;
  if (ledOffAt == 0) ledOffAt = 1;      // 0 means "no flash pending"
}

static void ledUpdate() {
  if (ledOffAt && (int32_t)(millis() - ledOffAt) >= 0) {
    digitalWrite(LED_PIN, LED_OFF);
    ledOffAt = 0;
  }
}

/*
  ============= AIRNODE SPECIFIC DEFINE =============
*/
#ifdef AIR_NODE
#include "TinyGPS++.h"

#define GPS_BAUDRATE 115200

TinyGPSPlus gps;
#endif

/*
  =================== RADIO DEFINE ===================
*/
SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);

// flag to indicate that a packet was received
volatile bool FLAG_IRQ = false;

int transmission_state = RADIOLIB_ERR_NONE;
bool transmission_active = false;

#if defined(ESP8266) || defined(ESP32)
  IRAM_ATTR
#endif
void ISR_DIO1(void)
{
  FLAG_IRQ = true;
}

/*
  ================== AIRNODE CODE ==================
*/
#ifdef AIR_NODE
bool sendGpsPacket() {
  if (transmission_active) {
    return false;
  }

  GpsPacket p = buildPacket(gps);

  Serial.println();
  Serial.print("===== TX PACKET #");
  Serial.print(p.seq);
  Serial.println(" =====================");
  printGPSData(p);
  Serial.println("========================================");

  digitalWrite(PA_CTX, HIGH);   // TX path
  transmission_state = radio.startTransmit((uint8_t*)&p, sizeof(p));
  if (transmission_state != RADIOLIB_ERR_NONE) {
    digitalWrite(PA_CTX, LOW);  // don't leave the FEM in TX mode on failure
    Serial.print(F("[SX1262] Failed to start transmit, code "));
    Serial.println(transmission_state);
    return false;
  }

  transmission_active = true;
  ledFlash();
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

/*
  =================== SETUP ===================
*/
void setup()
{
  /*
    IO Initialization
  */
#ifdef AIR_NODE
  pinMode(VEXT_CTRL, OUTPUT);
  digitalWrite(VEXT_CTRL, HIGH);   // power the GNSS
  delay(100);
  pinMode(GNSS_RST, OUTPUT);
  digitalWrite(GNSS_RST, HIGH);
  pinMode(USER_BUTTON, INPUT_PULLUP);

  // LoRa PA
  pinMode(PA_CSD, OUTPUT);
  digitalWrite(PA_CSD, HIGH);   // wake the FEM (it's pulled down by default)
  pinMode(PA_CTX, OUTPUT);
  digitalWrite(PA_CTX, LOW);    // start in RX/LNA mode

  // LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);
#endif

  /*
    Serial Initialization
  */
  #if defined(ARDUINO_ARCH_ESP32)
  Serial.setTxBufferSize(2048);
  #endif
  Serial.begin(115200);

  while (!Serial && millis() < 5000)
  {
  }
  Serial.println();
  Serial.println(F("===== SETUP ============================"));
#ifdef AIR_NODE
  Serial.println(F("Role: AIR NODE (GPS transmitter)"));
#else
  Serial.println(F("Role: GROUND NODE (receiver)"));
#endif

#ifdef AIR_NODE
  Serial1.begin(GPS_BAUDRATE, SERIAL_8N1, GNSS_RX, GNSS_TX);
  Serial.print(F("[GPS]    UART @ "));
  Serial.print(GPS_BAUDRATE);
  Serial.print(F(" baud  RX: "));
  Serial.print(GNSS_RX);
  Serial.print(F("  TX: "));
  Serial.println(GNSS_TX);
#endif

  /*
    SPI Initialization
  */
#if defined(ARDUINO_ARCH_SAMD)
  SPI.begin();
#else
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
#endif
  Serial.println(F("[SPI]    Initialized"));

  /*
    Radio Initialization
  */
  ConfigLoRa_t config;
  config.frequency = 910.7;
  config.bandwidth = 125.0;
  config.spreadingFactor = 9;
  config.codingRate = 5;
  config.syncWord = RADIOLIB_LORA_SYNC_WORD_PRIVATE;
  config.power = 22;
  config.preambleLength = 12;

  // Must be before begin().
  radio.tcxoVoltage = 1.8;

  checkStep("[SX1262] Init ............ ", radio.begin(config));
  checkStep("[SX1262] TCXO ............ ", radio.setTCXO(1.8, 3840));

  radio.setDio2AsRfSwitch(true);

#if defined(ARDUINO_ARCH_SAMD)
  radio.setRfSwitchPins(LORA_RXEN, RADIOLIB_NC);
#endif

  radio.setCurrentLimit(140.0);   // mA
  radio.explicitHeader();
  radio.setDio1Action(ISR_DIO1);

  checkStep("[SX1262] Listening ....... ", radio.startReceive());

  /*
    Config summary
  */
  Serial.println("------------------------------------------");
  Serial.print("Freq: ");    Serial.print(config.frequency, 1);
  Serial.print(" MHz  BW: "); Serial.print(config.bandwidth, 1);
  Serial.println(" kHz");

  Serial.print("SF: ");      Serial.print(config.spreadingFactor);
  Serial.print("  CR: 4/");  Serial.print(config.codingRate);
  Serial.print("  Preamble: "); Serial.println(config.preambleLength);

  Serial.print("Power: ");   Serial.print(config.power);
  Serial.print(" dBm  Sync: 0x"); Serial.print(config.syncWord, HEX);
  Serial.print("  TCXO: "); Serial.print(radio.tcxoVoltage, 1);
  Serial.println(" V");

  Serial.print("Packet size: "); Serial.print(sizeof(GpsPacket));
  Serial.println(" B");

  Serial.println("===== SETUP COMPLETE ===================");
  Serial.println();

}

void loop()
{
  /*
      =============== GPS ================
  */
#ifdef AIR_NODE
  handle_GPS();
  ledUpdate();
#endif

  /*
      ================ TX ================
  */
  if (FLAG_IRQ && transmission_active)
  {
    // reset flag.
    FLAG_IRQ = false;

    if (transmission_state != RADIOLIB_ERR_NONE) {
      Serial.print(F("[SX1262] Failed to transmit packet, code "));
      Serial.println(transmission_state);
    } 

    // finish the transmission process.
    radio.finishTransmit();
#ifdef AIR_NODE
    digitalWrite(PA_CTX, LOW); 
#endif
    transmission_active = false;

    // Retourne à l'écoute après l'envoi d'un paquet.
    int state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) Serial.println(F("[SX1262] Failed to start receiving"));
  }

  /*
      ================ RX ================
  */
  else if (FLAG_IRQ && !transmission_active)
  {
    // reset flag.
    FLAG_IRQ = false;

    size_t n = radio.getPacketLength();

    if (n == sizeof(GpsPacket))
    {
      GpsPacket p;
      int state = radio.readData((uint8_t*)&p, sizeof(p));

      if (state != RADIOLIB_ERR_NONE)
      {
        Serial.print(F("[SX1262] Failed to read GPS packet, code "));
        Serial.println(state);
      }
      else
      {
        Serial.println();
        Serial.print(F("===== GPS PACKET #"));
        Serial.print(p.seq);
        Serial.println(F(" ====================="));

        Serial.print(F("Len: "));   Serial.print(n);
        Serial.print(F(" B  RSSI: ")); Serial.print(radio.getRSSI());
        Serial.print(F(" dBm  SNR: ")); Serial.print(radio.getSNR());
        Serial.print(F(" dB  FErr: ")); Serial.print(radio.getFrequencyError());
        Serial.println(F(" Hz"));
        Serial.println(F("------------------------------------------"));

        printGPSData(p);

        printGpsJson(p, radio.getRSSI(), radio.getSNR());
        
      }
    }
    else if (n > 0 && n <= 64)
    {
      uint8_t data[64];
      int state = radio.readData(data, n);
      Serial.print(F("[SX1262] Non-GPS packet read, code "));
      Serial.println(state);
    }
    else
    {
      Serial.println(F("[SX1262] Invalid packet length"));
    }
  }
}