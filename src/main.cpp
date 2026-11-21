#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>

#include "definitions.h"
#include "GPS.h"

#define LED_FLASH_MS 150

#define LED_ON HIGH
#define LED_OFF LOW

#ifdef HELTEC
#include "heltec_def.h"

#include <TFT_eSPI.h>

#define TFT_USE

TFT_eSPI tft;

#endif

/*
  ================== HELPER FUNCTIONS ==================
*/
// Prints "<label>OK" or "<label>FAILED (code N)"
static void checkStep(const char *label, int state)
{
  Serial.print(label);
  if (state == RADIOLIB_ERR_NONE)
  {
    Serial.println("OK");
    return;
  }
  Serial.print("FAILED (code ");
  Serial.print(state);
  Serial.println(")");
  Serial.println("System halted.");
  Serial.println("==========================================");
}

static uint32_t ledOffAt = 0;

static void ledFlash(uint32_t ms = LED_FLASH_MS)
{
  digitalWrite(LED_PIN, LED_ON);
  ledOffAt = millis() + ms;
  if (ledOffAt == 0)
    ledOffAt = 1; // 0 means "no flash pending"
}

static void ledUpdate()
{
  if (ledOffAt && (int32_t)(millis() - ledOffAt) >= 0)
  {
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

#define LONG_PRESS_MS     1000UL    // hold time for mode switch
#define AUTO_INTERVAL_MS  5000UL   // period between packets in auto mode

bool autoMode = false;              // false = manual, true = automatic
uint32_t lastAutoTx = 0;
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
  ================== TFT DISPLAY ==================
*/
#if defined(TFT_USE) && defined(AIR_NODE)
#include <stdarg.h>

static uint32_t txCount = 0, rxCount = 0;
static uint32_t lastTxSeq = 0;
static float lastRssi = 0, lastSnr = 0;
static bool hasRx = false;
static uint32_t lastRxMs = 0;

#define TFT_COLS 26
#define TFT_ROW_H 8

// Draw one line of text, padded to the full width so old text is overwritten
static void tftLine(int row, uint16_t fg, const char *fmt, ...)
{
  char buf[40];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  size_t n = strlen(buf);
  if (n > TFT_COLS)
    n = TFT_COLS;
  while (n < TFT_COLS)
    buf[n++] = ' ';
  buf[TFT_COLS] = '\0';

  tft.setTextColor(fg, TFT_BLACK);
  tft.drawString(buf, 0, row * TFT_ROW_H, 1);
}

static void tftInitScreen()
{
  tft.setTextWrap(false);
  tft.fillScreen(TFT_BLACK);
}

static void tftUpdate()
{
  static uint32_t last = 0;
  if (millis() - last < 500)
    return;
  last = millis();

  const uint32_t MAX_AGE = 3000; // ms before a value is considered stale

  bool locOk = gps.location.isValid() && gps.location.age() < MAX_AGE;
  bool altOk = gps.altitude.isValid() && gps.altitude.age() < MAX_AGE;
  bool spdOk = gps.speed.isValid() && gps.speed.age() < MAX_AGE;
  bool crsOk = gps.course.isValid() && gps.course.age() < MAX_AGE;
  bool timeOk = gps.time.isValid() && gps.date.isValid() && gps.date.year() >= 2024;

  // Row 0: fix status, satellites, HDOP
  uint16_t fixColor = locOk ? TFT_GREEN : TFT_RED;
  int sats = gps.satellites.isValid() ? gps.satellites.value() : 0;
  if (gps.hdop.isValid() && gps.hdop.value() > 0)
    tftLine(0, fixColor, "%s Sat:%2d HDOP:%.1f", locOk ? "FIX" : "NO FIX", sats, gps.hdop.hdop());
  else
    tftLine(0, fixColor, "%s Sat:%2d HDOP:--", locOk ? "FIX" : "NO FIX", sats);

  // Rows 1-2: position
  if (locOk)
  {
    tftLine(1, TFT_WHITE, "Lat %11.6f", gps.location.lat());
    tftLine(2, TFT_WHITE, "Lon %11.6f", gps.location.lng());
  }
  else
  {
    tftLine(1, TFT_DARKGREY, "Lat --");
    tftLine(2, TFT_DARKGREY, "Lon --");
  }

  // Row 3: altitude
  if (altOk)
    tftLine(3, TFT_WHITE, "Alt %.1f m", gps.altitude.meters());
  else
    tftLine(3, TFT_DARKGREY, "Alt --");

  // Row 4: speed and course
  char spd[16] = "--", crs[12] = "--";
  if (spdOk)
    snprintf(spd, sizeof(spd), "%.1f m/s", gps.speed.mps());
  if (crsOk)
    snprintf(crs, sizeof(crs), "%.0f", gps.course.deg());
  tftLine(4, TFT_WHITE, "Spd %s Crs %s", spd, crs);

  // Row 5: UTC date and time
  if (timeOk)
    tftLine(5, TFT_CYAN, "%04d-%02d-%02d %02d:%02d:%02d",
            gps.date.year(), gps.date.month(), gps.date.day(),
            gps.time.hour(), gps.time.minute(), gps.time.second());
  else
    tftLine(5, TFT_DARKGREY, "UTC --");

  // Row 6: age of the last position update
  if (gps.location.isValid())
    tftLine(6, TFT_WHITE, "Fix age %.1f s", gps.location.age() / 1000.0);
  else
    tftLine(6, TFT_DARKGREY, "Fix age --");

  // Row 7: mode
  if (autoMode)
  {
    uint32_t el = millis() - lastAutoTx;
    uint32_t nxt = (el >= AUTO_INTERVAL_MS) ? 0 : (AUTO_INTERVAL_MS - el) / 1000;
    if (transmission_active)
      tftLine(7, TFT_GREEN, "AUTO %lus  sending...", (unsigned long)(AUTO_INTERVAL_MS / 1000));
    else
      tftLine(7, TFT_GREEN, "AUTO %lus  next in %lus",
              (unsigned long)(AUTO_INTERVAL_MS / 1000), (unsigned long)nxt);
  }
  else
  {
    tftLine(7, TFT_YELLOW, "MANUAL  press=send");
  }

  // Row 8: transmit stats
  tftLine(8, TFT_WHITE, "TX #%lu  sent:%lu", (unsigned long)lastTxSeq, (unsigned long)txCount);

  // Row 9: receive stats
  if (hasRx)
    tftLine(9, TFT_WHITE, "RX %.0fdBm %.1fdB %lus ago",
            lastRssi, lastSnr, (unsigned long)((millis() - lastRxMs) / 1000));
  else
    tftLine(9, TFT_DARKGREY, "RX none yet");
}
#endif

/*
  ================== AIRNODE CODE ==================
*/
#ifdef AIR_NODE
bool sendGpsPacket()
{
  if (transmission_active)
  {
    return false;
  }

  GpsPacket p = buildPacket(gps);

  Serial.println();
  Serial.print("===== TX PACKET #");
  Serial.print(p.seq);
  Serial.println(" =====================");
  printGPSData(p);
  Serial.println("========================================");

  digitalWrite(PA_CTX, HIGH); // TX path
  transmission_state = radio.startTransmit((uint8_t *)&p, sizeof(p));
  if (transmission_state != RADIOLIB_ERR_NONE)
  {
    digitalWrite(PA_CTX, LOW); // don't leave the FEM in TX mode on failure
    Serial.print(F("[SX1262] Failed to start transmit, code "));
    Serial.println(transmission_state);
    return false;
  }

  transmission_active = true;
  ledFlash();
  lastTxSeq = p.seq;
  return true;
}

void handleButton()
{
  static bool pressed = false;
  static bool longHandled = false;
  static uint32_t pressStart = 0;
  static uint32_t lastChange = 0;

  bool now = digitalRead(USER_BUTTON) == LOW;

  // debounced edge detection
  if (now != pressed && millis() - lastChange >= 50)
  {
    lastChange = millis();
    pressed = now;

    if (pressed)
    {
      pressStart = millis();
      longHandled = false;
    }
    else if (!longHandled)
    {
      // released before the long-press threshold: short press
      if (sendGpsPacket() && autoMode)
        lastAutoTx = millis();   // restart the auto timer
    }
  }

  // long press: act as soon as the threshold is reached
  if (pressed && !longHandled && millis() - pressStart >= LONG_PRESS_MS)
  {
    longHandled = true;
    autoMode = !autoMode;
    if (autoMode)
      lastAutoTx = millis() - AUTO_INTERVAL_MS;   // first packet goes out right away
    ledFlash(500);                                // longer flash = mode changed
    Serial.print(F("[MODE] "));
    Serial.println(autoMode ? F("AUTO") : F("MANUAL"));
  }
}

void handle_GPS()
{
  while (Serial1.available() > 0)
    gps.encode(Serial1.read());

  handleButton();

  // automatic periodic transmission
  if (autoMode && !transmission_active &&
      millis() - lastAutoTx >= AUTO_INTERVAL_MS)
  {
    sendGpsPacket();
    lastAutoTx = millis();   // also on failure, so it retries after one interval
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
  digitalWrite(VEXT_CTRL, HIGH); // power the GNSS and TFT module
  delay(100);
  pinMode(GNSS_RST, OUTPUT);
  digitalWrite(GNSS_RST, HIGH);
  pinMode(USER_BUTTON, INPUT_PULLUP);

  // LoRa PA
  pinMode(PA_CSD, OUTPUT);
  digitalWrite(PA_CSD, HIGH); // wake the FEM (it's pulled down by default)
  pinMode(PA_CTX, OUTPUT);
  digitalWrite(PA_CTX, LOW); // start in RX/LNA mode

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
  Serial.setTxTimeoutMs(0);
#ifdef AIR_NODE
  while (!Serial && millis() < 1500)
  {
  }
#else
  while (!Serial && millis() < 5000)
  {
  }
#endif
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

  radio.setCurrentLimit(140.0); // mA
  radio.explicitHeader();
  radio.setDio1Action(ISR_DIO1);

  checkStep("[SX1262] Listening ....... ", radio.startReceive());

#ifdef TFT_USE
  /*
    TFT Initialization
  */
  tft.init();
  tft.setRotation(1);
  tftInitScreen();
#endif

  /*
    Config summary
  */
  Serial.println("------------------------------------------");
  Serial.print("Freq: ");
  Serial.print(config.frequency, 1);
  Serial.print(" MHz  BW: ");
  Serial.print(config.bandwidth, 1);
  Serial.println(" kHz");

  Serial.print("SF: ");
  Serial.print(config.spreadingFactor);
  Serial.print("  CR: 4/");
  Serial.print(config.codingRate);
  Serial.print("  Preamble: ");
  Serial.println(config.preambleLength);

  Serial.print("Power: ");
  Serial.print(config.power);
  Serial.print(" dBm  Sync: 0x");
  Serial.print(config.syncWord, HEX);
  Serial.print("  TCXO: ");
  Serial.print(radio.tcxoVoltage, 1);
  Serial.println(" V");

  Serial.print("Packet size: ");
  Serial.print(sizeof(GpsPacket));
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
#ifdef TFT_USE
  tftUpdate();
#endif
#endif

  /*
      ================ TX ================
  */
  if (FLAG_IRQ && transmission_active)
  {
    // reset flag.
    FLAG_IRQ = false;

    if (transmission_state != RADIOLIB_ERR_NONE)
    {
      Serial.print(F("[SX1262] Failed to transmit packet, code "));
      Serial.println(transmission_state);
    }

    // finish the transmission process.
    radio.finishTransmit();
#ifdef AIR_NODE
    digitalWrite(PA_CTX, LOW);
#endif
#ifdef TFT_USE
    txCount++;
#endif
    transmission_active = false;

    // Retourne à l'écoute après l'envoi d'un paquet.&
    int state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE)
      Serial.println(F("[SX1262] Failed to start receiving"));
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
      int state = radio.readData((uint8_t *)&p, sizeof(p));

      if (state != RADIOLIB_ERR_NONE)
      {
        Serial.print(F("[SX1262] Failed to read GPS packet, code "));
        Serial.println(state);
      }
      else
      {
#ifdef TFT_USE
        lastRssi = radio.getRSSI();
        lastSnr = radio.getSNR();
        lastRxMs = millis();
        hasRx = true;
        rxCount++;
#endif
        if (Serial)
        {
          Serial.println();
          Serial.print(F("===== GPS PACKET #"));
          Serial.print(p.seq);
          Serial.println(F(" ====================="));

          Serial.print(F("Len: "));
          Serial.print(n);
          Serial.print(F(" B  RSSI: "));
          Serial.print(radio.getRSSI());
          Serial.print(F(" dBm  SNR: "));
          Serial.print(radio.getSNR());
          Serial.print(F(" dB  FErr: "));
          Serial.print(radio.getFrequencyError());
          Serial.println(F(" Hz"));
          Serial.println(F("------------------------------------------"));

          printGPSData(p);

          printGpsJson(p, radio.getRSSI(), radio.getSNR());
        }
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