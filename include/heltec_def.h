#ifndef HELTEC_DEF_H
#define HELTEC_DEF_H

#define LORA_NSS 8
#define LORA_SCK 9
#define LORA_MOSI 10
#define LORA_MISO 11
#define LORA_DIO1 14
#define LORA_RST 12
#define LORA_BUSY 13
#define PA_CSD 4
#define PA_CTX 5

#define VEXT_CTRL 3
#define GNSS_RST 35
#define GNSS_RX 33
#define GNSS_TX 34

#define USER_BUTTON 0
#define LED_PIN 18

/* Configuration de l'écran TFT 
  Ref : https://github.com/Bodmer/TFT_eSPI/blob/master/User_Setups/SetupX_Template.h
*/
/* #define ST7735_DRIVER
#define TFT_SDA_READ // ?
#define TFT_WIDTH 80
#define TFT_HEIGHT 160
#define TFT_RGB_ORDER TFT_BGR
#define ST7735_GREENTAB160x80
#define TFT_INVERSION_ON
#define TFT_BL 21
#define TFT_BACKLIGHT_ON HIGH
#define TFT_MISO -1
#define TFT_MOSI 42
#define TFT_SCLK 41
#define TFT_CS 38
#define TFT_DC 40
#define TFT_RST 39
#define USE_HSPI_PORT 1
#define SPI_FREQUENCY 20000000
#define LOAD_GLCD
#define SMOOTH_FONT */

#endif