// TineeBee FC1 rev A: pins and fixed settings
#pragma once
#include <driver/gpio.h>
#define FW_VERSION "0.1.0"
// --- motors (M1 front left CW, M2 rear left CCW, M3 rear right CW, M4 front right CCW)
static const int PIN_MOTOR[4] = {35, 36, 37, 38};
// --- IMU BMI270 (SPI)
static const int PIN_IMU_SCK = 18, PIN_IMU_MOSI = 21, PIN_IMU_MISO = 47, PIN_IMU_CS = 17, PIN_IMU_INT = 16;
// --- barometer BMP581 (I2C)
static const int PIN_SDA = 33, PIN_SCL = 34;
// --- optical flow and range module (UART)
static const int PIN_FLOW_RX = 39, PIN_FLOW_TX = 40;
// --- camera OV2640
static const int CAM_PIN_D0 = 5, CAM_PIN_D1 = 3, CAM_PIN_D2 = 2, CAM_PIN_D3 = 4, CAM_PIN_D4 = 6, CAM_PIN_D5 = 8, CAM_PIN_D6 = 9, CAM_PIN_D7 = 11;
static const int CAM_PIN_PCLK = 7, CAM_PIN_XCLK = 10, CAM_PIN_HREF = 12, CAM_PIN_VSYNC = 13, CAM_PIN_SIOC = 14, CAM_PIN_SIOD = 15, CAM_PIN_PWDN = 41;
// --- others
static const int PIN_VBAT = 1, PIN_VBUS = 48, PIN_LED = 45, PIN_BUZZER = 46, PIN_BOOT = 0;
// --- Wi-Fi access point; the name gets the last four digits of the chip address
#define WIFI_NAME "TineeBee"
#define WIFI_DEFAULT_PASSWORD "flytineebee"
