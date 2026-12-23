#include <Arduino.h>
#include <Wire.h>
#include <driver/ledc.h>
#include <driver/spi_master.h>
#include "bmi270_config.h"
#include "config.h"
#include "sensors.h"
// ------------------------------------------------------------------ BMI270 (SPI, 10 MHz)
static spi_device_handle_t imu;
static void rdReg(uint8_t reg, uint8_t* out, int n) {        // one dummy byte follows the address
  uint8_t tx[36] = {0}, rx[36]; spi_transaction_t t = {}; tx[0] = reg | 0x80; t.length = (n + 2) * 8; t.tx_buffer = tx; t.rx_buffer = rx; spi_device_polling_transmit(imu, &t); memcpy(out, rx + 2, n);
}
static uint8_t rd1(uint8_t reg) { uint8_t v; rdReg(reg, &v, 1); return v; }
static void wr(uint8_t reg, uint8_t v) { spi_transaction_t t = {}; t.flags = SPI_TRANS_USE_TXDATA; t.length = 16; t.tx_data[0] = reg & 0x7F; t.tx_data[1] = v; spi_device_polling_transmit(imu, &t); delayMicroseconds(5); }
bool imuBegin(void (*isr)(void*)) {
  spi_bus_config_t b = {}; b.mosi_io_num = PIN_IMU_MOSI; b.miso_io_num = PIN_IMU_MISO; b.sclk_io_num = PIN_IMU_SCK; b.quadwp_io_num = b.quadhd_io_num = -1; b.max_transfer_sz = 64;
  spi_device_interface_config_t d = {}; d.clock_speed_hz = 10 * 1000 * 1000; d.mode = 0; d.spics_io_num = PIN_IMU_CS; d.queue_size = 1;
  if (spi_bus_initialize(SPI2_HOST, &b, SPI_DMA_DISABLED) != ESP_OK || spi_bus_add_device(SPI2_HOST, &d, &imu) != ESP_OK) return false;
  for (int attempt = 0; attempt < 3; attempt++) {
    rd1(0x00); delay(2); wr(0x7E, 0xB6); delay(5); rd1(0x00); delay(2);                    // the first access after a reset selects SPI
    if (rd1(0x00) != 0x24) { delay(20); continue; }
    wr(0x7C, 0x00); delay(1); wr(0x59, 0x00);
    uint8_t tx[36];
    for (int a = 0; a < 8192; a += 32) { wr(0x5B, (a / 2) & 0x0F); wr(0x5C, (a / 2) >> 4); tx[0] = 0x5E; memcpy(tx + 1, bmi270_config + a, 32); spi_transaction_t t = {}; t.length = 33 * 8; t.tx_buffer = tx; spi_device_polling_transmit(imu, &t); delayMicroseconds(5); }
    wr(0x59, 0x01); delay(30); if ((rd1(0x21) & 0x0F) != 1) { delay(120); if ((rd1(0x21) & 0x0F) != 1) continue; }
    wr(0x7D, 0x0E);                                       // accelerometer, gyroscope, temperature on
    wr(0x40, 0xAC); wr(0x41, 0x02); wr(0x42, 0xEC); wr(0x43, 0x00);      // 1600 Hz, normal filter, high performance; +-8 g; +-2000 deg/s
    wr(0x7C, 0x02); wr(0x53, 0x0A); wr(0x58, 0x04); delay(50);           // INT1 push-pull, active high, data ready
    pinMode(PIN_IMU_INT, INPUT); gpio_install_isr_service(ESP_INTR_FLAG_IRAM); gpio_set_intr_type((gpio_num_t)PIN_IMU_INT, GPIO_INTR_POSEDGE); gpio_isr_handler_add((gpio_num_t)PIN_IMU_INT, isr, nullptr); gpio_intr_enable((gpio_num_t)PIN_IMU_INT);
    return true;
  }
  return false;
}
bool imuRead(Vec3& g, Vec3& a) {
  static int8_t cas = 0; static bool first = true; if (first) { uint8_t c = rd1(0x3C) & 0x7F; cas = c & 0x40 ? (int8_t)(c | 0x80) : (int8_t)c; first = false; }
  uint8_t r[12]; rdReg(0x0C, r, 12); int16_t v[6]; memcpy(v, r, 12);
  if ((v[0] | v[1] | v[2] | v[3] | v[4] | v[5]) == 0) return false;
  const float ka = 8 * 9.80665f / 32768, kg = 2000 * 0.017453293f / 32768; float gx = v[3] - cas * (float)v[5] / 512;     // cross-axis correction from the data sheet, 4.6.10
  // the chip hangs upside down under the board: chip X = forward, Y = right, Z = down
  a = {v[0] * ka, -v[1] * ka, -v[2] * ka}; g = {gx * kg, -v[4] * kg, -v[5] * kg}; return true;
}
// ------------------------------------------------------------------ BMP581 (I2C 0x46)
static bool w8(uint8_t r, uint8_t v) { Wire.beginTransmission(0x46); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
static bool rN(uint8_t r, uint8_t* o, int n) { Wire.beginTransmission(0x46); Wire.write(r); if (Wire.endTransmission(false)) return false; if (Wire.requestFrom(0x46, n) != n) return false; while (n--) *o++ = Wire.read(); return true; }
bool baroBegin() {
  Wire.begin(PIN_SDA, PIN_SCL, 400000); Wire.setTimeOut(5); uint8_t id = 0; w8(0x7E, 0xB6); delay(5); if (!rN(0x01, &id, 1) || (id != 0x50 && id != 0x51)) return false;
  w8(0x37, 0x80); delay(5); w8(0x30, 0x2B); w8(0x31, 0x12); w8(0x36, 0x61); return w8(0x37, 0xBD);       // stand-by, filtered data, IIR 3, 16x/2x oversampling, 50 Hz
}
bool baroRead(float& pa, float& c) { uint8_t d[6]; if (!rN(0x1D, d, 6)) return false; int32_t t = (int32_t)((uint32_t)d[2] << 24 | (uint32_t)d[1] << 16 | (uint32_t)d[0] << 8) >> 8; uint32_t p = (uint32_t)d[5] << 16 | (uint32_t)d[4] << 8 | d[3]; c = t / 65536.0f; pa = p / 64.0f; return pa > 30000 && pa < 120000; }
// ------------------------------------------------------------------ motors and buzzer (LEDC)
void motorsBegin() {
  ledc_timer_config_t t = {}; t.speed_mode = LEDC_LOW_SPEED_MODE; t.duty_resolution = LEDC_TIMER_11_BIT; t.timer_num = LEDC_TIMER_0; t.freq_hz = 24000; t.clk_cfg = LEDC_AUTO_CLK; ledc_timer_config(&t);
  for (int i = 0; i < 4; i++) { ledc_channel_config_t c = {}; c.gpio_num = PIN_MOTOR[i]; c.speed_mode = LEDC_LOW_SPEED_MODE; c.channel = (ledc_channel_t)i; c.timer_sel = LEDC_TIMER_0; c.duty = 0; c.hpoint = 0; ledc_channel_config(&c); }
}
void motorsWrite(const float d[4]) { for (int i = 0; i < 4; i++) { float v = d[i] < 0 ? 0 : (d[i] > 1 ? 1 : d[i]); ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, (uint32_t)(v * 2047)); ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i); } }
void motorsOff() { const float z[4] = {0, 0, 0, 0}; motorsWrite(z); }
void buzzerBegin() {
  ledc_timer_config_t t = {}; t.speed_mode = LEDC_LOW_SPEED_MODE; t.duty_resolution = LEDC_TIMER_10_BIT; t.timer_num = LEDC_TIMER_1; t.freq_hz = 2700; t.clk_cfg = LEDC_AUTO_CLK; ledc_timer_config(&t);
  ledc_channel_config_t c = {}; c.gpio_num = PIN_BUZZER; c.speed_mode = LEDC_LOW_SPEED_MODE; c.channel = LEDC_CHANNEL_4; c.timer_sel = LEDC_TIMER_1; c.duty = 0; ledc_channel_config(&c);
}
void buzzer(int hz, int vol) { if (hz > 0) ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_1, hz); ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_4, hz > 0 && vol > 0 ? (vol > 1 ? 512 : 60) : 0); ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_4); }
// ------------------------------------------------------------------ two WS2812B, bit-banged (60 us with interrupts off, core 0 only)
static portMUX_TYPE ledMux = portMUX_INITIALIZER_UNLOCKED;
static void IRAM_ATTR ledBits(uint32_t v) {
  const uint32_t mhz = getCpuFrequencyMhz(), T = mhz * 128 / 100, H0 = mhz * 30 / 100, H1 = mhz * 65 / 100;       // WS2812B-2020: high 0.30 / 0.65 us, low at least 0.58 us
  for (int i = 23; i >= 0; i--) { uint32_t t0 = ESP.getCycleCount(), h = (v >> i) & 1 ? H1 : H0; REG_WRITE(GPIO_OUT1_W1TS_REG, 1u << (PIN_LED - 32)); while (ESP.getCycleCount() - t0 < h) {} REG_WRITE(GPIO_OUT1_W1TC_REG, 1u << (PIN_LED - 32)); while (ESP.getCycleCount() - t0 < T) {} }
}
void ledWrite(uint32_t f, uint32_t r) {
  static bool init = false; if (!init) { pinMode(PIN_LED, OUTPUT); digitalWrite(PIN_LED, LOW); init = true; delayMicroseconds(300); }
  auto grb = [](uint32_t c) { return (c & 0xFF00) << 8 | (c >> 8 & 0xFF00) | (c & 0xFF); };
  portENTER_CRITICAL(&ledMux); ledBits(grb(f)); ledBits(grb(r)); portEXIT_CRITICAL(&ledMux);
}
