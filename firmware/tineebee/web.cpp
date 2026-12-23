// Wi-Fi access point, control page, WebSocket and camera stream
#include <Arduino.h>
#include <DNSServer.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <sys/select.h>
#include "config.h"
#include "ui.h"
#include "web.h"
// Three small servers with a task each, so that a slow phone on one of them cannot hold up the control: 80 = page, 81 = camera, 82 = control
static DNSServer dns; static httpd_handle_t www = nullptr, cam = nullptr, ctl = nullptr; static int pilotFd = -1; static uint32_t pilotId = 0, pilotMs = 0; static volatile uint32_t pictures = 0;
bool wifiBegin(const char* pw, char* ssid, size_t cap) {
  uint8_t mac[6]; WiFi.persistent(false); WiFi.mode(WIFI_AP_STA); WiFi.macAddress(mac); snprintf(ssid, cap, WIFI_NAME "-%02X%02X", mac[4], mac[5]);
  int load[3] = {0, 0, 0}, n = WiFi.scanNetworks(false, true, false, 90);              // choose the quietest of channels 1, 6 and 11
  for (int i = 0; i < n; i++) for (int k = 0; k < 3; k++) { int d = abs(WiFi.channel(i) - (1 + 5 * k)); if (d < 4) load[k] += (4 - d) * max(1, 95 + (int)WiFi.RSSI(i)); }
  WiFi.scanDelete(); int b = 0; for (int k = 1; k < 3; k++) if (load[k] < load[b]) b = k;
  WiFi.mode(WIFI_AP); WiFi.softAPConfig(IPAddress(192, 168, 4, 1), IPAddress(192, 168, 4, 1), IPAddress(255, 255, 255, 0));
  bool ok = WiFi.softAP(ssid, pw, 1 + 5 * b, 0, 3); WiFi.setSleep(false); WiFi.setTxPower(WIFI_POWER_15dBm); dns.start(53, "*", IPAddress(192, 168, 4, 1)); return ok;
}
int wifiClients() { return WiFi.softAPgetStationNum(); }
void webLoop() { dns.processNextRequest(); }
// ------------------------------------------------------------------ pages
static void once(httpd_req_t* r) { httpd_resp_set_hdr(r, "Connection", "close"); }
static esp_err_t page(httpd_req_t* r) { once(r); httpd_resp_set_type(r, "text/html; charset=utf-8"); httpd_resp_set_hdr(r, "Content-Encoding", "gzip"); httpd_resp_set_hdr(r, "Cache-Control", "no-store"); return httpd_resp_send(r, (const char*)UI_GZ, sizeof UI_GZ); }
static esp_err_t probe204(httpd_req_t* r) { once(r); httpd_resp_set_status(r, "204 No Content"); return httpd_resp_send(r, nullptr, 0); }      // Android asks whether this network works; "yes" keeps the phone connected
static esp_err_t probeApple(httpd_req_t* r) { once(r); httpd_resp_set_type(r, "text/html"); return httpd_resp_sendstr(r, "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>"); }
// ------------------------------------------------------------------ control
static void keepPilot() { if (pilotFd >= 0) httpd_sess_update_lru_counter(ctl, pilotFd); }                // when the server needs room it closes the least recently used connection: never the pilot's
static bool roomToSend(int fd) { fd_set w; FD_ZERO(&w); FD_SET(fd, &w); timeval t = {0, 0}; return select(fd + 1, nullptr, &w, nullptr, &t) > 0; }      // do not wait for a phone that has gone away
static esp_err_t ws(httpd_req_t* r) {
  if (r->method == HTTP_GET) return ESP_OK;             // opening handshake: answered by the library
  uint8_t b[128]; httpd_ws_frame_t f = {}; f.payload = b; esp_err_t e = httpd_ws_recv_frame(r, &f, sizeof b - 1); if (e != ESP_OK) return e;
  b[f.len] = 0; int fd = httpd_req_to_sockfd(r); uint32_t id = (uint32_t)(uintptr_t)r->sess_ctx, now = millis(); bool hello = f.type == HTTPD_WS_TYPE_TEXT && !strncmp((const char*)b, "id=", 3);
  if (hello || !id) { id = hello ? strtoul((const char*)b + 3, nullptr, 10) : 0; if (!id) id = fd + 1; r->sess_ctx = (void*)(uintptr_t)id; r->free_ctx = [](void*) {}; }       // every phone first says its own number: after a break it gets its role back at once
  if (!pilotId || (id != pilotId && !isFlying() && now - pilotMs > 3000)) pilotId = id;     // the first phone flies, others only watch; the role never changes in the air
  bool pilot = id == pilotId; if (pilot) { pilotMs = now; pilotFd = fd; } else keepPilot();
  char out[720]; httpd_ws_frame_t o = {}; o.type = HTTPD_WS_TYPE_TEXT; o.payload = (uint8_t*)out; o.len = 0;
  if (f.type == HTTPD_WS_TYPE_BINARY) { Stick s; if (parseStick(b, f.len, s)) { if (pilot) onStick(s); if (b[6] % 3 == 0) o.len = telemetry(out, sizeof out, pilot); } }
  else if (f.type == HTTPD_WS_TYPE_TEXT) { Command c; if (parseCommand((const char*)b, f.len, c) && (pilot || c.id == Cmd::KILL)) { out[0] = 0; onCommand(c, out, sizeof out); o.len = strlen(out); } }
  return o.len && roomToSend(fd) ? httpd_ws_send_frame(r, &o) : ESP_OK;
}
// ------------------------------------------------------------------ camera stream
uint32_t picturesSent() { return pictures; }
static esp_err_t stream(httpd_req_t* r) {
  if (!cameraReady()) return httpd_resp_send_404(r);
  httpd_resp_set_type(r, "multipart/x-mixed-replace;boundary=tbf"); httpd_resp_set_hdr(r, "Cache-Control", "no-store"); char h[80]; esp_err_t e = ESP_OK; int64_t next = 0; int none = 0;
  while (e == ESP_OK) {
    int64_t t = esp_timer_get_time(); if (t < next) vTaskDelay(pdMS_TO_TICKS((next - t) / 1000 + 1)); next = esp_timer_get_time() + 50000;       // at most 20 pictures per second
    camera_fb_t* fb = esp_camera_fb_get(); if (!fb) { if (++none > 3) return ESP_FAIL; vTaskDelay(pdMS_TO_TICKS(50)); continue; } none = 0;
    int n = snprintf(h, sizeof h, "--tbf\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
    e = httpd_resp_send_chunk(r, h, n); if (e == ESP_OK) e = httpd_resp_send_chunk(r, (const char*)fb->buf, fb->len); if (e == ESP_OK) e = httpd_resp_send_chunk(r, "\r\n", 2); esp_camera_fb_return(fb); if (e == ESP_OK) pictures = pictures + 1;
  }
  return e;
}
bool webBegin() {
  auto start = [](httpd_handle_t* h, int port, int connections, int priority, int stack, int wait) {        // the chip has 16 sockets and every server needs 3 for itself: 3 x 3 + 3 + 1 + 3 = 16
    httpd_config_t c = HTTPD_DEFAULT_CONFIG(); c.core_id = 0; c.server_port = port; c.ctrl_port += port - 80; c.max_open_sockets = connections; c.lru_purge_enable = true; c.task_priority = priority; c.stack_size = stack; c.recv_wait_timeout = c.send_wait_timeout = wait;
    c.uri_match_fn = httpd_uri_match_wildcard; if (port == 82) c.open_fn = [](httpd_handle_t, int) { keepPilot(); return (esp_err_t)ESP_OK; }; return httpd_start(h, &c) == ESP_OK;
  };
  auto add = [](httpd_handle_t s, const char* u, esp_err_t (*fn)(httpd_req_t*), bool isWs) { httpd_uri_t h = {}; h.uri = u; h.method = HTTP_GET; h.handler = fn; h.is_websocket = isWs; httpd_register_uri_handler(s, &h); };
  if (!start(&ctl, 82, 3, 8, 7168, 1)) return false;
  add(ctl, "/ws", ws, true); if (!start(&www, 80, 3, 5, 4608, 2)) return false;
  add(www, "/generate_204", probe204, false); add(www, "/gen_204", probe204, false); add(www, "/hotspot-detect.html", probeApple, false); add(www, "/*", page, false);
  if (start(&cam, 81, 1, 4, 4608, 2)) add(cam, "/stream", stream, false);
  return true;
}
// ------------------------------------------------------------------ camera
bool cameraBegin(bool flip) {
  camera_config_t c = {}; c.pin_pwdn = CAM_PIN_PWDN; c.pin_reset = -1; c.pin_xclk = CAM_PIN_XCLK; c.pin_sccb_sda = CAM_PIN_SIOD; c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_d0 = CAM_PIN_D0; c.pin_d1 = CAM_PIN_D1; c.pin_d2 = CAM_PIN_D2; c.pin_d3 = CAM_PIN_D3; c.pin_d4 = CAM_PIN_D4; c.pin_d5 = CAM_PIN_D5; c.pin_d6 = CAM_PIN_D6; c.pin_d7 = CAM_PIN_D7; c.pin_vsync = CAM_PIN_VSYNC; c.pin_href = CAM_PIN_HREF; c.pin_pclk = CAM_PIN_PCLK;
  c.xclk_freq_hz = 20000000; c.ledc_timer = LEDC_TIMER_3; c.ledc_channel = LEDC_CHANNEL_7; c.pixel_format = PIXFORMAT_JPEG; c.frame_size = FRAMESIZE_VGA; c.jpeg_quality = 14; c.fb_count = 2; c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  if (!psramFound()) { c.frame_size = FRAMESIZE_QVGA; c.fb_count = 1; c.grab_mode = CAMERA_GRAB_WHEN_EMPTY; }
  if (esp_camera_init(&c) != ESP_OK) return false;
  cameraFlip(flip); return true;
}
void cameraFlip(bool f) { sensor_t* s = esp_camera_sensor_get(); if (s) { s->set_vflip(s, f); s->set_hmirror(s, f); } }
