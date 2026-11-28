/*
 * code_camv2.ino  -  ESP32-CAM (AI Thinker) stream MJPEG cho robot tránh vật cản
 *
 * Thay đổi so với v1:
 *  - Khóa cân bằng trắng / phơi sáng / gain để màu HSV ổn định (LOCK_CAMERA)
 *  - Độ phân giải chọn bằng 1 dòng #define (mặc định QVGA 320x240).
 *    Python v5 tự xử lý theo kích thước khung thực nhận được nên đổi thoải mái.
 *  - Dùng PSRAM nếu có, thêm kiểm tra timeout WiFi (tự restart)
 *
 * Nạp code: nối IO0 xuống GND -> reset -> upload -> RÚT IO0 ra -> reset.
 * Cấp nguồn 5V riêng (>= 500mA, tốt nhất 1-2A), không lấy chung với motor.
 */

#include "esp_camera.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_http_server.h"

// ===== WIFI CONFIG =====
const char* ssid     = "IQOO13";
const char* password = "11111111";

// ===== TÙY CHỌN =====
#define CAM_FRAME_SIZE   FRAMESIZE_QVGA
#define CAM_JPEG_QUALITY 15

#define LOCK_CAMERA      1
#define AEC_VALUE        500
#define AGC_GAIN         5

// ===== CAMERA PINS (AI Thinker) =====
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// ===== STREAM SERVER =====
httpd_handle_t stream_httpd = NULL;

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;
  esp_err_t res = ESP_OK;
  char part_buf[64];

  res = httpd_resp_set_type(
    req,
    "multipart/x-mixed-replace;boundary=frame"
  );

  if (res != ESP_OK)
    return res;

  while (true) {

    fb = esp_camera_fb_get();

    if (!fb) {

      Serial.println(
        "Camera capture failed"
      );

      res = ESP_FAIL;

    } else {

      size_t hlen = snprintf(
        part_buf,
        sizeof(part_buf),
        "--frame\r\n"
        "Content-Type: image/jpeg\r\n"
        "Content-Length: %u\r\n\r\n",
        (unsigned int)fb->len
      );

      res = httpd_resp_send_chunk(
        req,
        part_buf,
        hlen
      );

      if (res == ESP_OK) {

        res = httpd_resp_send_chunk(
          req,
          (const char *)fb->buf,
          fb->len
        );
      }

      if (res == ESP_OK) {

        res = httpd_resp_send_chunk(
          req,
          "\r\n",
          2
        );
      }

      esp_camera_fb_return(fb);
    }

    if (res != ESP_OK)
      break;
  }

  return res;
}


void startCameraServer() {

  httpd_config_t config =
    HTTPD_DEFAULT_CONFIG();

  config.server_port = 80;

  httpd_uri_t stream_uri = {
    .uri       = "/stream",
    .method    = HTTP_GET,
    .handler   = stream_handler,
    .user_ctx  = NULL
  };

  if (
    httpd_start(
      &stream_httpd,
      &config
    ) == ESP_OK
  ) {

    httpd_register_uri_handler(
      stream_httpd,
      &stream_uri
    );
  }
}


void setup() {

  Serial.begin(115200);

  Serial.setDebugOutput(true);

  Serial.println();

  camera_config_t config;

  config.ledc_channel =
    LEDC_CHANNEL_0;

  config.ledc_timer =
    LEDC_TIMER_0;

  config.pin_d0 =
    Y2_GPIO_NUM;

  config.pin_d1 =
    Y3_GPIO_NUM;

  config.pin_d2 =
    Y4_GPIO_NUM;

  config.pin_d3 =
    Y5_GPIO_NUM;

  config.pin_d4 =
    Y6_GPIO_NUM;

  config.pin_d5 =
    Y7_GPIO_NUM;

  config.pin_d6 =
    Y8_GPIO_NUM;

  config.pin_d7 =
    Y9_GPIO_NUM;

  config.pin_xclk =
    XCLK_GPIO_NUM;

  config.pin_pclk =
    PCLK_GPIO_NUM;

  config.pin_vsync =
    VSYNC_GPIO_NUM;

  config.pin_href =
    HREF_GPIO_NUM;

  config.pin_sccb_sda =
    SIOD_GPIO_NUM;

  config.pin_sccb_scl =
    SIOC_GPIO_NUM;

  config.pin_pwdn =
    PWDN_GPIO_NUM;

  config.pin_reset =
    RESET_GPIO_NUM;

  config.xclk_freq_hz =
    20000000;

  config.pixel_format =
    PIXFORMAT_JPEG;

  config.frame_size =
    CAM_FRAME_SIZE;

  config.jpeg_quality =
    CAM_JPEG_QUALITY;

  config.fb_count = 2;

  config.grab_mode =
    CAMERA_GRAB_LATEST;

  config.fb_location =
    psramFound()
    ? CAMERA_FB_IN_PSRAM
    : CAMERA_FB_IN_DRAM;

  if (
    esp_camera_init(
      &config
    ) != ESP_OK
  ) {

    Serial.println(
      "Camera init failed"
    );

    return;
  }

#if LOCK_CAMERA

  sensor_t *s =
    esp_camera_sensor_get();

  s->set_whitebal(
    s,
    0
  );

  s->set_awb_gain(
    s,
    0
  );

  s->set_exposure_ctrl(
    s,
    0
  );

  s->set_aec_value(
    s,
    AEC_VALUE
  );

  s->set_gain_ctrl(
    s,
    0
  );

  s->set_agc_gain(
    s,
    AGC_GAIN
  );

#endif

  WiFi.mode(
    WIFI_STA
  );

  // ==========================================
  // DHCP - KHÔNG DÙNG IP TĨNH NỮA
  // ==========================================
  WiFi.begin(
    ssid,
    password
  );

  WiFi.setSleep(false);

  Serial.print(
    "Connecting WiFi"
  );

  unsigned long t0 =
    millis();

  while (
    WiFi.status()
    != WL_CONNECTED
  ) {

    delay(500);

    Serial.print(".");

    if (
      millis() - t0
      > 30000
    ) {

      Serial.println(
        "\nWiFi timeout, restarting..."
      );

      ESP.restart();
    }
  }

  Serial.println(
    "\nWiFi connected"
  );

  Serial.print(
    "IP CAM: "
  );

  Serial.println(
    WiFi.localIP()
  );

  // ==========================================
  // mDNS: esp32cam.local
  // ==========================================
  if (
    !MDNS.begin(
      "esp32cam"
    )
  ) {

    Serial.println(
      "mDNS CAM loi!"
    );

  } else {

    MDNS.addService(
      "http",
      "tcp",
      80
    );

    Serial.println(
      "Camera Stream: "
      "http://esp32cam.local/stream"
    );
  }

  startCameraServer();
}


void loop() {

  if (
    WiFi.status()
    != WL_CONNECTED
  ) {

    delay(5000);

    if (
      WiFi.status()
      != WL_CONNECTED
    ) {

      ESP.restart();
    }
  }

  delay(1000);
}