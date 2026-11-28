/*
 * dk_dong_co_wifi_v3.ino  -  ESP8266 điều khiển 2 động cơ qua WiFi (L298N)
 *
 * Thay đổi so với v2:
 *  - analogWriteRange(255): đúng thang 0-255 như comment
 *  - Watchdog: tự dừng motor nếu > CMD_TIMEOUT ms không nhận lệnh
 *  - Thêm /drive?l=..&r=..
 *  - Tắt WiFi sleep để giảm trễ
 *  - Giữ nguyên /forward /back /left /right /stop
 *
 * Đấu nối:
 *   D1->IN1  D2->IN2  D5->ENA
 *   D8->IN3  D7->IN4  D6->ENB
 */

#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266mDNS.h>

// ========== WIFI CONFIG ==========
const char* ssid     = "IQOO13";
const char* password = "11111111";

// ========== PIN DEFINE ==========
#define M1_IN1 D1
#define M1_IN2 D2
#define M1_EN  D5

#define M2_IN1 D8
#define M2_IN2 D7
#define M2_EN  D6

// ========== TỐC ĐỘ ==========
#define BASE_SPEED   100
#define TURN_SPEED   110

#define CMD_TIMEOUT  2000

ESP8266WebServer server(80);

unsigned long lastCmd = 0;

bool motorsRunning = false;


// ========== MOTOR CONTROL ==========
void stopMotor() {

  analogWrite(
    M1_EN,
    0
  );

  analogWrite(
    M2_EN,
    0
  );

  digitalWrite(
    M1_IN1,
    LOW
  );

  digitalWrite(
    M1_IN2,
    LOW
  );

  digitalWrite(
    M2_IN1,
    LOW
  );

  digitalWrite(
    M2_IN2,
    LOW
  );

  motorsRunning = false;
}


// speed: -255..255
void setMotor(
  int speedL,
  int speedR
) {

  speedL = constrain(
    speedL,
    -255,
    255
  );

  speedR = constrain(
    speedR,
    -255,
    255
  );

  // M1 thực tế là bánh PHẢI
  // M2 thực tế là bánh TRÁI

  // ----- M1: bánh PHẢI -----
  if (speedR >= 0) {

    digitalWrite(
      M1_IN1,
      HIGH
    );

    digitalWrite(
      M1_IN2,
      LOW
    );

    analogWrite(
      M1_EN,
      speedR
    );

  } else {

    digitalWrite(
      M1_IN1,
      LOW
    );

    digitalWrite(
      M1_IN2,
      HIGH
    );

    analogWrite(
      M1_EN,
      -speedR
    );
  }

  // ----- M2: bánh TRÁI -----
  if (speedL >= 0) {

    digitalWrite(
      M2_IN1,
      HIGH
    );

    digitalWrite(
      M2_IN2,
      LOW
    );

    analogWrite(
      M2_EN,
      speedL
    );

  } else {

    digitalWrite(
      M2_IN1,
      LOW
    );

    digitalWrite(
      M2_IN2,
      HIGH
    );

    analogWrite(
      M2_EN,
      -speedL
    );
  }

  motorsRunning = (
    speedL != 0
    ||
    speedR != 0
  );
}


void reply() {

  lastCmd =
    millis();

  server.send(
    200,
    "text/plain",
    "OK"
  );
}


// ========== SETUP ==========
void setup() {

  Serial.begin(115200);

  pinMode(
    M1_IN1,
    OUTPUT
  );

  pinMode(
    M1_IN2,
    OUTPUT
  );

  pinMode(
    M1_EN,
    OUTPUT
  );

  pinMode(
    M2_IN1,
    OUTPUT
  );

  pinMode(
    M2_IN2,
    OUTPUT
  );

  pinMode(
    M2_EN,
    OUTPUT
  );

  analogWriteRange(255);

  stopMotor();

  // ==============================
  // KẾT NỐI WIFI
  // ==============================

  WiFi.mode(
    WIFI_STA
  );

  WiFi.persistent(
    false
  );

  WiFi.setAutoReconnect(
    true
  );

  WiFi.setSleepMode(
    WIFI_NONE_SLEEP
  );

  // ==========================================
  // DHCP - KHÔNG DÙNG IP TĨNH NỮA
  // ==========================================
  WiFi.begin(
    ssid,
    password
  );

  Serial.println();

  Serial.print(
    "Connecting to WiFi"
  );

  while (
    WiFi.status()
    != WL_CONNECTED
  ) {

    delay(500);

    Serial.print(".");
  }

  Serial.println("");

  Serial.print(
    "Connected! IP Address: "
  );

  Serial.println(
    WiFi.localIP()
  );

  // ==========================================
  // mDNS: robot.local
  // ==========================================

  if (
    !MDNS.begin(
      "robot"
    )
  ) {

    Serial.println(
      "mDNS ROBOT loi!"
    );

  } else {

    MDNS.addService(
      "http",
      "tcp",
      80
    );

    Serial.println(
      "ROBOT: http://robot.local/"
    );
  }

  // ----- CÁC LỆNH ĐIỀU KHIỂN -----

  server.on(
    "/",
    []() {

      server.send(
        200,
        "text/plain",
        "ESP8266 Robot Ready"
      );
    }
  );

  server.on(
    "/forward",
    []() {

      setMotor(
        BASE_SPEED,
        BASE_SPEED
      );

      reply();
    }
  );

  server.on(
    "/back",
    []() {

      setMotor(
        -BASE_SPEED,
        -BASE_SPEED
      );

      reply();
    }
  );

  server.on(
    "/left",
    []() {

      setMotor(
        -TURN_SPEED,
        TURN_SPEED
      );

      reply();
    }
  );

  server.on(
    "/right",
    []() {

      setMotor(
        TURN_SPEED,
        -TURN_SPEED
      );

      reply();
    }
  );

  server.on(
    "/stop",
    []() {

      stopMotor();

      reply();
    }
  );

  server.on(
    "/drive",
    []() {

      if (
        !server.hasArg("l")
        ||
        !server.hasArg("r")
      ) {

        server.send(
          400,
          "text/plain",
          "need l and r"
        );

        return;
      }

      setMotor(
        server.arg("l").toInt(),
        server.arg("r").toInt()
      );

      reply();
    }
  );

  server.begin();
}


// ========== LOOP ==========
void loop() {

  // mDNS ESP8266 cần được cập nhật
  MDNS.update();

  server.handleClient();

  if (
    motorsRunning
  ) {

    if (
      millis() - lastCmd
      > CMD_TIMEOUT

      ||

      WiFi.status()
      != WL_CONNECTED
    ) {

      stopMotor();
    }
  }
}