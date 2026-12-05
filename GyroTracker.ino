#include <M5Unified.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Preferences.h>

const char *HOST = "broker.hivemq.com";
const char *TOPIC = "m5vr/32b2bdc7";

WiFiClient net;
WebServer web(80);
DNSServer dns;
Preferences prefs;

float q0 = 1, q1 = 0, q2 = 0, q3 = 0, bx = 0, by = 0, bz = 0;
float ax, ay, az, gx, gy, gz, yawZero = 0, yaw = 0, pitch = 0;
uint32_t lastUs, lastSend, lastDraw, lastTry;
int shots = 0, centers = 0;
bool online = false;
char problem[24] = "WAIT";
uint32_t since = 0;

void show(const char *a, const char *b = "", const char *c = "") {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(0, 10);
  M5.Display.printf("%s\n\n%s\n\n%s", a, b, c);
}

bool readImu() {
  if (!M5.Imu.update()) return false;
  auto d = M5.Imu.getImuData();
  ax = d.accel.x; ay = d.accel.y; az = d.accel.z;
  gx = d.gyro.x;  gy = d.gyro.y;  gz = d.gyro.z;
  return true;
}

void calibrate() {
  show("CALIBRATION", "Put on table", "Don't move!");
  delay(1500);
  float sx = 0, sy = 0, sz = 0;
  int n = 0;
  uint32_t t = millis();
  while (n < 400 && millis() - t < 6000) {
    if (readImu()) { sx += gx; sy += gy; sz += gz; n++; }
    delay(2);
  }
  if (n) { bx = sx / n; by = sy / n; bz = sz / n; }
  float r = atan2f(ay, az), p = atan2f(-ax, sqrtf(ay * ay + az * az));
  q0 = cosf(r/2) * cosf(p/2); q1 = sinf(r/2) * cosf(p/2);
  q2 = cosf(r/2) * sinf(p/2); q3 = -sinf(r/2) * sinf(p/2);
  lastUs = micros();
}

void updateFilter(float dt) {
  float wx = (gx - bx) * DEG_TO_RAD, wy = (gy - by) * DEG_TO_RAD, wz = (gz - bz) * DEG_TO_RAD;
  float m = sqrtf(ax*ax + ay*ay + az*az);
  if (m > 0.8f && m < 1.2f) {
    float x = ax/m, y = ay/m, z = az/m;
    float vx = 2*(q1*q3 - q0*q2), vy = 2*(q0*q1 + q2*q3), vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;
    wx += y*vz - z*vy; wy += z*vx - x*vz; wz += x*vy - y*vx;
  }
  float h = 0.5f * dt, a = q0, b = q1, c = q2, d = q3;
  q0 += (-b*wx - c*wy - d*wz) * h;
  q1 += ( a*wx + c*wz - d*wy) * h;
  q2 += ( a*wy - b*wz + d*wx) * h;
  q3 += ( a*wz + b*wy - c*wx) * h;
  float n = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
  q0 /= n; q1 /= n; q2 /= n; q3 /= n;
  float fx = 2*(q1*q2 - q0*q3), fy = 1 - 2*(q1*q1 + q3*q3), fz = 2*(q2*q3 + q0*q1);
  yaw = atan2f(-fx, fy) * RAD_TO_DEG;
  pitch = asinf(constrain(fz, -1.0f, 1.0f)) * RAD_TO_DEG;
}

void setupPortal() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP("M5-VR");
  dns.start(53, "*", WiFi.softAPIP());
  web.onNotFound([]() {
    web.send(200, "text/html; charset=utf-8",
      "<meta name=viewport content='width=device-width'><h2>Wi-Fi для M5</h2>"
      "<form action=/save method=post>Имя сети:<br><input name=s autocapitalize=off><br>"
      "Пароль:<br><input name=p autocapitalize=off><br><br><button>Сохранить</button></form>");
  });
  web.on("/save", HTTP_POST, []() {
    prefs.putString("s", web.arg("s"));
    prefs.putString("p", web.arg("p"));
    web.send(200, "text/html; charset=utf-8", "<meta charset=utf-8>Сохранено");
    delay(1000);
    ESP.restart();
  });
  web.begin();
  show("WiFi setup:", "Join: M5-VR", "192.168.4.1");
  while (true) { dns.processNextRequest(); web.handleClient(); delay(2); }
}

void connectWifi() {
  String s = prefs.getString("s", ""), p = prefs.getString("p", "");
  if (s.length() == 0) setupPortal();
  show("WiFi...", s.c_str(), "Hold side btn = setup");
  WiFi.mode(WIFI_STA);
  WiFi.begin(s.c_str(), p.c_str());
  WiFi.setSleep(false);
  while (WiFi.status() != WL_CONNECTED) {
    M5.update();
    if (M5.BtnB.pressedFor(2000)) setupPortal();
    delay(20);
  }
}

bool fail(const char *why) {
  strlcpy(problem, why, sizeof(problem));
  net.stop();
  return false;
}

bool mqttConnect() {
  net.stop();
  if (WiFi.status() != WL_CONNECTED) return fail("NO WIFI");
  IPAddress ip;
  if (!WiFi.hostByName(HOST, ip)) return fail("NO DNS");
  if (!net.connect(ip, 1883)) return fail("PORT FAIL");
  net.setNoDelay(true);
  char id[24];
  snprintf(id, sizeof(id), "m5-%08lx", (unsigned long)esp_random());
  uint8_t b[64];
  int L = strlen(id), n = 0;
  const uint8_t head[] = {0x10, (uint8_t)(12 + L), 0, 4, 'M', 'Q', 'T', 'T', 4, 2, 0, 60, 0, (uint8_t)L};
  memcpy(b, head, sizeof(head)); n = sizeof(head);
  memcpy(b + n, id, L); n += L;
  if (net.write(b, n) != (size_t)n) return fail("SEND FAIL");
  uint32_t t = millis();
  while (net.available() < 4) {
    if (millis() - t > 5000) return fail("NO ANSWER");
    delay(10);
  }
  uint8_t r[4];
  for (int i = 0; i < 4; i++) r[i] = net.read();
  if (r[0] != 0x20 || r[3] != 0) return fail("REFUSED");
  since = millis();
  return true;
}

bool mqttPublish(const char *msg) {
  uint8_t b[128];
  int t = strlen(TOPIC), m = strlen(msg);
  b[0] = 0x30; b[1] = 2 + t + m; b[2] = 0; b[3] = t;
  memcpy(b + 4, TOPIC, t);
  memcpy(b + 4 + t, msg, m);
  return net.write(b, 4 + t + m) == (size_t)(4 + t + m);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(1);
  prefs.begin("wifi");
  connectWifi();
  calibrate();
  M5.Display.fillScreen(TFT_BLACK);
}

void loop() {
  M5.update();
  if (M5.BtnB.pressedFor(2000)) setupPortal();
  if (M5.BtnA.wasPressed()) shots++;
  if (M5.BtnB.wasClicked()) { yawZero = yaw; centers++; }

  if (readImu()) {
    uint32_t now = micros();
    float dt = min((now - lastUs) * 1e-6f, 0.1f);
    lastUs = now;
    updateFilter(dt);
  }
  float y = yaw - yawZero;
  if (y > 180) y -= 360;
  if (y < -180) y += 360;

  if (!net.connected()) {
    if (online) snprintf(problem, sizeof(problem), "DROP %lus", (unsigned long)((millis() - since) / 1000));
    online = false;
    if (millis() - lastTry > 3000) {
      online = mqttConnect();
      lastTry = millis();
      delay(200);
      lastUs = micros();
    }
  } else if (millis() - lastSend >= 66) {
    lastSend = millis();
    while (net.available()) net.read();
    char msg[64];
    snprintf(msg, sizeof(msg), "%.1f,%.1f,%d,%d", y, pitch, shots, centers);
    online = mqttPublish(msg);
  }

  if (millis() - lastDraw > 300) {
    lastDraw = millis();
    M5.Display.setTextSize(2);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setCursor(0, 10);
    M5.Display.printf("%-12s\n\nYaw  %6.1f  \nPitch%6.1f  \n\nBat %d%%  ",
      online ? "ONLINE" : problem, y, pitch, (int)M5.Power.getBatteryLevel());
    if (WiFi.status() != WL_CONNECTED) WiFi.reconnect();
  }
}
