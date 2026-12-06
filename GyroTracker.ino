#include <M5Unified.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>

#define SERVICE_ID "7a1e0001-5b7c-4c3a-9f10-32b2bdc70000"
#define DATA_ID    "7a1e0002-5b7c-4c3a-9f10-32b2bdc70000"

BLECharacteristic *data;
volatile bool online = false;

float q0 = 1, q1 = 0, q2 = 0, q3 = 0, bx = 0, by = 0, bz = 0;
float ax, ay, az, gx, gy, gz, yawZero = 0, yaw = 0, pitch = 0;
uint32_t lastUs, lastSend, lastDraw;
int shots = 0, centers = 0;

class Link : public BLEServerCallbacks {
  void onConnect(BLEServer *s) { online = true; }
  void onDisconnect(BLEServer *s) { online = false; BLEDevice::startAdvertising(); }
};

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

void startBluetooth() {
  BLEDevice::init("M5-VR");
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new Link());
  BLEService *service = server->createService(SERVICE_ID);
  data = service->createCharacteristic(DATA_ID, BLECharacteristic::PROPERTY_NOTIFY);
  data->addDescriptor(new BLE2902());
  service->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_ID);
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(1);
  calibrate();
  startBluetooth();
  M5.Display.fillScreen(TFT_BLACK);
}

void loop() {
  M5.update();
  if (M5.BtnA.wasPressed()) shots = (shots + 1) % 100;
  if (M5.BtnB.wasClicked()) { yawZero = yaw; centers = (centers + 1) % 100; }

  if (readImu()) {
    uint32_t now = micros();
    float dt = min((now - lastUs) * 1e-6f, 0.1f);
    lastUs = now;
    updateFilter(dt);
  }
  float y = yaw - yawZero;
  if (y > 180) y -= 360;
  if (y < -180) y += 360;

  if (online && millis() - lastSend >= 33) {
    lastSend = millis();
    char msg[24];
    snprintf(msg, sizeof(msg), "%.1f,%.1f,%d,%d", y, pitch, shots, centers);
    data->setValue((uint8_t *)msg, strlen(msg));
    data->notify();
  }

  if (millis() - lastDraw > 300) {
    lastDraw = millis();
    M5.Display.setTextSize(2);
    M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5.Display.setCursor(0, 10);
    M5.Display.printf("%-12s\n\nYaw  %6.1f  \nPitch%6.1f  \n\nBat %d%%  ",
      online ? "CONNECTED" : "BT: M5-VR", y, pitch, (int)M5.Power.getBatteryLevel());
  }
}
