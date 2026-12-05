#include <M5Unified.h>
#include <math.h>

M5Canvas canvas(&M5.Display);

float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
float biasX = 0, biasY = 0, biasZ = 0;
float ax, ay, az, gx, gy, gz;
float yawZero = 0;
uint32_t lastUs = 0, lastDraw = 0;
const float KP = 1.0f;

bool readImu() {
  if (!M5.Imu.update()) return false;
  auto d = M5.Imu.getImuData();
  ax = -d.accel.y;  ay = d.accel.x;  az = d.accel.z;
  gx = -d.gyro.y;   gy = d.gyro.x;   gz = d.gyro.z;
  return true;
}

void initOrientation() {
  uint32_t t = millis();
  while (!readImu() && millis() - t < 500) delay(2);
  float r = atan2f(ay, az);
  float p = atan2f(-ax, sqrtf(ay * ay + az * az));
  float cr = cosf(r / 2), sr = sinf(r / 2);
  float cp = cosf(p / 2), sp = sinf(p / 2);
  q0 = cr * cp;  q1 = sr * cp;  q2 = cr * sp;  q3 = -sr * sp;
  yawZero = 0;
  lastUs = micros();
}

void calibrate() {
  while (true) {
    M5.Display.fillScreen(TFT_BLACK);
    M5.Display.setTextColor(TFT_YELLOW);
    M5.Display.setTextSize(2);
    M5.Display.setCursor(10, 40);
    M5.Display.println("CALIBRATION");
    M5.Display.setCursor(10, 70);
    M5.Display.println("Don't move!");
    delay(1000);
    float sx = 0, sy = 0, sz = 0;
    float minG = 10000, maxG = -10000;
    int n = 0;
    uint32_t start = millis();
    while (n < 400 && millis() - start < 8000) {
      if (readImu()) {
        sx += gx;  sy += gy;  sz += gz;
        float s = gx + gy + gz;
        minG = min(minG, s);
        maxG = max(maxG, s);
        n++;
      }
      delay(2);
    }
    if (n > 0 && maxG - minG < 8.0f) {
      biasX = sx / n;  biasY = sy / n;  biasZ = sz / n;
      break;
    }
    M5.Display.setCursor(10, 100);
    M5.Display.println("Moved! Retry");
    delay(1000);
  }
  initOrientation();
}

void updateFilter(float dt) {
  float wx = (gx - biasX) * DEG_TO_RAD;
  float wy = (gy - biasY) * DEG_TO_RAD;
  float wz = (gz - biasZ) * DEG_TO_RAD;
  float norm = sqrtf(ax * ax + ay * ay + az * az);
  if (norm > 0.8f && norm < 1.2f) {
    float x = ax / norm, y = ay / norm, z = az / norm;
    float vx = 2 * (q1 * q3 - q0 * q2);
    float vy = 2 * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    wx += KP * (y * vz - z * vy);
    wy += KP * (z * vx - x * vz);
    wz += KP * (x * vy - y * vx);
  }
  float h = 0.5f * dt;
  float a = q0, b = q1, c = q2, d = q3;
  q0 += (-b * wx - c * wy - d * wz) * h;
  q1 += ( a * wx + c * wz - d * wy) * h;
  q2 += ( a * wy - b * wz + d
