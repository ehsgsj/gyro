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
  q2 += ( a * wy - b * wz + d * wx) * h;
  q3 += ( a * wz + b * wy - c * wx) * h;
  float n = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 /= n;  q1 /= n;  q2 /= n;  q3 /= n;
}

float rawYaw() {
  return atan2f(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;
}

void drawCube() {
  static const int8_t v[8][3] = {
    {-1,-1,-1},{1,-1,-1},{1,1,-1},{-1,1,-1},
    {-1,-1, 1},{1,-1, 1},{1,1, 1},{-1,1, 1}};
  static const uint8_t f[6][4] = {
    {0,1,2,3},{4,5,6,7},{0,1,5,4},{2,3,7,6},{1,2,6,5},{0,3,7,4}};
  static const int8_t nrm[6][3] = {
    {0,0,-1},{0,0,1},{0,-1,0},{0,1,0},{1,0,0},{-1,0,0}};
  const uint16_t color[6] = {
    TFT_RED, TFT_BLUE, TFT_DARKGREEN, TFT_ORANGE, TFT_PURPLE, TFT_DARKCYAN};

  float R[3][3] = {
    {1 - 2*(q2*q2 + q3*q3), 2*(q1*q2 - q0*q3),     2*(q1*q3 + q0*q2)},
    {2*(q1*q2 + q0*q3),     1 - 2*(q1*q1 + q3*q3), 2*(q2*q3 - q0*q1)},
    {2*(q1*q3 - q0*q2),     2*(q2*q3 + q0*q1),     1 - 2*(q1*q1 + q2*q2)}};

  float cz = cosf(yawZero * DEG_TO_RAD), sz = sinf(yawZero * DEG_TO_RAD);

  // из мировых осей в оси устройства
  auto rotate = [&](float ix, float iy, float iz, float &x, float &y, float &z) {
    float wx = ix * cz - iy * sz;
    float wy = ix * sz + iy * cz;
    x = R[0][0]*wx + R[1][0]*wy + R[2][0]*iz;
    y = R[0][1]*wx + R[1][1]*wy + R[2][1]*iz;
    z = R[0][2]*wx + R[1][2]*wy + R[2][2]*iz;
  };

  int px[8], py[8];
  for (int i = 0; i < 8; i++) {
    float x, y, z;
    rotate(v[i][0], v[i][1], v[i][2], x, y, z);
    float k = 185.0f / (5.0f - z);
    px[i] = 160 + (int)(x * k);
    py[i] = 67 - (int)(y * k);
  }

  // рисуем только видимые грани
  for (int i = 0; i < 6; i++) {
    float x, y, z;
    rotate(nrm[i][0], nrm[i][1], nrm[i][2], x, y, z);
    if (z <= 0.2f) continue;
    const uint8_t *p = f[i];
    canvas.fillTriangle(px[p[0]], py[p[0]], px[p[1]], py[p[1]], px[p[2]], py[p[2]], color[i]);
    canvas.fillTriangle(px[p[0]], py[p[0]], px[p[2]], py[p[2]], px[p[3]], py[p[3]], color[i]);
    for (int j = 0; j < 4; j++) {
      int n = (j + 1) % 4;
      canvas.drawLine(px[p[j]], py[p[j]], px[p[n]], py[p[n]], TFT_WHITE);
    }
  }
}

void drawText() {
  canvas.setTextSize(1);
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(4, 30);  canvas.print("GYRO deg/s");
  canvas.setTextSize(2);
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(4, 48);  canvas.printf("X%5.0f", gx - biasX);
  canvas.setCursor(4, 72);  canvas.printf("Y%5.0f", gy - biasY);
  canvas.setCursor(4, 96);  canvas.printf("Z%5.0f", gz - biasZ);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  M5.Display.setRotation(1);
  M5.Display.setBrightness(120);
  M5.BtnA.setHoldThresh(1000);

  if (!M5.Imu.isEnabled()) {
    M5.Display.setTextSize(2);
    M5.Display.println("IMU not found!");
    while (true) delay(1000);
  }
  canvas.createSprite(M5.Display.width(), M5.Display.height());
  calibrate();
}

void loop() {
  M5.update();

  if (M5.BtnA.wasHold()) calibrate();
  else if (M5.BtnA.wasClicked()) yawZero = rawYaw();

  if (readImu()) {
    uint32_t now = micros();
    float dt = (now - lastUs) * 1e-6f;
    lastUs = now;
    if (dt > 0.1f) dt = 0.1f;
    updateFilter(dt);
  }

  if (millis() - lastDraw >= 33) {
    lastDraw = millis();
    canvas.fillSprite(TFT_BLACK);
    drawCube();
    drawText();
    canvas.pushSprite(0, 0);
  }
}
