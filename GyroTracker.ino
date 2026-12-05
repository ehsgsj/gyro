// M5StickC Plus2 - отслеживание гироскопа
// Библиотека: M5Unified
// Кнопка A (под экраном): обнулить поворот (yaw)
// Кнопка B (сбоку): следующий экран
// Удерживать A 1 секунду: калибровка гироскопа

#include <M5Unified.h>
#include <math.h>

M5Canvas canvas(&M5.Display);

float q0 = 1, q1 = 0, q2 = 0, q3 = 0;   // ориентация (кватернион)
float biasX = 0, biasY = 0, biasZ = 0;  // смещение нуля гироскопа
float ax, ay, az, gx, gy, gz;           // данные в осях экрана
float yawZero = 0;
int page = 0;
uint32_t lastUs = 0, lastDraw = 0, lastSerial = 0;

const float KP = 1.0f;  // сила коррекции по акселерометру

// Читаем датчик и переводим оси под горизонтальный экран:
// X - вправо, Y - вверх, Z - из экрана
bool readImu() {
  if (!M5.Imu.update()) return false;
  auto d = M5.Imu.getImuData();
  ax = -d.accel.y;  ay = d.accel.x;  az = d.accel.z;
  gx = -d.gyro.y;   gy = d.gyro.x;   gz = d.gyro.z;
  return true;
}

// Начальная ориентация по акселерометру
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
    if (n > 0 && maxG - minG < 8.0f) {  // устройство лежало спокойно
      biasX = sx / n;  biasY = sy / n;  biasZ = sz / n;
      break;
    }
    M5.Display.setCursor(10, 100);
    M5.Display.setTextColor(TFT_RED);
    M5.Display.println("Moved! Retry");
    delay(1000);
  }
  initOrientation();
}

// Фильтр Махони: гироскоп + акселерометр
void updateFilter(float dt) {
  float wx = (gx - biasX) * DEG_TO_RAD;
  float wy = (gy - biasY) * DEG_TO_RAD;
  float wz = (gz - biasZ) * DEG_TO_RAD;

  float norm = sqrtf(ax * ax + ay * ay + az * az);
  if (norm > 0.8f && norm < 1.2f) {  // не корректируем при тряске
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

void getAngles(float &roll, float &pitch, float &yaw) {
  float ux = 2 * (q1 * q3 - q0 * q2);
  float uy = 2 * (q0 * q1 + q2 * q3);
  float uz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
  pitch = atan2f(uy, uz) * RAD_TO_DEG;
  roll = atan2f(-ux, sqrtf(uy * uy + uz * uz)) * RAD_TO_DEG;
  yaw = rawYaw() - yawZero;
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;
}

void drawNumbers() {
  float r, p, y;
  getAngles(r, p, y);
  canvas.setTextSize(2);
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(5, 5);
  canvas.print("ANGLES");
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(5, 30);   canvas.printf("Roll : %7.1f", r);
  canvas.setCursor(5, 52);   canvas.printf("Pitch: %7.1f", p);
  canvas.setCursor(5, 74);   canvas.printf("Yaw  : %7.1f", y);
  canvas.setTextSize(1);
  canvas.setTextColor(TFT_GREEN);
  canvas.setCursor(5, 102);
  canvas.printf("Gyro  X%6.0f Y%6.0f Z%6.0f", gx - biasX, gy - biasY, gz - biasZ);
  canvas.setCursor(5, 116);
  canvas.printf("Accel X%6.2f Y%6.2f Z%6.2f", ax, ay, az);
}

void drawCube() {
  static const int8_t v[8][3] = {
    {-1,-1,-1},{1,-1,-1},{1,1,-1},{-1,1,-1},
    {-1,-1, 1},{1,-1, 1},{1,1, 1},{-1,1, 1}};
  static const uint8_t e[12][2] = {
    {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},
    {0,4},{1,5},{2,6},{3,7}};

  float R[3][3] = {
    {1 - 2*(q2*q2 + q3*q3), 2*(q1*q2 - q0*q3),     2*(q1*q3 + q0*q2)},
    {2*(q1*q2 + q0*q3),     1 - 2*(q1*q1 + q3*q3), 2*(q2*q3 - q0*q1)},
    {2*(q1*q3 - q0*q2),     2*(q2*q3 + q0*q1),     1 - 2*(q1*q1 + q2*q2)}};

  float cz = cosf(yawZero * DEG_TO_RAD), sz = sinf(yawZero * DEG_TO_RAD);
  int px[8], py[8];
  for (int i = 0; i < 8; i++) {
    float wx = v[i][0] * cz - v[i][1] * sz;
    float wy = v[i][0] * sz + v[i][1] * cz;
    float wz = v[i][2];
    // из мировых осей в оси устройства
    float x = R[0][0]*wx + R[1][0]*wy + R[2][0]*wz;
    float y = R[0][1]*wx + R[1][1]*wy + R[2][1]*wz;
    float z = R[0][2]*wx + R[1][2]*wy + R[2][2]*wz;
    float k = 140.0f / (5.0f - z);
    px[i] = 120 + (int)(x * k);
    py[i] = 70 - (int)(y * k);
  }
  for (int i = 0; i < 12; i++) {
    uint16_t color = i < 4 ? TFT_RED : (i < 8 ? TFT_GREEN : TFT_WHITE);
    canvas.drawLine(px[e[i][0]], py[e[i][0]], px[e[i][1]], py[e[i][1]], color);
  }
  canvas.setTextSize(1);
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(5, 5);
  canvas.print("3D CUBE");
}

void drawLevel() {
  float r, p, y;
  getAngles(r, p, y);
  float ux = 2 * (q1 * q3 - q0 * q2);
  float uy = 2 * (q0 * q1 + q2 * q3);
  const int cx = 168, cy = 67, rad = 60;

  float dx = ux * 110, dy = -uy * 110;
  float len = sqrtf(dx * dx + dy * dy);
  if (len > rad - 9) {
    dx *= (rad - 9) / len;
    dy *= (rad - 9) / len;
  }
  bool flat = fabsf(r) < 2 && fabsf(p) < 2;

  canvas.drawCircle(cx, cy, rad, TFT_WHITE);
  canvas.drawCircle(cx, cy, 12, TFT_DARKGREY);
  canvas.drawFastHLine(cx - rad, cy, rad * 2, TFT_DARKGREY);
  canvas.drawFastVLine(cx, cy - rad, rad * 2, TFT_DARKGREY);
  canvas.fillCircle(cx + (int)dx, cy + (int)dy, 8, flat ? TFT_GREEN : TFT_ORANGE);

  canvas.setTextSize(1);
  canvas.setTextColor(TFT_CYAN);
  canvas.setCursor(5, 5);
  canvas.print("LEVEL");
  canvas.setTextSize(2);
  canvas.setTextColor(TFT_WHITE);
  canvas.setCursor(5, 40);  canvas.printf("R%6.1f", r);
  canvas.setCursor(5, 70);  canvas.printf("P%6.1f", p);
}

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);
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
  if (M5.BtnB.wasPressed()) page = (page + 1) % 3;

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
    if (page == 0) drawNumbers();
    else if (page == 1) drawCube();
    else drawLevel();
    canvas.setTextSize(1);
    canvas.setTextColor(TFT_YELLOW);
    canvas.setCursor(200, 5);
    canvas.printf("%d%%", (int)M5.Power.getBatteryLevel());
    canvas.pushSprite(0, 0);
  }

  if (millis() - lastSerial >= 100) {
    lastSerial = millis();
    float r, p, y;
    getAngles(r, p, y);
    Serial.printf("%.1f,%.1f,%.1f\n", r, p, y);
  }
}
