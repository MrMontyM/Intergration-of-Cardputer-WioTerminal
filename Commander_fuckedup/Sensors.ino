// ============================ SENSORS PAGE ============================
// Wio Terminal on-board sensors:
//   accelerometer  LIS3DHTR on I2C, address 0x19 (Wire)
//   light sensor   analog input SENSOR_LIGHT_PIN (A7 on the Wio Terminal)
// Microphone and analog header input are listed on the menu but are not
// wired in this build.

#ifndef SENSOR_LIGHT_PIN
#define SENSOR_LIGHT_PIN A7
#endif

static const uint8_t LIS3DH_ADDR = 0x19;
static const uint8_t LIS3DH_REG_WHO_AM_I = 0x0F;
static const uint8_t LIS3DH_REG_CTRL1 = 0x20;
static const uint8_t LIS3DH_REG_CTRL4 = 0x23;
static const uint8_t LIS3DH_REG_OUT_X_L = 0x28;
static const uint8_t LIS3DH_WHO_AM_I_VALUE = 0x33;
static const uint32_t SENSOR_REFRESH_MS = 200;

static bool sensorAccelReady = false;
static float sensorAccelG[3] = { 0, 0, 0 };
static int sensorLightRaw = 0;

static bool lisWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(LIS3DH_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Reads n registers starting at reg (auto-increment bit set for multi-byte).
static bool lisRead(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(LIS3DH_ADDR);
  Wire.write(n > 1 ? (reg | 0x80) : reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)LIS3DH_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

static void sensorsInit() {
  uint8_t id = 0;
  sensorAccelReady = lisRead(LIS3DH_REG_WHO_AM_I, &id, 1) && id == LIS3DH_WHO_AM_I_VALUE;
  if (sensorAccelReady) {
    lisWrite(LIS3DH_REG_CTRL1, 0x57);  // 100 Hz, normal mode, X/Y/Z enabled
    lisWrite(LIS3DH_REG_CTRL4, 0x00);  // +/-2 g, continuous update
  }
}

static void sensorsReadAccel() {
  uint8_t b[6];
  if (!lisRead(LIS3DH_REG_OUT_X_L, b, 6)) return;
  for (uint8_t i = 0; i < 3; i++) {
    int16_t raw = (int16_t)((b[i * 2 + 1] << 8) | b[i * 2]);
    raw >>= 4;                       // 12-bit, left-justified data
    sensorAccelG[i] = raw * 0.001f;  // 1 mg per count at +/-2 g
  }
}

// One accelerometer axis: label, value, and a bar around a centre line (+/-1 g).
static void sensorsPaintAxis(int y, const char *name, float g) {
  tft.fillRect(8, y - 2, 304, 20, C_BG);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString(name, 12, y, 2);
  String v = (g >= 0 ? "+" : "") + String(g, 3) + " g";
  tft.drawString(v, 40, y, 2);
  tft.drawRect(150, y + 4, 160, 8, C_MUTED);
  float mag = g;
  if (mag > 1.0f) mag = 1.0f;
  if (mag < -1.0f) mag = -1.0f;
  int w = (int)(fabs(mag) * 78.0f);
  if (w > 0) {
    if (g >= 0) tft.fillRect(231, y + 5, w, 6, C_ACCENT);
    else        tft.fillRect(231 - w, y + 5, w, 6, C_ACCENT);
  }
  tft.drawFastVLine(230, y + 2, 12, C_TEXT);
}

static void sensorsPaintLight(int y) {
  tft.fillRect(8, y - 2, 304, 20, C_BG);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString("RAW", 12, y, 2);
  tft.drawString(String(sensorLightRaw) + " / 1023", 40, y, 2);
  tft.drawRect(150, y + 4, 160, 8, C_MUTED);
  int w = sensorLightRaw * 158 / 1023;
  if (w < 0) w = 0;
  if (w > 158) w = 158;
  if (w > 0) tft.fillRect(151, y + 5, w, 6, C_ACCENT);
}

static void sensorsPaintValues() {
  if (sensorView == 1) {
    sensorsPaintAxis(84, "X", sensorAccelG[0]);
    sensorsPaintAxis(114, "Y", sensorAccelG[1]);
    sensorsPaintAxis(144, "Z", sensorAccelG[2]);
  } else if (sensorView == 2) {
    sensorsPaintLight(84);
  }
}

static void sensorsDrawView() {
  const char *title = sensorView == 1 ? "ACCELEROMETER"
                    : sensorView == 2 ? "LIGHT SENSOR"
                    : sensorView == 3 ? "MICROPHONE"
                    : "ANALOG VOLTAGE";
  beginPage(title, false);
  tft.fillRect(0, 66, 320, 144, C_BG);

  if (sensorView == 1) {
    if (sensorAccelReady) {
      sensorsPaintValues();
      tft.setTextColor(C_MUTED, C_BG);
      tft.drawString("Bars show +/-1 g from the centre line", 8, 178, 1);
    } else {
      tft.setTextColor(C_AMBER, C_BG);
      tft.drawString("LIS3DHTR not found on I2C address 0x19", 8, 84, 1);
      tft.drawString("Accelerometer did not answer its ID check.", 8, 98, 1);
    }
  } else if (sensorView == 2) {
    sensorsPaintValues();
    tft.setTextColor(C_MUTED, C_BG);
    tft.drawString("Analog input A7, raw counts 0 to 1023", 8, 118, 1);
  } else if (sensorView == 3) {
    tft.setTextColor(C_AMBER, C_BG);
    tft.drawString("Microphone is not wired in this build.", 8, 84, 1);
    tft.setTextColor(C_MUTED, C_BG);
    tft.drawString("It needs the Wio PDM microphone driver.", 8, 98, 1);
  } else {
    tft.setTextColor(C_AMBER, C_BG);
    tft.drawString("Analog header input is not wired in this build.", 8, 84, 1);
    tft.setTextColor(C_MUTED, C_BG);
    tft.drawString("A header pin must be chosen before it is enabled.", 8, 98, 1);
  }
  endPage();
}

// Called from moduleLoop: refreshes only the value rows, never the whole page.
static void sensorsTick() {
  if (sensorView == 0 || currentPage != PAGE_SENSORS) return;
  uint32_t now = millis();
  if ((uint32_t)(now - sensorLastRead) < SENSOR_REFRESH_MS) return;
  sensorLastRead = now;
  if (sensorView == 1 && sensorAccelReady) {
    sensorsReadAccel();
    sensorsPaintValues();
  } else if (sensorView == 2) {
    sensorLightRaw = analogRead(SENSOR_LIGHT_PIN);
    sensorsPaintValues();
  }
}
