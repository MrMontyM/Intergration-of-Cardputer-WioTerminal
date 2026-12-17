// ============================= SWD PAGE =============================
// ARM Serial Wire Debug host, bit-banged on two GPIO pins of the 40-pin header.
// Read-only: identifies the target and reports its state. It does not read
// or write target memory contents, halt, reset, or program the target.
// Acquire firmware and SWD traffic capture are not part of this build.
//
// Logic level is 3.3 V. Level-shift any 5 V target before connecting.
// Set the two pins below before use; with -1 the page reports "pins not set".

#ifndef SWD_CLK_PIN
#define SWD_CLK_PIN -1   // header pin wired to the target SWCLK
#endif
#ifndef SWD_IO_PIN
#define SWD_IO_PIN -1    // header pin wired to the target SWDIO
#endif
#define SWD_HALF_BIT_US 2

static const char *swdMessage = "";

// Identify results
static bool swdLinkOk = false;
static bool swdPowerOk = false;
static bool swdMemOk = false;
static bool swdHaltKnown = false;
static bool swdHalted = false;
static uint32_t swdDpidr = 0;
static uint32_t swdApIdr = 0;
static uint32_t swdCpuid = 0;
static char swdNote[48] = "";

static bool swdPinsSet() { return SWD_CLK_PIN >= 0 && SWD_IO_PIN >= 0; }

static void swdIoDrive()   { pinMode(SWD_IO_PIN, OUTPUT); }
static void swdIoRelease() { pinMode(SWD_IO_PIN, INPUT_PULLUP); }

static void swdWriteBit(uint8_t b) {
  digitalWrite(SWD_CLK_PIN, LOW);
  digitalWrite(SWD_IO_PIN, b ? HIGH : LOW);   // target samples on the rising edge
  delayMicroseconds(SWD_HALF_BIT_US);
  digitalWrite(SWD_CLK_PIN, HIGH);
  delayMicroseconds(SWD_HALF_BIT_US);
}

static uint8_t swdReadBit() {
  digitalWrite(SWD_CLK_PIN, LOW);
  delayMicroseconds(SWD_HALF_BIT_US);
  digitalWrite(SWD_CLK_PIN, HIGH);            // target drives data after the falling edge
  uint8_t b = digitalRead(SWD_IO_PIN) ? 1 : 0;
  delayMicroseconds(SWD_HALF_BIT_US);
  return b;
}

// One clock cycle with SWDIO released (turnaround).
static void swdTurnaround() {
  digitalWrite(SWD_CLK_PIN, LOW);
  delayMicroseconds(SWD_HALF_BIT_US);
  digitalWrite(SWD_CLK_PIN, HIGH);
  delayMicroseconds(SWD_HALF_BIT_US);
}

// Sends one request packet and handles its data phase.
// Returns the 3-bit ACK (1 = OK, 2 = WAIT, 4 = FAULT) or 0xFF on a parity error.
static uint8_t swdPacket(bool apndp, bool rnw, uint8_t addr, uint32_t &data) {
  uint8_t a2 = (addr >> 2) & 1, a3 = (addr >> 3) & 1;
  uint8_t parity = (apndp + rnw + a2 + a3) & 1;
  uint8_t req = 0x81 | (apndp << 1) | (rnw << 2) | (a2 << 3) | (a3 << 4) | (parity << 5);

  swdIoDrive();
  for (uint8_t i = 0; i < 8; i++) swdWriteBit((req >> i) & 1);
  swdIoRelease();
  swdTurnaround();

  uint8_t ack = 0;
  for (uint8_t i = 0; i < 3; i++) ack |= swdReadBit() << i;
  if (ack != 1) {                 // WAIT or FAULT: no data phase
    swdTurnaround();
    return ack;
  }

  if (rnw) {
    uint32_t v = 0;
    uint8_t p = 0;
    for (uint8_t i = 0; i < 32; i++) {
      uint8_t b = swdReadBit();
      v |= (uint32_t)b << i;
      p ^= b;
    }
    uint8_t pb = swdReadBit();
    swdTurnaround();
    if ((p ^ pb) != 0) return 0xFF;
    data = v;
  } else {
    swdTurnaround();
    swdIoDrive();
    uint8_t p = 0;
    for (uint8_t i = 0; i < 32; i++) {
      uint8_t b = (data >> i) & 1;
      swdWriteBit(b);
      p ^= b;
    }
    swdWriteBit(p);
    swdWriteBit(0);               // idle
  }
  return 1;
}

// Full transfer with WAIT retries. On FAULT or error, clears sticky errors (DP ABORT).
static bool swdTransfer(bool apndp, bool rnw, uint8_t addr, uint32_t &data) {
  for (uint8_t attempt = 0; attempt < 20; attempt++) {
    uint8_t ack = swdPacket(apndp, rnw, addr, data);
    if (ack == 1) return true;
    if (ack != 2) break;
    delayMicroseconds(50);
  }
  uint32_t clear = 0x1E;          // ABORT: clear all sticky error flags
  swdPacket(false, false, 0x0, clear);
  return false;
}

// Line reset followed by the JTAG-to-SWD switch sequence.
static void swdConnectSequence() {
  swdIoDrive();
  digitalWrite(SWD_IO_PIN, HIGH);
  for (uint8_t i = 0; i < 56; i++) swdWriteBit(1);
  for (uint8_t i = 0; i < 16; i++) swdWriteBit((0xE79E >> i) & 1);
  for (uint8_t i = 0; i < 56; i++) swdWriteBit(1);
  swdWriteBit(0);
  swdWriteBit(0);
}

static String swdHex32(uint32_t v) {
  char b[12];
  snprintf(b, sizeof(b), "0x%08lX", (unsigned long)v);
  return String(b);
}

static const char *swdCoreName(uint16_t part) {
  switch (part) {
    case 0xC20: return "Cortex-M0";
    case 0xC60: return "Cortex-M0+";
    case 0xC23: return "Cortex-M3";
    case 0xC24: return "Cortex-M4";
    case 0xC27: return "Cortex-M7";
    case 0xD20: return "Cortex-M23";
    case 0xD21: return "Cortex-M33";
    default:    return "unknown core";
  }
}

// Read-only identification. Each step only reads registers.
static void swdRunIdentify() {
  swdLinkOk = swdPowerOk = swdMemOk = swdHaltKnown = swdHalted = false;
  swdDpidr = swdApIdr = swdCpuid = 0;
  swdNote[0] = 0;

  if (!swdPinsSet()) {
    strncpy(swdNote, "SWD pins not set: edit SWD.ino", sizeof(swdNote) - 1);
    return;
  }

  pinMode(SWD_CLK_PIN, OUTPUT);
  swdIoDrive();
  swdConnectSequence();

  // 1. DP IDCODE
  uint32_t v = 0;
  swdLinkOk = swdTransfer(false, true, 0x0, v);
  if (!swdLinkOk) {
    strncpy(swdNote, "No SWD response: check wiring, GND and power", sizeof(swdNote) - 1);
    goto done;
  }
  swdDpidr = v;

  // 2. Power up debug and system domains (CTRL/STAT)
  {
    uint32_t req = 0x50000000;
    swdTransfer(false, false, 0x4, req);
    for (uint8_t i = 0; i < 50 && !swdPowerOk; i++) {
      uint32_t st = 0;
      if (swdTransfer(false, true, 0x4, st)) swdPowerOk = (st & 0xA0000000) == 0xA0000000;
      delayMicroseconds(200);
    }
  }
  if (!swdPowerOk) {
    strncpy(swdNote, "Debug power-up not acknowledged", sizeof(swdNote) - 1);
    goto done;
  }

  // 3. AP0 identification register (bank F, offset 0xC)
  {
    uint32_t sel = 0x000000F0;
    swdTransfer(false, false, 0x8, sel);
    uint32_t posted = 0, idr = 0;
    swdTransfer(true, true, 0xC, posted);   // posted read
    swdTransfer(false, true, 0xC, idr);     // RDBUFF returns the value
    swdApIdr = idr;
    sel = 0;
    swdTransfer(false, false, 0x8, sel);
  }

  // 4. Core identity (CPUID) and run state (DHCSR), read through the MEM-AP
  {
    uint32_t sel0 = 0;
    swdTransfer(false, false, 0x8, sel0);   // SELECT: AP0, bank 0
    uint32_t addr = 0xE000ED00;
    swdTransfer(true, false, 0x4, addr);    // TAR = CPUID
    uint32_t posted = 0, cpuid = 0;
    swdMemOk = swdTransfer(true, true, 0xC, posted);
    if (swdMemOk) swdMemOk = swdTransfer(false, true, 0xC, cpuid);
    if (swdMemOk) swdCpuid = cpuid;

    if (swdMemOk) {
      uint32_t dhcsr_addr = 0xE000EDF0;
      swdTransfer(true, false, 0x4, dhcsr_addr);
      uint32_t p2 = 0, dhcsr = 0;
      if (swdTransfer(true, true, 0xC, p2) && swdTransfer(false, true, 0xC, dhcsr)) {
        swdHaltKnown = true;
        swdHalted = (dhcsr >> 17) & 1;
      }
    } else {
      strncpy(swdNote, "Memory access refused (device protected or AP disabled)", sizeof(swdNote) - 1);
    }
  }

done:
  swdIoRelease();
  pinMode(SWD_CLK_PIN, INPUT);
}

static void swdLine(int y, const String &s, uint16_t col) {
  tft.setTextColor(col, C_BG);
  tft.drawString(s, 8, y, 1);
}

static void swdDraw() {
  const char *title = swdView == 1 ? "TARGET IDENTIFY"
                    : swdView == 2 ? "ACQUIRE / CAPTURE"
                    : "PROJECT INFORMATION";
  beginPage(title, false);
  tft.fillRect(0, 66, 320, 144, C_BG);
  int y = 70;
  const int step = 13;

  if (swdView == 1) {
    if (swdPinsSet()) swdLine(y, "Pins: CLK " + String(SWD_CLK_PIN) + "  IO " + String(SWD_IO_PIN), C_MUTED);
    else              swdLine(y, "Pins: not set (edit SWD.ino)", C_AMBER);
    y += step;
    swdLine(y, swdLinkOk ? "SWD link: OK" : "SWD link: no response", swdLinkOk ? C_GREEN : C_AMBER);
    y += step;
    if (swdLinkOk) {
      uint8_t dpVer = (swdDpidr >> 12) & 0xF;
      swdLine(y, "DPIDR: " + swdHex32(swdDpidr) + "  DP v" + String(dpVer), C_TEXT);
      y += step;
      swdLine(y, swdPowerOk ? "Debug power-up: OK" : "Debug power-up: not acknowledged",
              swdPowerOk ? C_GREEN : C_AMBER);
      y += step;
      swdLine(y, "AP0 IDR: " + swdHex32(swdApIdr), C_TEXT);
      y += step;
    }
    if (swdMemOk) {
      uint16_t part = (swdCpuid >> 4) & 0xFFF;
      swdLine(y, String("Core: ") + swdCoreName(part) + "  CPUID " + swdHex32(swdCpuid), C_TEXT);
      y += step;
      if (swdHaltKnown)
        swdLine(y, swdHalted ? "Core state: halted" : "Core state: running", C_TEXT);
      y += step;
      swdLine(y, "Memory access: OK", C_GREEN);
      y += step;
    }
    if (swdNote[0]) swdLine(y, swdNote, C_AMBER);
  } else if (swdView == 2) {
    swdLine(y, swdMessage, C_AMBER);
    y += step;
    swdLine(y, "Only identification is included in this build.", C_MUTED);
  } else {
    swdLine(y, "Read-only SWD host on two header pins.", C_TEXT);
    y += step;
    swdLine(y, "Set SWD_CLK_PIN and SWD_IO_PIN in SWD.ino.", C_TEXT);
    y += step;
    swdLine(y, "Logic level 3.3 V: level-shift 5 V targets.", C_TEXT);
    y += step;
    swdLine(y, "Target must have debug access enabled.", C_TEXT);
    y += step;
    swdLine(y, "Identify never halts, resets or writes target.", C_MUTED);
  }
  endPage();
}

static bool swdSelect(uint8_t index) {
  if (index == 0) {
    swdRunIdentify();
    swdView = 1;
  } else if (index == 1) {
    swdMessage = "Firmware acquisition is not included in this build.";
    swdView = 2;
  } else if (index == 2) {
    swdMessage = "SWD traffic capture is not included in this build.";
    swdView = 2;
  } else {
    swdView = 3;
  }
  screenDirty = true;
  navigationOnlyDirty = false;
  return true;
}
