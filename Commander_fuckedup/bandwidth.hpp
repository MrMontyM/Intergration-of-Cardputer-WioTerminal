
#ifndef COMMANDER_BANDWIDTH_HPP
#define COMMANDER_BANDWIDTH_HPP

#include <Arduino.h>

// Display catalogue only.
// The active Commander UART remains fixed at 115200.
static const uint32_t COMMANDER_BAUD_OPTIONS[] = {
  300UL, 600UL, 1200UL, 2400UL,
  4800UL, 9600UL, 14400UL, 19200UL,
  28800UL, 38400UL, 57600UL, 74880UL,
  115200UL, 230400UL, 460800UL, 921600UL
};

static const uint8_t COMMANDER_BAUD_OPTION_COUNT =
  sizeof(COMMANDER_BAUD_OPTIONS) /
  sizeof(COMMANDER_BAUD_OPTIONS[0]);

static const uint32_t COMMANDER_FIXED_BAUD = 115200UL;

static const uint8_t COMMANDER_BANDWIDTH_VISIBLE_ROWS = 8;

static uint8_t commanderBandwidthScroll = 0;


// --------------------------------------------------
// DRAW BANDWIDTH PAGE
// --------------------------------------------------

static void commanderDrawBandwidthPage() {

  beginPage("UART BANDWIDTH", false);

  tft.fillRect(0, 66, 320, 144, C_BG);

  tft.setTextColor(C_MUTED, C_BG);
  tft.drawString("Available rates (display only)", 8, 189, 1);

  tft.drawCentreString(
    "ACTIVE / LOCKED: 115200",
    160, 70, 1
  );

  uint8_t maxScroll =
    COMMANDER_BAUD_OPTION_COUNT > COMMANDER_BANDWIDTH_VISIBLE_ROWS
      ? COMMANDER_BAUD_OPTION_COUNT - COMMANDER_BANDWIDTH_VISIBLE_ROWS
      : 0;

  if (commanderBandwidthScroll > maxScroll) {
    commanderBandwidthScroll = maxScroll;
  }

  for (uint8_t row = 0;
       row < COMMANDER_BANDWIDTH_VISIBLE_ROWS;
       row++) {

    uint8_t idx = commanderBandwidthScroll + row;

    if (idx >= COMMANDER_BAUD_OPTION_COUNT) {
      break;
    }

    uint32_t baud = COMMANDER_BAUD_OPTIONS[idx];

    int y = 80 + row * 13;

    bool active = (baud == COMMANDER_FIXED_BAUD);

    // First baud rate in each category.
    bool categoryStart =
      baud == 300 ||
      baud == 4800 ||
      baud == 28800 ||
      baud == 230400;

    // Active rate takes priority over category colour.
    uint16_t rowColor =
      active ? C_ACCENT :
      categoryStart ? C_GREEN :
      C_TEXT;

    tft.setTextColor(rowColor, C_BG);

    String line = "  -- ";
    line += String(baud);
    line += active ? " --  LOCKED" : " --";

    tft.drawCentreString(line, 160, y, 2);
  }

  endPage();
}


// --------------------------------------------------
// BANDWIDTH SCROLLING
// --------------------------------------------------

static bool commanderBandwidthNavigate(int direction) {

  uint8_t maxScroll =
    COMMANDER_BAUD_OPTION_COUNT > COMMANDER_BANDWIDTH_VISIBLE_ROWS
      ? COMMANDER_BAUD_OPTION_COUNT - COMMANDER_BANDWIDTH_VISIBLE_ROWS
      : 0;

  if (direction > 0 &&
      commanderBandwidthScroll < maxScroll) {

    commanderBandwidthScroll++;

  }
  else if (direction < 0 &&
           commanderBandwidthScroll > 0) {

    commanderBandwidthScroll--;

  }
  else {
    return true;
  }

  screenDirty = true;
  navigationOnlyDirty = false;

  return true;
}

#endif  // COMMANDER_BANDWIDTH_HPP
