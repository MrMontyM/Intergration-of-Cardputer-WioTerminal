#include <TFT_eSPI.h>
#include <SPI.h>
#include <Wire.h>
#include <SD.h>

TFT_eSPI tft = TFT_eSPI();

// ---------------------------- MODULE HOOKS -----------------------------
// Defined in Functions.ino (same sketch, so no weak symbols: the IDE merges
// all .ino tabs into one file, and Functions.ino holds the real definitions).
// Every hook returns false / does nothing by default, which leaves the GUI
// behaving exactly as before.
void moduleSetup();                                // end of setup()
void moduleLoop();                                 // every loop(), after link polling
bool moduleSelect(uint8_t page, uint8_t index);    // B on a non-Back list row; true = handled
bool moduleNavigate(uint8_t page, int direction);  // A/C or key move; true = handled
bool moduleLinkLine(const String &line);           // each complete line from the Cardputer; true = handled
bool moduleLinkTxOwned();                          // true = GUI stops sending CMD:HELLO
bool moduleDrawPage(uint8_t page);                 // full-screen page owner; true = module drew it
bool moduleDrawBookPage();                         // true = module rendered the existing Book Viewer body
bool moduleBookBeforeBack();                       // true = Back handled by editor/save prompt
bool commanderSettingsSubpageActive();             // Settings-owned subpage state
void commanderDrawSettingsMenu();                  // Settings page menu renderer

#ifndef WIO_KEY_A
#define WIO_KEY_A (BUTTON_1)
#endif
#ifndef WIO_KEY_B
#define WIO_KEY_B (BUTTON_2)
#endif
#ifndef WIO_KEY_C
#define WIO_KEY_C (BUTTON_3)
#endif

#ifndef SDCARD_SS_PIN
#define SDCARD_SS_PIN 2
#endif

// Logical controls are positional, not the board's printed A/B/C labels.
// In the currently tested landscape orientation, the user's leftmost switch
// was previously behaving as C, so the left/right logical assignments are
// deliberately crossed here. If a different screen rotation is later enabled,
// update this positional map after checking the physical button order.
#define COMMANDER_BUTTON_LEFT_PIN WIO_KEY_C
#define COMMANDER_BUTTON_MIDDLE_PIN WIO_KEY_B
#define COMMANDER_BUTTON_RIGHT_PIN WIO_KEY_A

// ---------------------------- Configuration ----------------------------

static const uint32_t USB_BAUD = 115200;
static const uint32_t LINK_BAUD = 115200;
static const uint32_t EXTERNAL_UART_BAUD = 115200;
static const uint32_t LINK_PING_MS = 2000;
static const uint32_t LINK_TIMEOUT_MS = 6500;
static const uint16_t MAX_LOG_LINES = 120;
static const uint16_t MAX_LINE_CHARS = 120;

static const uint16_t C_BG = 0x0841;
static const uint16_t C_PANEL = 0x10A2;
static const uint16_t C_PANEL2 = 0x18E3;
static const uint16_t C_TEXT = 0xFFFF;
static const uint16_t C_MUTED = 0x9CF3;
static const uint16_t C_ACCENT = 0x07FF;
static const uint16_t C_GREEN = 0x07E0;
static const uint16_t C_AMBER = 0xFD20;
static const uint16_t C_RED = 0xF800;
static const uint16_t C_PURPLE = 0xA81F;

enum Page : uint8_t {
  PAGE_HOME,
  PAGE_CARDPUTER,
  PAGE_PROBE,
  PAGE_SERIAL,
  PAGE_GPIO,
  PAGE_I2C_SPI,
  PAGE_WIRELESS,
  PAGE_SENSORS,
  PAGE_WORKSPACE,
  PAGE_SETTINGS,
  PAGE_BOOK,
  PAGE_COUNT
};

enum SerialOwner : uint8_t {
  SERIAL_OWNER_CARDPUTER,
  SERIAL_OWNER_EXTERNAL
};

struct MenuItem {
  const char *title;
  const char *subtitle;
  Page page;
};

MenuItem menuItems[] = {
  { "CARDPUTER", "Keyboard / companion status", PAGE_CARDPUTER },
  { "SWD PROBE", "ARM debug / acquisition", PAGE_PROBE },
  { "RX / TX", "UART monitor and capture", PAGE_SERIAL },
  { "GPIO LOGIC", "Digital signal capture", PAGE_GPIO },
  { "I2C / SPI", "Bus capture workstation", PAGE_I2C_SPI },
  { "WIRELESS", "Wi-Fi / Bluetooth services", PAGE_WIRELESS },
  { "SENSORS", "Motion / light / audio", PAGE_SENSORS },
  { "WORKSPACE", "Captures / projects / notes", PAGE_WORKSPACE },
  { "SETTINGS", "Commander configuration", PAGE_SETTINGS }
};
static const uint8_t MENU_COUNT = sizeof(menuItems) / sizeof(menuItems[0]);

Page currentPage = PAGE_HOME;
uint8_t menuIndex = 0;
uint8_t settingsIndex = 0;
uint8_t workspaceIndex = 0;
uint8_t probeIndex = 0;
uint8_t gpioIndex = 0;
uint8_t busIndex = 0;
uint8_t wirelessIndex = 0;
uint8_t sensorIndex = 0;
uint8_t serialMenuIndex = 0;
bool serialLiveView = false;
uint8_t logScrollOffset = 0;

SerialOwner serialOwner = SERIAL_OWNER_CARDPUTER;
bool externalUartEnabled = false;
bool cardputerReady = false;
bool cardputerBruceRunning = false;
bool cardputerSdReady = false;
bool cardputerWifiReady = false;
bool cardputerBleReady = false;
int cardputerBattery = -1;

bool wioSdReady = false;
bool captureActive = false;
File captureFile;
File metaFile;
uint32_t captureBytes = 0;
uint32_t captureStarted = 0;
uint32_t lastLinkPing = 0;
uint32_t lastCardputerSeen = 0;
uint32_t cardputerStartAt = 0;
bool initialLinkTimeoutShown = false;
uint32_t lastNoticeScrollAt = 0;
uint16_t noticeScrollOffset = 0;
Page noticeSourcePage = PAGE_HOME;
String pageNotices[PAGE_COUNT];
uint32_t lastDrawMs = 0;
bool forceCleanPageRedraw = false;
bool notificationDirty = false;
bool statusDirty = false;
bool serialDataDirty = false;

char linkLine[160];  // protocol lines can reach ~123 bytes (L: + 120)
uint8_t linkPos = 0;
char usbLine[100];
uint8_t usbPos = 0;

String lastStatus = "STARTING";
String lastCaptureName = "";
String lastNotice = "Ready";
String serialLine = "";
// RX monitor history: RX_LOG_LINES complete lines kept in a ring buffer.
static const uint8_t RX_LOG_LINES = 60;
static const uint8_t RX_COLS = 52;          // characters per monitor row (font 1)
static const uint32_t RX_IDLE_FLUSH_MS = 300;  // a partial line is committed after this much quiet
String logLines[RX_LOG_LINES];
uint8_t logHead = 0;
uint8_t logCount = 0;
uint32_t rxBytesTotal = 0;     // bytes received since the external UART was opened
uint32_t rxBytesLastSec = 0;
uint32_t rxRateAt = 0;
uint16_t rxRate = 0;           // bytes per second, updated once a second
uint32_t rxLastDraw = 0;
uint32_t rxLastByteAt = 0;

bool showHelp = false;
bool screenDirty = true;
bool navigationOnlyDirty = false;
int8_t lastDrawnSelection = -1;
Page lastDrawnPage = PAGE_HOME;
uint8_t bookScroll = 0;  // First displayed line, zero-based.
static const uint8_t BOOK_VISIBLE_LINES = 24;  // body y=30..199 at 7px pitch
static const uint8_t BOOK_PAGE_STEP = 10;
static const uint8_t BOOK_TOTAL_LINES = 35;
Page bookReturnPage = PAGE_WORKSPACE;
bool configBookActive = false;
uint8_t textSizeLevel = 2;   // Three-step scale: 1 small, 2 standard, 3 large.
uint8_t screenRotation = 3;  // Current landscape orientation.

// ---- Partial redraw state (flicker fix) ----
// partialRedraw is true only while drawNavigationDelta() is running.
// lastSel/lastStart remember what is currently painted in the menu rows.
// lastFirstVisible/lastMenuIdx remember what is painted on the home carousel.
bool partialRedraw = false;
static int8_t lastSel = -1;
static int8_t lastStart = -1;
static int lastFirstVisible = -1;
static int lastMenuIdx = -1;

// Three-step text scale, preserving the former 1 / 3 / 5 choices.
// The largest option stays readable and avoids the oversized font setting.
uint8_t scaledFont(uint8_t originalFont) {
  if (textSizeLevel == 1) return 1;
  if (textSizeLevel == 2) return originalFont;
  return (originalFont <= 1) ? 2 : 4;
}

void drawText(const String &value, int x, int y, uint8_t font = 1) {
  tft.drawString(value, x, y, scaledFont(font));
}

void drawText(const char *value, int x, int y, uint8_t font = 1) {
  drawText(String(value), x, y, font);
}

void drawTextRight(const String &value, int x, int y, uint8_t font = 1) {
  tft.drawRightString(value, x, y, scaledFont(font));
}

void drawTextCenter(const String &value, int x, int y, uint8_t font = 1) {
  tft.drawCentreString(value, x, y, scaledFont(font));
}

void drawWrappedCenter(const String &value, int centerX, int y, uint8_t maxChars, uint8_t font = 1) {
  String line;
  String word;
  uint8_t lineNo = 0;
  for (size_t i = 0; i <= value.length(); i++) {
    char c = (i < value.length()) ? value[i] : ' ';
    if (c == ' ' || i == value.length()) {
      if (word.length()) {
        if (line.length() && line.length() + 1 + word.length() > maxChars) {
          drawTextCenter(line, centerX, y + lineNo * 13, font);
          lineNo++;
          line = word;
        } else {
          if (line.length()) line += ' ';
          line += word;
        }
        word = "";
      }
    } else {
      word += c;
    }
  }
  if (line.length() && lineNo < 2) drawTextCenter(line, centerX, y + lineNo * 13, font);
}

// ---------------------------- Utility -----------------------------------

String timestampTag() {
  // No RTC is assumed. millis-based IDs remain unique within this boot.
  char b[24];
  snprintf(b, sizeof(b), "SESSION_%lu", (unsigned long)millis());
  return String(b);
}

String safeName(const String &s) {
  String out;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-') out += c;
    else if (c == ' ') out += '_';
  }
  if (out.length() == 0) out = "CAPTURE";
  return out;
}

void addLogLine(const String &line) {
  logLines[logHead] = line;
  logHead = (logHead + 1) % RX_LOG_LINES;
  if (logCount < RX_LOG_LINES) logCount++;
}

const uint16_t C_MAROON = 0x7800;
static const int MENU_ROW_X = 12;
static const int MENU_ROW_Y = 68;
static const int MENU_ROW_STEP = 27;
static const int MENU_ROW_H = 22;
static const uint8_t MENU_VISIBLE_ROWS = 5;

const char *pageName(Page page) {
  switch (page) {
    case PAGE_HOME: return "MAIN MENU";
    case PAGE_CARDPUTER: return "CARDPUTER";
    case PAGE_PROBE: return "SWD PROBE";
    case PAGE_SERIAL: return "RX/TX WORKSPACE";
    case PAGE_GPIO: return "GPIO LOGIC";
    case PAGE_I2C_SPI: return "I2C/SPI WORKSPACE";
    case PAGE_WIRELESS: return "WIRELESS";
    case PAGE_SENSORS: return "SENSORS";
    case PAGE_WORKSPACE: return "WORKSPACE";
    case PAGE_SETTINGS: return "SETTINGS";
    case PAGE_BOOK: return "BOOK";
    default: return "COMMANDER";
  }
}

void setNotice(const String &s) {
  lastNotice = s;
  noticeSourcePage = currentPage;
  pageNotices[currentPage] = s;
  noticeScrollOffset = 0;
  lastNoticeScrollAt = millis();
  notificationDirty = true;
}

void setPageNotice(Page page, const String &s) {
  pageNotices[page] = s;
  noticeScrollOffset = 0;
  lastNoticeScrollAt = millis();
  notificationDirty = true;
}

bool statusIsVisibleOnCurrentPage() {
  return true;
}

void markStatusChanged() {
  statusDirty = true;
}

uint16_t cardputerDotColor() {
  if (cardputerReady) return C_TEXT;
  if (millis() - cardputerStartAt < LINK_TIMEOUT_MS) return C_AMBER;
  return C_MAROON;
}

uint16_t cardputerTitleColor() {
  if (cardputerReady) return C_GREEN;
  if (millis() - cardputerStartAt < LINK_TIMEOUT_MS) return C_AMBER;
  return C_TEXT;
}

// Header static part (COMMANDER, link dot/text, line) only repaints when its
// colors changed or something else painted over it. Title zone is cleared
// immediately before its text, so there is no blank header frame.
static bool headerStaticValid = false;
static uint16_t lastHdrDot = 0;
static uint16_t lastHdrLink = 0;

void drawHeader(const char *title, const char *rightText = nullptr) {
  (void)rightText;
  uint16_t dot = cardputerDotColor();
  uint16_t link = cardputerTitleColor();
  if (!headerStaticValid || dot != lastHdrDot || link != lastHdrLink) {
    tft.fillRect(0, 0, 320, 10, C_PANEL);
    tft.fillRect(0, 10, 320, 16, C_BG);

    // GLOBAL HEADER: identical on every ordinary page.
    tft.setTextColor(C_ACCENT, C_PANEL);
    drawText("COMMANDER", 2, 0, 2);
    tft.fillCircle(216, 8, 4, dot);
    tft.setTextColor(link, C_PANEL);
    drawTextRight("CARDPUTER LINK", 312, 4, 1);
    tft.drawFastHLine(3, 24, 307, C_ACCENT);
    headerStaticValid = true;
    lastHdrDot = dot;
    lastHdrLink = link;
  }

  // GLOBAL TITLE: original left-aligned title plus centered Wio SD status.
  tft.fillRect(0, 26, 320, 40, C_BG);
  tft.setTextColor(C_TEXT, C_BG);
  drawText(title, 8, 30, 2);

  if (!wioSdReady) {
    tft.setTextColor(C_AMBER, C_BG);
    drawTextCenter("--- SD CARD MISSING ---", 160, 52, 1);
  }
}

bool bookHasVisibleAction() {
  return false;
}

// Book view state: the read-only/edit status goes on the notification strip,
// the line range goes in the footer's right side.
String bookStatusNotice = "";
String bookRangeText = "";

String currentNotification() {
  if (currentPage == PAGE_BOOK) {
    if (bookStatusNotice.length()) return bookStatusNotice;
    return pageNotices[bookReturnPage];
  }
  if (currentPage != PAGE_HOME) return pageNotices[currentPage];

  // The main menu names affected pages only; notification details stay on
  // the page that generated them.
  String pages;
  for (uint8_t i = 1; i < PAGE_COUNT; i++) {
    if (!pageNotices[i].length()) continue;
    if (pages.length()) pages += "  /  ";
    pages += pageName((Page)i);
  }
  if (pageNotices[PAGE_HOME].length()) {
    if (pages.length()) pages += "  /  ";
    pages += "MAIN MENU";
  }
  return pages.length() ? "NOTICE: " + pages : "";
}

// Notification strip cache. The strip's frame (panel, amber line) is painted
// once; after that only the text changes, drawn opaque with the side remainders
// cleared, so the strip never blanks. barValid is reset by anything that paints
// over y=210..231 (book pages, full body wipes).
static bool barValid = false;
static String barLast;

void drawNotificationBar() {
  // GLOBAL amber notification strip immediately above the footer.
  String msg = currentNotification();
  String visible;
  const int maxChars = 48;
  if (msg.length() <= maxChars) {
    visible = msg;
  } else {
    uint16_t maxOffset = msg.length() - maxChars;
    if (noticeScrollOffset > maxOffset) noticeScrollOffset = 0;
    visible = msg.substring(noticeScrollOffset, noticeScrollOffset + maxChars);
  }

  if (!barValid) {
    // Clear the whole band the strip and footer share (y=200..230). Book
    // views and body wipes leave text here, so a partial clear is not enough.
    tft.fillRect(0, 200, 320, 31, C_BG);
    tft.drawFastHLine(8, 225, 304, C_AMBER);
    barLast = "";
    barValid = true;
  }
  if (visible == barLast) return;

  if (!visible.length()) {
    tft.fillRect(0, 210, 328, 15, C_BG);
    barLast = "";
    return;
  }

  tft.setTextColor(C_AMBER, C_BG);
  drawTextCenter(visible, 160, 215, 1);
  int w = tft.textWidth(visible, scaledFont(1));
  int left = 160 - w / 2;
  int right = left + w;
  if (left > 0) tft.fillRect(0, 210, left, 15, C_BG);
  if (right < 328) tft.fillRect(right, 210, 328 - right, 15, C_BG);
  barLast = visible;
}

// Footer control-hint cache: repainted only when the hint text changes, drawn
// opaque with the right-hand remainder cleared, so it never blanks.
static bool footerValid = false;
static String lastControlsStr;

void drawFooter(const char *hint = nullptr) {
  (void)hint;
  // GLOBAL footer stays fixed to the bottom edge. The notification strip owns
  // y=210..231; the footer starts at y=231.
  const char *controls = "A:left  B:select  C:right";
  if (currentPage == PAGE_BOOK) {
    controls = "A:previous  B:return  C:next";
  } else if (currentPage == PAGE_SERIAL && serialLiveView) {
    controls = "A:older  B:return  C:newer";
  } else if (currentPage == PAGE_CARDPUTER) {
    controls = "A:up  B:return  C:down";
  } else if (currentPage != PAGE_HOME) {
    controls = "A:up  B:select  C:down";
  }

  if (!footerValid) {
    tft.fillRect(0, 200, 320, 15, C_BG);
    lastControlsStr = "";
    footerValid = true;
    barValid = false;  // the fill above erased part of the strip
  }
  if (lastControlsStr != controls) {
    tft.setTextColor(C_MUTED, C_PANEL);
    tft.drawString(controls, 2, 232, 1);
    int cw = 2 + tft.textWidth(controls, 1);
    if (cw < 320) tft.fillRect(cw, 231, 320 - cw, 9, C_BG);
    lastControlsStr = controls;
  }

  if (currentPage == PAGE_BOOK) {
    // Books keep the notification strip; the line range sits in the footer's right side.
    tft.fillRect(200, 231, 120, 9, C_BG);
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawRightString(bookRangeText, 318, 232, 1);
  }
  drawNotificationBar();
}

// Page frame helpers. During a partial redraw (nav move only) the body wipe,
// header and footer are skipped because none of them changed.
void beginPage(const char *title, bool wipeBody = true) {
  if (partialRedraw) return;
  if (wipeBody) {
    barValid = false;  // the wipe reaches y=218, into the notification strip
    tft.fillRect(0, 34, 320, 184, C_BG);
  }
  drawHeader(title);
}

void endPage() {
  // A full page draw may have wiped or overwritten the notification strip and
  // footer (book views, explorer and settings bodies run down to y=209+ or
  // leave text in the band), so both caches are retired before repainting.
  // Partial navigation repaints never touch this band, so they skip it.
  if (!partialRedraw) {
    barValid = false;
    footerValid = false;
    lastControlsStr = "";
    drawFooter();
  }
}

void drawStatusDot(int x, int y, bool good, const char *label) {
  tft.fillCircle(x, y, 4, good ? C_GREEN : C_AMBER);
  tft.setTextColor(C_MUTED, C_BG);
  drawText(label, x + 9, y - 5, 1);
}

void drawPanel(int x, int y, int w, int h, uint16_t fill);

void drawMenuRows(const char **items, uint8_t count, uint8_t selected) {
  if (!count) return;

  // Every item, including the final "Back", is part of one scrolling list.
  // The window scrolls just far enough to keep the selection visible, so Back
  // only appears once the list has been scrolled to its end.
  uint8_t start = 0;
  if (selected >= MENU_VISIBLE_ROWS) start = selected - MENU_VISIBLE_ROWS + 1;

  // Full repaint unless this is a nav move and the visible window did not scroll.
  bool full = !partialRedraw || (int8_t)start != lastStart;

  for (uint8_t slot = 0; slot < MENU_VISIBLE_ROWS; slot++) {
    uint8_t idx = start + slot;
    if (!full && (int8_t)idx != (int8_t)selected && (int8_t)idx != lastSel) continue;
    int y = MENU_ROW_Y + slot * MENU_ROW_STEP;
    // Clear only this row's band (row + gap + margins) immediately before
    // painting it. Bands tile y=66..201, so the old page is replaced row by
    // row instead of being blanked first.
    if (full) tft.fillRect(0, y - 2, 320, MENU_ROW_STEP, C_BG);
    if (idx < count) {
      bool sel = idx == selected;
      uint16_t fill = sel ? 0x2145 : C_PANEL;
      drawPanel(MENU_ROW_X, y, 296, MENU_ROW_H, fill);
      tft.setTextColor(sel ? C_ACCENT : C_TEXT, fill);
      drawText(items[idx], 22, y + 4, 2);
    }
  }
  if (full) {
    int yEnd = MENU_ROW_Y - 2 + MENU_VISIBLE_ROWS * MENU_ROW_STEP;  // 201
    tft.fillRect(0, yEnd, 320, 210 - yEnd, C_BG);
  }
  lastStart = (int8_t)start;
  lastSel = (int8_t)selected;
}

void drawPanel(int x, int y, int w, int h, uint16_t fill = C_PANEL) {
  tft.fillRoundRect(x, y, w, h, 7, fill);
  tft.drawRoundRect(x, y, w, h, 7, C_PANEL2);
}

void drawKeyHints() {
  drawFooter();
}

void drawHomeNoticeMarker(int slot, int idx) {
  if (idx < 0 || idx >= MENU_COUNT) return;
  int x = 10 + slot * 103;
  bool hasNotice = pageNotices[menuItems[idx].page].length() > 0;
  tft.fillRect(x + 76, 78, 15, 17, pageNotices[menuItems[idx].page].length() ? (idx == menuIndex ? 0x2145 : C_PANEL) : (idx == menuIndex ? 0x2145 : C_PANEL));
  if (hasNotice) {
    tft.fillCircle(x + 80, 86, 4, C_AMBER);
    tft.setTextColor(C_AMBER, idx == menuIndex ? 0x2145 : C_PANEL);
    drawText("!", x + 78, 78, 1);
  }
}

void drawHomeCard(int slot, int idx) {
  if (idx < 0 || idx >= MENU_COUNT) return;
  int x = 10 + slot * 103;
  bool selected = idx == menuIndex;
  uint16_t fill = selected ? 0x2145 : C_PANEL;
  // The three-card carousel keeps its existing card typography and proportions.
  tft.fillRoundRect(x, 75, 96, 94, 8, fill);
  tft.drawRoundRect(x, 75, 96, 94, 8, selected ? C_ACCENT : C_PANEL2);
  tft.setTextColor(selected ? C_ACCENT : C_TEXT, fill);
  drawTextCenter(String(menuItems[idx].title), x + 48, 94, 2);
  tft.setTextColor(C_MUTED, fill);
  drawWrappedCenter(String(menuItems[idx].subtitle), x + 48, 124, 14, 1);
  if (selected) tft.fillTriangle(x + 42, 158, x + 54, 158, x + 48, 165, C_ACCENT);
  drawHomeNoticeMarker(slot, idx);
}

void drawHome() {
  beginPage("MAIN MENU", false);

  // Keep the selected card centered only while cards exist on both sides.
  // At either end, clamp the three-card window to the available menu range:
  // first card occupies the left slot; last card occupies the right slot.
  // This prevents empty placeholder spaces at the carousel edges.
  int firstVisible = (int)menuIndex - 1;
  if (firstVisible < 0) firstVisible = 0;
  const int maxFirstVisible = (int)MENU_COUNT - 3;
  if (firstVisible > maxFirstVisible) firstVisible = maxFirstVisible;

  // Partial: if the window did not shift, repaint only the old and new selected cards.
  bool full = !partialRedraw || firstVisible != lastFirstVisible;

  for (int slot = 0; slot < 3; slot++) {
    int idx = firstVisible + slot;
    if (!full && idx != (int)menuIndex && idx != lastMenuIdx) continue;
    if (full) {
      // Clear this card's column (x ranges tile 0..320) just before painting it.
      int cx = (slot == 0) ? 0 : (slot == 1 ? 113 : 216);
      int cw = (slot == 0) ? 113 : (slot == 1 ? 103 : 104);
      tft.fillRect(cx, 60, cw, 150, C_BG);
    }
    drawHomeCard(slot, idx);
  }
  lastFirstVisible = firstVisible;
  lastMenuIdx = (int)menuIndex;
  endPage();
}

void drawCardputerPage() {
  barValid = false;  // body wipe reaches into the notification strip
  tft.fillRect(0, 34, 320, 184, C_BG);
  drawHeader("CARDPUTER COMPANION");
  // The global header owns all Cardputer link status. This page keeps only
  // the companion service and Bruce information panels.
  drawPanel(10, 76, 145, 105);
  drawPanel(165, 76, 145, 105);
  tft.setTextColor(C_MUTED, C_PANEL);
  drawText("CARDPUTER SERVICES", 18, 85, 1);
  drawText("BRUCE STATUS", 174, 85, 1);
  tft.setTextColor(C_TEXT, C_PANEL);
  drawText(cardputerWifiReady ? "Wi-Fi: READY" : "Wi-Fi: --", 18, 108, 1);
  drawText(cardputerBleReady ? "BLE: READY" : "BLE: --", 18, 128, 1);
  drawText(cardputerSdReady ? "SD: READY" : "SD: --", 18, 148, 1);
  drawText(cardputerBruceRunning ? "RUNNING" : "NOT REPORTED", 174, 111, 1);
  tft.setTextColor(C_MUTED, C_PANEL);
  String batt = cardputerBattery >= 0 ? String(cardputerBattery) + "%" : "Battery: not reported";
  drawText(batt, 174, 137, 1);
  drawFooter("Cardputer monitoring / flashing remains independent");
}

void drawProbePage() {
  beginPage("SWD PROBE WORKSTATION", false);
  const char *items[] = { "Identify target", "Acquire firmware", "Capture SWD traffic", "Project information", "Back" };
  drawMenuRows(items, 5, probeIndex);
  endPage();
}

static void drawRxLiveBody();

void drawSerialPage() {
  beginPage(serialLiveView ? "UART LIVE READOUT" : "RX/TX WORKSPACE", serialLiveView);
  if (!serialLiveView) {
    const char *items[] = {
      serialOwner == SERIAL_OWNER_CARDPUTER ? "Switch to external UART" : "Return to Cardputer link",
      "Start / stop raw capture",
      "Open live readout",
      "Back"
    };
    drawMenuRows(items, 4, serialMenuIndex);
    endPage();
    return;
  }
  drawRxLiveBody();
  endPage();
}

// RX live monitor body (y=66..199). Each row is cleared just before it is drawn,
// so updates do not blank the whole page. Newest line is at the bottom; a line
// still being received shows at the bottom in accent colour.
static const uint8_t RX_ROW_Y = 84;
static const uint8_t RX_ROW_PITCH = 10;
static const uint8_t RX_ROWS = 11;   // y=84..193

static void drawRxLiveBody() {
  tft.fillRect(0, 66, 320, 16, C_BG);
  tft.setTextColor(C_TEXT, C_BG);
  tft.drawString("115200 8N1  " + String(rxBytesTotal) + " bytes  " + String(rxRate) + " B/s", 8, 70, 1);
  if (logScrollOffset > 0) {
    tft.setTextColor(C_AMBER, C_BG);
    tft.drawRightString("PAUSED - C: newest", 312, 70, 1);
  } else {
    tft.setTextColor(C_GREEN, C_BG);
    tft.drawRightString("LIVE", 312, 70, 1);
  }

  bool partial = serialLine.length() > 0;
  int total = logCount + (partial ? 1 : 0);
  int bottom = total - 1 - (int)logScrollOffset;
  for (uint8_t row = 0; row < RX_ROWS; row++) {
    int y = RX_ROW_Y + row * RX_ROW_PITCH;
    tft.fillRect(0, y, 320, RX_ROW_PITCH, C_BG);
    int idx = bottom - (RX_ROWS - 1 - row);
    if (idx < 0 || idx >= total) continue;
    bool isPartial = partial && idx == logCount;
    String line = isPartial ? serialLine
                            : logLines[(logHead + RX_LOG_LINES - logCount + idx) % RX_LOG_LINES];
    if (line.length() > RX_COLS) line = line.substring(0, RX_COLS);
    tft.setTextColor(isPartial ? C_ACCENT : C_TEXT, C_BG);
    tft.drawString(line, 8, y + 1, 1);
  }
}

void drawSimpleListPage(const char *title, const char **items, uint8_t count, uint8_t selected, const char *warning) {
  (void)warning;
  beginPage(title, false);
  drawMenuRows(items, count, selected);
  endPage();
}

void drawWorkspacePage() {
  const char *items[] = { "Capture library", "Firmware projects", "Notes / clipboard", "Storage status", "FOO README.TXT practice", "Back" };
  beginPage("WORKSPACE", false);
  drawMenuRows(items, 6, workspaceIndex);
  endPage();
}

// One book line: text is drawn with an opaque background, then the rest of the
// 7px line band is cleared to the right of the text. No blank frame.
void drawBookLine(const char *t, int y, uint16_t fg) {
  int w = 0;
  if (t[0]) {
    tft.setTextColor(fg, C_BG);
    tft.drawString(t, 8, y, 1);
    w = tft.textWidth(t, 1);
  }
  int x0 = 8 + w;
  if (x0 < 320) tft.fillRect(x0, y, 320 - x0, 7, C_BG);
}

// Book header: the file name replaces the COMMANDER word in the top band.
// Link status and the accent rule stay where they are on every page.
void drawBookHeader(const char *name) {
  String shown = String(name);
  if (shown.length() > 20) shown = shown.substring(shown.length() - 20);
  tft.fillRect(0, 0, 320, 24, C_PANEL);
  tft.setTextColor(C_TEXT, C_PANEL);
  drawText(shown, 2, 0, 2);
  tft.fillCircle(216, 8, 4, cardputerDotColor());
  tft.setTextColor(cardputerTitleColor(), C_PANEL);
  drawTextRight("CARDPUTER LINK", 312, 4, 1);
  tft.drawFastHLine(3, 24, 307, C_ACCENT);
  headerStaticValid = false;  // normal header must repaint when the book closes
}

void drawBookPage() {
  if (moduleDrawBookPage()) return;
  // Built-in practice books: same header, body band, notice strip and footer
  // as every other page. Only the header title changes (to the file name).
  bool entry = !partialRedraw;
  if (entry) drawBookHeader(configBookActive ? "config.d" : "FOO README.TXT");
  tft.fillRect(0, 26, 320, 174, C_BG);

  static const char *const cfgLines[BOOK_TOTAL_LINES] = {
    "# COMMANDER GUI CONFIGURATION", "# Loaded at startup when implemented",
    "display:", "  rotation: 3", "  text_size: 2", "  brightness: default",
    "navigation:", "  menu_scroll: one_row", "  menu_loop: true", "  home_loop: false",
    "storage:", "  status: detected_at_startup", "  notes: SD dependent",
    "books:", "  read_only: external_editor", "  line_step: 10", "  visible_lines: 25",
    "footer:", "  notifications: hidden_in_books", "  navigation: enabled",
    "# Remaining configuration entries", "# are reserved for later GUI settings.",
    "# This file is currently read-only.", "# Editing is not enabled in this build.",
    "# Use an external computer to modify it.", "# Commander loads supported values",
    "# from config.d during startup.", "# Unsupported values are not applied.",
    "# Keep a backup before external edits.", "# End of configuration preview.",
    "", "", "", "", ""
  };
  static const char *const readmeLines[BOOK_TOTAL_LINES] = {
    "COMMANDER NAVIGATION TEST", "This is a built-in practice book.",
    "No SD card is required to read it.", "", "A moves to previous content.",
    "C moves to next content.", "B returns when no action is visible.", "",
    "A + C together jumps to MAIN MENU.", "This rule applies to every book view.",
    "", "Books are content, not menus.", "They do not use submenu selection.",
    "Read-only content cannot be edited here.", "Use an external computer for changes.",
    "The footer shows the visible line range.", "Page movement advances ten lines.",
    "The reading window retains context.", "", "Commander keeps the original content.",
    "No source file is overwritten here.", "", "End of the navigation practice text.",
    "", "Additional reserved reading lines.", "", "", "", "", "", "", "", "", "", ""
  };
  const char *const *lines = configBookActive ? cfgLines : readmeLines;

  for (uint8_t i = 0; i < BOOK_VISIBLE_LINES; i++) {
    uint8_t lineIndex = bookScroll + i;
    const char *t = (lineIndex < BOOK_TOTAL_LINES) ? lines[lineIndex] : "";
    drawBookLine(t, 30 + i * 7, lineIndex == 0 ? C_ACCENT : C_TEXT);
  }

  int firstLine = bookScroll + 1;
  int lastLine = firstLine + BOOK_VISIBLE_LINES - 1;
  if (lastLine > BOOK_TOTAL_LINES) lastLine = BOOK_TOTAL_LINES;
  bookRangeText = String(firstLine) + "-" + String(lastLine);
  bookStatusNotice = configBookActive ? "READ ONLY - Cardputer enables editing"
                                      : "READ ONLY - built-in practice text";
  drawFooter();
}

void drawGpioPage() {
  const char *items[] = { "Digital edge capture", "Pulse timing", "Input voltage check", "Capture settings", "Back" };
  drawSimpleListPage("GPIO LOGIC CAPTURE", items, 5, gpioIndex,
                     "Requires safe pin selection and capture timing implementation.");
}

void drawBusPage() {
  const char *items[] = { "I2C monitor", "SPI monitor", "Raw bus capture", "Decoder status", "Back" };
  drawSimpleListPage("I2C / SPI WORKSPACE", items, 5, busIndex,
                     "Requires dedicated pin mapping and bus-capture implementation.");
}

void drawWirelessPage() {
  const char *items[] = { "Wi-Fi discovery", "Wi-Fi capture services", "Bluetooth LE discovery", "Bluetooth capture services", "Back" };
  drawSimpleListPage("WIRELESS WORKSPACE", items, 5, wirelessIndex,
                     "Uses Cardputer companion services; no packet capture is assumed.");
}

void drawSensorsPage() {
  const char *items[] = { "Accelerometer", "Light sensor", "Microphone", "Analog voltage", "Back" };
  drawSimpleListPage("SENSORS / ENVIRONMENT", items, 5, sensorIndex,
                     "Sensor readings need per-device drivers and calibration.");
}

void drawSettingsPage() {
  commanderDrawSettingsMenu();
}

void drawPage() {
  if (!moduleDrawPage((uint8_t)currentPage)) {
    switch (currentPage) {
      case PAGE_HOME: drawHome(); break;
      case PAGE_CARDPUTER: drawCardputerPage(); break;
      case PAGE_PROBE: drawProbePage(); break;
      case PAGE_SERIAL: drawSerialPage(); break;
      case PAGE_GPIO: drawGpioPage(); break;
      case PAGE_I2C_SPI: drawBusPage(); break;
      case PAGE_WIRELESS: drawWirelessPage(); break;
      case PAGE_SENSORS: drawSensorsPage(); break;
      case PAGE_WORKSPACE: drawWorkspacePage(); break;
      case PAGE_SETTINGS: drawSettingsPage(); break;
      case PAGE_BOOK: drawBookPage(); break;
      default:
        currentPage = PAGE_HOME;
        drawHome();
        break;
    }
  }
  screenDirty = false;
}

int currentSelectionIndex() {
  switch (currentPage) {
    case PAGE_HOME: return menuIndex;
    case PAGE_PROBE: return probeIndex;
    case PAGE_SERIAL: return serialLiveView ? logScrollOffset : serialMenuIndex;
    case PAGE_GPIO: return gpioIndex;
    case PAGE_I2C_SPI: return busIndex;
    case PAGE_WIRELESS: return wirelessIndex;
    case PAGE_SENSORS: return sensorIndex;
    case PAGE_WORKSPACE: return workspaceIndex;
    case PAGE_SETTINGS: return settingsIndex;
    default: return -1;
  }
}

void drawNavigationDelta() {
  // Nav moves repaint only what changed. Book page-turns repaint the text
  // lines and the line-range only. Serial live view keeps the full path.
  bool partialOk = !(currentPage == PAGE_SERIAL && serialLiveView);
  partialRedraw = partialOk;
  drawPage();
  partialRedraw = false;
  lastDrawnSelection = currentSelectionIndex();
  navigationOnlyDirty = false;
}

// ---------------------------- Storage ----------------------------------

bool ensureWioStorage() {
  if (wioSdReady) return true;
  bool wasReady = wioSdReady;
  wioSdReady = SD.begin(SDCARD_SS_PIN);
  if (wioSdReady != wasReady) statusDirty = true;
  return wioSdReady;
}

String createCapturePath(const char *extension) {
  String name = "/CMD_" + timestampTag() + extension;
  return name;
}

bool startUartCapture() {
  if (!ensureWioStorage()) {
    setNotice("No Wio SD card; capture not started");
    return false;
  }
  if (captureActive) return true;

  lastCaptureName = createCapturePath(".raw");
  captureFile = SD.open(lastCaptureName.c_str(), FILE_WRITE);
  if (!captureFile) {
    setNotice("Could not create capture file");
    return false;
  }

  String metaName = createCapturePath(".meta");
  metaFile = SD.open(metaName.c_str(), FILE_WRITE);
  if (metaFile) {
    metaFile.println("COMMANDER_CAPTURE=1");
    metaFile.println("INTERFACE=UART");
    metaFile.println("OWNER=EXTERNAL");
    metaFile.println("BAUD=115200");
    metaFile.println("FORMAT=RAW_BYTES");
    metaFile.println("NOTE=Capture is raw UART RX bytes; timestamps are not embedded per byte.");
    metaFile.close();
  }

  captureBytes = 0;
  captureStarted = millis();
  captureActive = true;
  setNotice("UART capture started");
  return true;
}

void stopUartCapture() {
  if (captureActive) {
    captureFile.flush();
    captureFile.close();
    captureActive = false;
    setNotice("Capture saved: " + lastCaptureName);
  }
}

void writeCaptureByte(uint8_t b) {
  if (!captureActive) return;
  if (captureFile) {
    captureFile.write(b);
    captureBytes++;
    if ((captureBytes & 0xFF) == 0) captureFile.flush();
  }
}

// ---------------------------- UART link --------------------------------

void processLinkLine(const String &line) {
  if (moduleLinkLine(line)) return;  // module handled it
  if (line == "CARDPUTER:READY") {
    bool changed = !cardputerReady;
    cardputerReady = true;
    lastCardputerSeen = millis();
    if (changed) {
      setPageNotice(PAGE_CARDPUTER, "Cardputer companion connected");
      markStatusChanged();
    }
  } else if (line == "STATUS:WIFI:READY") {
    bool changed = !cardputerWifiReady;
    cardputerWifiReady = true;
    lastCardputerSeen = millis();
    if (changed) markStatusChanged();
  } else if (line == "STATUS:BLE:READY") {
    bool changed = !cardputerBleReady;
    cardputerBleReady = true;
    lastCardputerSeen = millis();
    if (changed) markStatusChanged();
  } else if (line == "STATUS:SD:READY") {
    bool changed = !cardputerSdReady;
    cardputerSdReady = true;
    lastCardputerSeen = millis();
    if (changed) markStatusChanged();
  } else if (line.startsWith("STATUS:BATTERY:")) {
    int nextBattery = line.substring(15).toInt();
    bool changed = nextBattery != cardputerBattery;
    cardputerBattery = nextBattery;
    lastCardputerSeen = millis();
    if (changed) markStatusChanged();
  } else if (line == "STATUS:BRUCE:RUNNING") {
    bool changed = !cardputerBruceRunning;
    cardputerBruceRunning = true;
    lastCardputerSeen = millis();
    if (changed) markStatusChanged();
  } else if (line == "STATUS:BRUCE:IDLE") {
    bool changed = cardputerBruceRunning;
    cardputerBruceRunning = false;
    lastCardputerSeen = millis();
    if (changed) markStatusChanged();
  } else if (line.startsWith("KEY:")) {
    String key = line.substring(4);
    if (key == "LEFT") navigate(-1);
    else if (key == "RIGHT") navigate(1);
    else if (key == "SELECT") selectCurrent();
    else if (key == "BACK") goBack();
    lastCardputerSeen = millis();
  } else if (line.startsWith("DATA:")) {
    String data = line.substring(5);
    addLogLine(data);
    if (currentPage == PAGE_SERIAL && serialLiveView) serialDataDirty = true;
    lastCardputerSeen = millis();
  } else if (line.startsWith("NOTICE:")) {
    setNotice(line.substring(7));
    lastCardputerSeen = millis();
  } else if (line.startsWith("ERROR:")) {
    // A functional fault can coexist with a healthy physical link. Keep the
    // link indicator green/white and surface the fault in the notification bar.
    setPageNotice(PAGE_CARDPUTER, "LINK ERROR: " + line.substring(6));
    lastCardputerSeen = millis();
  }
}

void pollLink() {
  if (serialOwner != SERIAL_OWNER_CARDPUTER) return;
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    if (c == '\n' || c == '\r') {
      if (linkPos) {
        linkLine[linkPos] = 0;
        processLinkLine(String(linkLine));
        linkPos = 0;
      }
    } else if (linkPos < sizeof(linkLine) - 1) {
      linkLine[linkPos++] = c;
    } else {
      linkPos = 0;
    }
  }

  if (!moduleLinkTxOwned() && millis() - lastLinkPing >= LINK_PING_MS) {
    Serial1.println("CMD:HELLO");
    lastLinkPing = millis();
  }
  if (cardputerReady && millis() - lastCardputerSeen > LINK_TIMEOUT_MS) {
    cardputerReady = false;
    cardputerWifiReady = false;
    cardputerBleReady = false;
    cardputerSdReady = false;
    cardputerBattery = -1;
    cardputerBruceRunning = false;
    setPageNotice(PAGE_CARDPUTER, "Cardputer companion heartbeat lost");
    markStatusChanged();
  }
}

void enterExternalUart() {
  if (captureActive) stopUartCapture();
  serialOwner = SERIAL_OWNER_EXTERNAL;
  externalUartEnabled = true;
  rxBytesTotal = 0;
  rxBytesLastSec = 0;
  rxRate = 0;
  rxRateAt = millis();
  Serial1.end();
  Serial1.begin(EXTERNAL_UART_BAUD);
  addLogLine("External UART enabled at 115200");
  setNotice("Cardputer link paused; external UART active");
  if (currentPage == PAGE_SERIAL) screenDirty = true;
}

void returnCardputerUart() {
  if (captureActive) stopUartCapture();
  Serial1.end();
  serialOwner = SERIAL_OWNER_CARDPUTER;
  externalUartEnabled = false;
  Serial1.begin(LINK_BAUD);
  cardputerReady = false;
  lastCardputerSeen = millis();
  cardputerStartAt = millis();
  initialLinkTimeoutShown = false;
  lastLinkPing = 0;
  setNotice("Cardputer link reinitializing");
  if (currentPage == PAGE_SERIAL || currentPage == PAGE_CARDPUTER || currentPage == PAGE_WIRELESS || currentPage == PAGE_WORKSPACE) screenDirty = true;
}

void pollExternalUart() {
  if (serialOwner != SERIAL_OWNER_EXTERNAL) return;
  bool gotBytes = false;
  while (Serial1.available()) {
    uint8_t b = (uint8_t)Serial1.read();
    gotBytes = true;
    rxBytesTotal++;
    rxLastByteAt = millis();
    writeCaptureByte(b);
    if (b == '\n' || b == '\r') {
      if (serialLine.length()) {
        addLogLine(serialLine);
        serialLine = "";
      }
    } else {
      // Printable bytes as-is, others as <XX>. A full row is committed as soon as
      // it fills, so a line with no line ending keeps moving instead of freezing.
      char piece[6];
      uint8_t plen;
      if (b >= 32 && b <= 126) {
        piece[0] = (char)b;
        plen = 1;
      } else {
        snprintf(piece, sizeof(piece), "<%02X>", b);
        plen = 4;
      }
      if (serialLine.length() + plen > RX_COLS) {
        addLogLine(serialLine);
        serialLine = "";
      }
      for (uint8_t i = 0; i < plen; i++) serialLine += piece[i];
      if (serialLine.length() >= RX_COLS) {
        addLogLine(serialLine);
        serialLine = "";
      }
    }
  }

  bool live = currentPage == PAGE_SERIAL && serialLiveView;
  if (serialLine.length() && (uint32_t)(millis() - rxLastByteAt) >= RX_IDLE_FLUSH_MS) {
    addLogLine(serialLine);   // quiet line: commit what has arrived
    serialLine = "";
    if (live) serialDataDirty = true;
  }
  if (gotBytes && live) serialDataDirty = true;

  uint32_t now = millis();
  if ((uint32_t)(now - rxRateAt) >= 1000) {
    rxRate = (uint16_t)(rxBytesTotal - rxBytesLastSec);
    rxBytesLastSec = rxBytesTotal;
    rxRateAt = now;
    if (live) serialDataDirty = true;   // refresh the status line
  }
}

// ---------------------------- Navigation -------------------------------

void navigate(int direction) {
  if (moduleNavigate((uint8_t)currentPage, direction)) {
    // Module handled it. It may repaint only what changed when partialRedraw
    // is true, or repaint everything.
    screenDirty = true;
    navigationOnlyDirty = true;
    return;
  }
  if (currentPage == PAGE_HOME) {
    int next = (int)menuIndex + direction;
    if (next < 0) next = 0;  // Main carousel does not wrap.
    if (next >= MENU_COUNT) next = MENU_COUNT - 1;
    menuIndex = next;
  } else if (currentPage == PAGE_BOOK) {
    // Read-only text books advance ten lines while retaining a 25-line window.
    const uint8_t maxScroll = BOOK_TOTAL_LINES > BOOK_VISIBLE_LINES
                                ? BOOK_TOTAL_LINES - BOOK_VISIBLE_LINES
                                : 0;
    if (direction < 0) {
      if (bookScroll >= BOOK_PAGE_STEP) bookScroll -= BOOK_PAGE_STEP;
      else bookScroll = 0;
    } else if (bookScroll < maxScroll) {
      uint8_t next = bookScroll + BOOK_PAGE_STEP;
      bookScroll = next > maxScroll ? maxScroll : next;
    }
  } else if (currentPage == PAGE_SERIAL) {
    if (serialLiveView) {
      if (direction < 0) {
        if (logScrollOffset < (logCount > 0 ? logCount - 1 : 0)) logScrollOffset++;
      } else if (logScrollOffset > 0) logScrollOffset--;
    } else serialMenuIndex = (serialMenuIndex + (direction > 0 ? 1 : 3)) % 4;
  } else if (currentPage == PAGE_PROBE) probeIndex = (probeIndex + (direction > 0 ? 1 : 4)) % 5;
  else if (currentPage == PAGE_SETTINGS) settingsIndex = (settingsIndex + (direction > 0 ? 1 : 6)) % 7;
  else if (currentPage == PAGE_WORKSPACE) workspaceIndex = (workspaceIndex + (direction > 0 ? 1 : 5)) % 6;
  else if (currentPage == PAGE_GPIO) gpioIndex = (gpioIndex + (direction > 0 ? 1 : 4)) % 5;
  else if (currentPage == PAGE_I2C_SPI) busIndex = (busIndex + (direction > 0 ? 1 : 4)) % 5;
  else if (currentPage == PAGE_WIRELESS) wirelessIndex = (wirelessIndex + (direction > 0 ? 1 : 4)) % 5;
  else if (currentPage == PAGE_SENSORS) sensorIndex = (sensorIndex + (direction > 0 ? 1 : 4)) % 5;
  screenDirty = true;
  navigationOnlyDirty = true;
}

void goBack() {
  if (currentPage == PAGE_HOME) return;
  if (currentPage == PAGE_BOOK) {
    if (moduleBookBeforeBack()) return;
    currentPage = bookReturnPage;
    configBookActive = false;
    screenDirty = true;
    navigationOnlyDirty = false;
    return;
  }
  if (currentPage == PAGE_SERIAL && serialOwner == SERIAL_OWNER_EXTERNAL) {
    stopUartCapture();
    returnCardputerUart();
  }
  currentPage = PAGE_HOME;
  screenDirty = true;
}

//
//#############################################
//

// True when the current page is a list page and the selected row is not Back.
// Only those selections are offered to the module hook; Back stays in the GUI.
static bool selectionHookEligible() {
  switch (currentPage) {
    case PAGE_PROBE: return probeIndex != 4;
    case PAGE_SERIAL: return !serialLiveView && serialMenuIndex != 3;
    case PAGE_GPIO: return gpioIndex != 4;
    case PAGE_I2C_SPI: return busIndex != 4;
    case PAGE_WIRELESS: return wirelessIndex != 4;
    case PAGE_SENSORS: return sensorIndex != 4;
    case PAGE_WORKSPACE: return workspaceIndex != 5;
    case PAGE_SETTINGS: return settingsIndex != 6 || commanderSettingsSubpageActive();
    default: return false;
  }
}

void selectCurrent() {
  Page pageBefore = currentPage;
  bool liveBefore = serialLiveView;
  if (selectionHookEligible() && moduleSelect((uint8_t)currentPage, (uint8_t)currentSelectionIndex())) return;
  if (currentPage == PAGE_BOOK) {
    if (bookHasVisibleAction()) {
      setNotice("No selectable action is defined in this README");
    } else {
      goBack();
    }
  } else if (currentPage == PAGE_HOME) {
    currentPage = menuItems[menuIndex].page;
  } else if (currentPage == PAGE_SERIAL) {
    if (serialLiveView) {
      serialLiveView = false;
    } else if (serialMenuIndex == 0) {
      if (serialOwner == SERIAL_OWNER_CARDPUTER) enterExternalUart();
      else returnCardputerUart();
    } else if (serialMenuIndex == 1) {
      if (serialOwner == SERIAL_OWNER_EXTERNAL) {
        if (captureActive) stopUartCapture();
        else startUartCapture();
      } else {
        setNotice("External UART must be selected before capture");
      }
    } else if (serialMenuIndex == 2) {
      serialLiveView = true;
      logScrollOffset = 0;
    } else {
      goBack();
    }
  } else if (currentPage == PAGE_SETTINGS) {
    if (settingsIndex == 6) {
      goBack();
      return;
    } else if (settingsIndex == 4) {
      configBookActive = true;
      bookScroll = 0;
      bookReturnPage = PAGE_SETTINGS;
      currentPage = PAGE_BOOK;
      screenDirty = true;
      return;
    } else if (settingsIndex == 0) setNotice("UART baud is currently fixed at 115200");
    else if (settingsIndex == 1) {
      textSizeLevel++;
      if (textSizeLevel > 3) textSizeLevel = 1;
      setNotice("Text size set to " + String(textSizeLevel) + " / 3");
      // Clear every previous glyph before repainting at the new size.
      headerStaticValid = false;
      forceCleanPageRedraw = true;
      screenDirty = true;
      navigationOnlyDirty = false;
    } else if (settingsIndex == 2) setNotice("Brightness control awaits verified Wio backlight pin support");
    else if (settingsIndex == 3) setNotice(wioSdReady ? "Wio SD mounted" : "Wio SD not detected");
  } else if (currentPage == PAGE_PROBE) {
    if (probeIndex == 4) {
      goBack();
      return;
    }
    if (probeIndex == 0) setNotice("SWD identify is waiting for probe hardware");
    if (probeIndex == 1) setNotice("Firmware acquisition is not yet implemented");
    if (probeIndex == 2) setNotice("Raw SWD capture needs a suitable capture interface");
    if (probeIndex == 3) setNotice("Project metadata is created when capture storage is implemented");
  } else if (currentPage == PAGE_WORKSPACE) {
    if (workspaceIndex == 5) {
      goBack();
      return;
    }
    if (workspaceIndex == 4) {
      bookScroll = 0;
      configBookActive = false;
      bookReturnPage = PAGE_WORKSPACE;
      currentPage = PAGE_BOOK;
    } else if (workspaceIndex == 0) setNotice(wioSdReady ? "Capture files are on Wio SD" : "No Wio SD card");
    if (workspaceIndex == 1) setNotice("Project folder/manifest engine is a next integration stage");
    if (workspaceIndex == 2) setNotice("Notes editor awaits Cardputer companion keyboard/storage service");
    if (workspaceIndex == 3) setNotice(wioSdReady ? "Wio SD ready" : "Wio SD unavailable");
  } else if (currentPage == PAGE_GPIO) {
    if (gpioIndex == 4) {
      goBack();
      return;
    }
    setNotice("GPIO capture requires pin assignment and safe input setup");
  } else if (currentPage == PAGE_I2C_SPI) {
    if (busIndex == 4) {
      goBack();
      return;
    }
    setNotice("Bus capture requires verified pin mapping and capture engine");
  } else if (currentPage == PAGE_WIRELESS) {
    if (wirelessIndex == 4) {
      goBack();
      return;
    }
    setNotice(cardputerReady ? "Wireless service status comes from Cardputer companion" : "Cardputer companion not connected");
  } else if (currentPage == PAGE_SENSORS) {
    if (sensorIndex == 4) {
      goBack();
      return;
    }
    setNotice("Sensor drivers will be enabled in a hardware-specific pass");
  } else if (currentPage == PAGE_CARDPUTER) {
    goBack();
    return;
  }
  // Notice-only selects change just the amber strip (notificationDirty paints
  // it). Repaint the page only if the page or the live view actually changed;
  // paths that need a repaint in place (text size, UART owner) set it themselves.
  if (currentPage != pageBefore || serialLiveView != liveBefore) screenDirty = true;
}

// ---------------------------- Button input -----------------------------

bool pressed(uint8_t pin) {
  return digitalRead(pin) == LOW;
}

// Debounced edge detection: a held button produces one action, not a repeat.
// A/C presses are held briefly to distinguish a deliberate chord from two
// separate navigation presses. The chord is consumed as one main-menu action.
static const uint16_t BUTTON_DEBOUNCE_MS = 32;
static const uint16_t CHORD_WINDOW_MS = 105;

struct DebouncedButton {
  bool raw = false;
  bool stable = false;
  uint32_t rawChangedAt = 0;
  bool pressEvent = false;
  bool releaseEvent = false;
};

DebouncedButton buttonAState, buttonBState, buttonCState;
uint32_t pendingATime = 0;
uint32_t pendingCTime = 0;
bool pendingA = false;
bool pendingC = false;
bool chordConsumed = false;

void updateButton(
  bool &raw, bool &stable, uint32_t &rawChangedAt,
  bool &pressEvent, bool &releaseEvent,
  bool rawNow, uint32_t now) {
  pressEvent = false;
  releaseEvent = false;
  if (rawNow != raw) {
    raw = rawNow;
    rawChangedAt = now;
  }
  if (raw != stable && (uint32_t)(now - rawChangedAt) >= BUTTON_DEBOUNCE_MS) {
    stable = raw;
    if (stable) pressEvent = true;
    else releaseEvent = true;
  }
}

void shortcutToHome() {
  if (currentPage == PAGE_SERIAL && serialOwner == SERIAL_OWNER_EXTERNAL) {
    stopUartCapture();
    returnCardputerUart();
  }
  currentPage = PAGE_HOME;
  serialLiveView = false;
  screenDirty = true;
  navigationOnlyDirty = false;
  forceCleanPageRedraw = false;
}

void performAAction() {
  navigate(-1);
}

void performCAction() {
  navigate(1);
}

void pollButtons() {
  uint32_t now = millis();

  updateButton(buttonAState.raw, buttonAState.stable, buttonAState.rawChangedAt,
               buttonAState.pressEvent, buttonAState.releaseEvent,
               pressed(COMMANDER_BUTTON_LEFT_PIN), now);
  updateButton(buttonBState.raw, buttonBState.stable, buttonBState.rawChangedAt,
               buttonBState.pressEvent, buttonBState.releaseEvent,
               pressed(COMMANDER_BUTTON_MIDDLE_PIN), now);
  updateButton(buttonCState.raw, buttonCState.stable, buttonCState.rawChangedAt,
               buttonCState.pressEvent, buttonCState.releaseEvent,
               pressed(COMMANDER_BUTTON_RIGHT_PIN), now);

  if (buttonAState.pressEvent) {
    pendingA = true;
    pendingATime = now;
  }
  if (buttonCState.pressEvent) {
    pendingC = true;
    pendingCTime = now;
  }

  // A and C must overlap and begin within the chord window.
  if (!chordConsumed && buttonAState.stable && buttonCState.stable && pendingA && pendingC) {
    uint32_t delta = (pendingATime > pendingCTime)
                       ? pendingATime - pendingCTime
                       : pendingCTime - pendingATime;
    if (delta <= CHORD_WINDOW_MS) {
      pendingA = false;
      pendingC = false;
      chordConsumed = true;
      shortcutToHome();
    }
  }

  // If the other direction did not arrive in time, treat the press normally.
  if (pendingA && (uint32_t)(now - pendingATime) >= CHORD_WINDOW_MS) {
    pendingA = false;
    if (!chordConsumed) performAAction();
  }
  if (pendingC && (uint32_t)(now - pendingCTime) >= CHORD_WINDOW_MS) {
    pendingC = false;
    if (!chordConsumed) performCAction();
  }

  // B is independent: one select/return action per debounced press.
  if (buttonBState.pressEvent) {
    if (currentPage == PAGE_BOOK) {
      if (bookHasVisibleAction()) selectCurrent();
      else goBack();
    } else if (currentPage == PAGE_SERIAL && serialLiveView) {
      serialLiveView = false;
      screenDirty = true;
      navigationOnlyDirty = false;
    } else if (currentPage == PAGE_CARDPUTER) {
      goBack();
    } else {
      selectCurrent();
    }
  }

  // A new chord is possible only after both directional buttons are released.
  if (!buttonAState.stable && !buttonCState.stable) {
    if (buttonAState.releaseEvent || buttonCState.releaseEvent) {
      chordConsumed = false;
    }
  }
}

// Optional USB serial commands for bench testing:
//   status
//   capture-start (only in external UART mode)
//   capture-stop
//   external-uart
//   cardputer-uart
void pollUsbConsole() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      usbLine[usbPos] = 0;
      String cmd(usbLine);
      cmd.trim();
      if (cmd == "status") {
        Serial.print("page=");
        Serial.print((int)currentPage);
        Serial.print(" cardputer=");
        Serial.print(cardputerReady ? "ready" : "not-ready");
        Serial.print(" wio_sd=");
        Serial.print(wioSdReady ? "ready" : "missing");
        Serial.print(" capture=");
        Serial.println(captureActive ? "active" : "off");
      } else if (cmd == "capture-start" && serialOwner == SERIAL_OWNER_EXTERNAL) {
        startUartCapture();
      } else if (cmd == "capture-stop") {
        stopUartCapture();
      } else if (cmd == "external-uart") {
        enterExternalUart();
      } else if (cmd == "cardputer-uart") {
        returnCardputerUart();
      }
      usbPos = 0;
    } else if (usbPos < sizeof(usbLine) - 1) {
      usbLine[usbPos++] = c;
    }
  }
}

// ---------------------------- Setup / Loop -----------------------------

void setup() {
  pinMode(COMMANDER_BUTTON_LEFT_PIN, INPUT_PULLUP);
  pinMode(COMMANDER_BUTTON_MIDDLE_PIN, INPUT_PULLUP);
  pinMode(COMMANDER_BUTTON_RIGHT_PIN, INPUT_PULLUP);

  Serial.begin(USB_BAUD);
  Serial1.begin(LINK_BAUD);
  cardputerStartAt = millis();
  Wire.begin();

  tft.begin();
  tft.setRotation(screenRotation);
  tft.fillScreen(C_BG);
  headerStaticValid = false;
  tft.setTextWrap(false);

  wioSdReady = SD.begin(SDCARD_SS_PIN);
  addLogLine("Commander booted");
  addLogLine(wioSdReady ? "Wio SD mounted" : "Wio SD not found");
  moduleSetup();
  lastNotice = "Commander ready";  // Startup status is not a page notification.
  drawPage();
  lastDrawnPage = currentPage;
  lastDrawnSelection = currentSelectionIndex();
}

void loop() {
  pollButtons();
  pollUsbConsole();

  if (serialOwner == SERIAL_OWNER_CARDPUTER) pollLink();
  else pollExternalUart();
  moduleLoop();

  // Change the header from amber (initial connection attempts) to maroon
  // after the initial retry window expires, even if no packet ever arrived.
  if (!cardputerReady && !initialLinkTimeoutShown && millis() - cardputerStartAt >= LINK_TIMEOUT_MS) {
    initialLinkTimeoutShown = true;
    statusDirty = true;
  }

  // Live readout repaints at most every 100 ms while data is arriving.
  if (serialDataDirty && currentPage == PAGE_SERIAL && serialLiveView && millis() - rxLastDraw >= 100) {
    rxLastDraw = millis();
    drawRxLiveBody();
    serialDataDirty = false;
  }

  // Long notification messages scroll in their own strip; no full-screen timer redraw.
  String noticeNow = currentNotification();
  if (noticeNow.length() > 48 && millis() - lastNoticeScrollAt >= 320) {
    lastNoticeScrollAt = millis();
    noticeScrollOffset++;
    if (noticeScrollOffset > noticeNow.length() - 48) noticeScrollOffset = 0;
    drawNotificationBar();
  }

  // Notification changes touch only the amber strip and, on the home page,
  // the small amber markers on the three visible carousel cards.
  if (notificationDirty) {
    drawNotificationBar();
    if (currentPage == PAGE_HOME) {
      int start = (int)menuIndex - 1;
      if (start < 0) start = 0;
      const int maxStart = (int)MENU_COUNT - 3;
      if (start > maxStart) start = maxStart;
      for (int slot = 0; slot < 3; slot++)
        drawHomeNoticeMarker(slot, start + slot);
    }
    notificationDirty = false;
  }

  // Link/status changes repaint only the header, except the dedicated
  // Cardputer status page whose service panels also contain live values.
  if (statusDirty) {
    if (currentPage == PAGE_CARDPUTER) {
      bool pendingDraw = screenDirty;  // drawPage() clears it; keep a pending repaint
      drawPage();                      // goes through moduleDrawPage()
      screenDirty = pendingDraw;
    } else if (currentPage == PAGE_SERIAL) {
      drawHeader(serialLiveView ? "UART LIVE READOUT" : "RX/TX WORKSPACE");
    } else if (currentPage != PAGE_BOOK) {
      drawHeader(pageName(currentPage));
    }
    statusDirty = false;
  }

  // Only redraw after a user action or state change.
  if (screenDirty) {
    if (forceCleanPageRedraw) {
      // Page renderers clear their own content regions; never flash the whole display.
      forceCleanPageRedraw = false;
      drawPage();
      navigationOnlyDirty = false;
    } else if (navigationOnlyDirty && currentPage == lastDrawnPage) {
      drawNavigationDelta();
    } else {
      drawPage();
      navigationOnlyDirty = false;
    }
    lastDrawnPage = currentPage;
    lastDrawnSelection = currentSelectionIndex();
    lastDrawMs = millis();
  }
}
