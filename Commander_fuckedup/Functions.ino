/*
  FUNCTIONS tab: all working modules live here. Commander.ino (the GUI) stays
  as is. Both tabs build as one sketch, so everything in the GUI (globals,
  setNotice(), screenDirty, Serial1, cardputerReady ...) is directly usable.

  Rules for modules:
    - Draw only inside the body area (y=66..210). Never touch the header,
      footer or notification strip. Use setNotice()/setPageNotice().
    - Read GUI state; change it only through the GUI's own functions/flags
      (screenDirty = true to request a repaint).
    - Return false from a hook for anything the module does not handle, so
      the GUI keeps its default behavior.
    - partialRedraw is true when only a nav move happened; a module page may
      repaint only what changed or ignore it and repaint everything.
    - Each hook exists once. Add modules by routing inside these functions.
    - Keep helper signatures to basic types (uint8_t, int, const char*, String):
      the IDE auto-generates prototypes for every function in the sketch.

  MODULE 1: CARDPUTER LINK (Wio side of the K: / L: / N: protocol, source of
  truth v2). Step 1 = link layer only:
    - parses K: / L: / N: lines (legacy KEY:/STATUS:/DATA: lines still fall
      through to the GUI parser)
    - heartbeat watchdog, BUSY standby, keyboard ownership asks (N:OWN:*),
      N:PING -> N:PONG
    - K: keypresses -> GUI navigation (global input on every page)
    - L: lines -> a module-owned ring buffer (monBuf)
  Step 2 = the Cardputer Monitor page (PAGE_CARDPUTER): scrolling log, follows
  the newest line, A/C scroll back/forward, B returns. No reconnect popup: the
  Wio and Cardputer are permanently linked, so the link status in the header
  and the page notices are enough.
*/

#include "lcd_backlight.hpp"
#include "settingspage.hpp"

// ------------------------- Brightness module ----------------------------
// Wio Terminal LCD backlight PWM controller. Uses the internal backlight
// control circuit; it does not use a 40-pin header GPIO.
static LCDBackLight brightnessController;
static uint8_t brightnessLevel = 75;
static bool brightnessEditing = false;
static const uint8_t BRIGHTNESS_STEP = 5;

static void brightnessSet(int value) {
  value = constrain(value, 0, 100);
  brightnessLevel = (uint8_t)value;
  brightnessController.setBrightness(brightnessLevel);
  screenDirty = true;
  navigationOnlyDirty = false;
}

// ------------------------------ Link state -------------------------------

static const uint8_t LS_DOWN = 0;  // no heartbeat
static const uint8_t LS_UP = 1;    // heartbeat seen
static const uint8_t LS_BUSY = 2;  // Cardputer tool holds G1/G2: standby, NOT disconnected

static const uint32_t LINK_HB_TIMEOUT_MS = 1500;  // 5 x the 300 ms heartbeat
static const uint32_t LINK_TX_PERIOD_MS = 300;    // N:OWN:* repeat period

static uint8_t linkState = LS_DOWN;
static uint32_t linkLastHbMs = 0;
static uint32_t linkLastTxMs = 0;
static uint8_t linkReaskCycles = 2;  // OWN:CARD cycles before OWN:WIO (boot / after READY / reconnect)
static bool linkEverUp = false;

// Keycodes (K:<hex>). Shift/Fn are already applied on the Cardputer.
static const uint8_t KEY_UP = 0xDA;
static const uint8_t KEY_DOWN = 0xD9;
static const uint8_t KEY_LEFT = 0xD8;
static const uint8_t KEY_RIGHT = 0xD7;
static const uint8_t KEY_ESC = 0xB1;
static const uint8_t KEY_TAB = 0xB3;
static const uint8_t KEY_FWD_DEL = 0xD4;
static const uint8_t KEY_ENTER = 0x0D;      // PROVISIONAL: final value comes with the Cardputer patch
static const uint8_t KEY_BACKSPACE = 0x08;  // PROVISIONAL: final value comes with the Cardputer patch

// ------------------------------ NOTES / CLIPBOARD ------------------------------
// Workspace > Notes / clipboard. The notepad is a plain text file on the SD
// card, edited with the book editor (Cardputer keyboard) and saved in place.
// The clipboard is another plain file that Copy/Paste move text through.
static const char NOTES_PATH[] = "/NOTES.TXT";
static const char CLIP_PATH[] = "/CLIP.TXT";
static bool notesMenuActive = false;  // Notes submenu is showing on the Workspace page
static uint8_t notesIndex = 0;
static bool bookNotepadMode = false;  // book is editing NOTES.TXT: Save writes in place
static bool bookFromNotes = false;    // book was opened from the Notes submenu

static void notesDraw();
static bool notesSelect();
static bool notesNavigate(int direction);

// Sensors page state (Sensors.ino): 0 = list, 1..4 = a sensor view.
static uint8_t sensorView = 0;
static uint32_t sensorLastRead = 0;
static void sensorsInit();
static void sensorsTick();
static void sensorsDrawView();

// SWD page state (SWD.ino): 0 = list, 1..3 = result, message or info view.
static uint8_t swdView = 0;  // SWD page view (SWD.ino)
static void swdDraw();
static bool swdSelect(uint8_t index);

// Called when a book closes: return to the Notes submenu if that is where it came from.
static void notesLeaveBook() {
  if (bookFromNotes) notesMenuActive = true;
  bookNotepadMode = false;
  bookFromNotes = false;
}
// ---------------------------- SD FILE EXPLORER ---------------------------
// Browses SD folders and opens files in the existing Book Viewer.
// Original files are never edited by the explorer.

#define EXPLORER_MAX_ENTRIES 32
// 10 rows keep the last row (y=183..193) above the notification strip (y=200).
#define EXPLORER_VISIBLE_ROWS 10

static bool sdExplorerActive = false;
static String sdExplorerPath = "/";
static String sdExplorerNames[EXPLORER_MAX_ENTRIES];
static String sdExplorerPaths[EXPLORER_MAX_ENTRIES];
static bool sdExplorerDirs[EXPLORER_MAX_ENTRIES];
static uint32_t sdExplorerSizes[EXPLORER_MAX_ENTRIES];
static uint8_t sdExplorerCount = 0;
static uint8_t sdExplorerIndex = 0;
static uint8_t sdExplorerTop = 0;
static void sdExplorerRefresh() {
  sdExplorerCount = 0;
  sdExplorerIndex = 0;
  sdExplorerTop = 0;
  if (!wioSdReady && !SD.begin(SDCARD_SS_PIN)) {
    setNotice("SD card unavailable");
    return;
  }
  wioSdReady = true;

  // Parent / return entry.
  if (sdExplorerCount < EXPLORER_MAX_ENTRIES) {
    sdExplorerNames[sdExplorerCount] =
      (sdExplorerPath == "/") ? "< Settings" : "..";
    sdExplorerPaths[sdExplorerCount] = "";
    sdExplorerDirs[sdExplorerCount] = true;
    sdExplorerSizes[sdExplorerCount] = 0;
    sdExplorerCount++;
  }

  File dir = SD.open(sdExplorerPath.c_str());
  if (!dir || !dir.isDirectory()) {
    if (dir) dir.close();
    setNotice("Could not open SD folder");
    return;
  }

  while (sdExplorerCount < EXPLORER_MAX_ENTRIES) {
    File entry = dir.openNextFile();
    if (!entry) break;

    String fullName = String(entry.name());
    int slash = fullName.lastIndexOf('/');
    String name = (slash >= 0) ? fullName.substring(slash + 1) : fullName;

    if (name.length() && name != "." && name != "..") {
      bool isDir = entry.isDirectory();
      uint8_t slot = sdExplorerCount;

      sdExplorerNames[slot] = name;
      sdExplorerDirs[slot] = isDir;
      sdExplorerSizes[slot] = isDir ? 0 : entry.size();

      if (sdExplorerPath == "/")
        sdExplorerPaths[slot] = "/" + name;
      else
        sdExplorerPaths[slot] = sdExplorerPath + "/" + name;

      sdExplorerCount++;
    }

    entry.close();
  }

  dir.close();
}

static void sdExplorerEnter(uint8_t index) {
  if (index >= sdExplorerCount) return;

  // First row is parent / return to Settings.
  if (index == 0) {
    if (sdExplorerPath == "/") {
      sdExplorerActive = false;
      screenDirty = true;
      navigationOnlyDirty = false;
      return;
    }

    String parent = sdExplorerPath;
    while (parent.length() > 1 && parent.endsWith("/"))
      parent.remove(parent.length() - 1);

    int slash = parent.lastIndexOf('/');
    if (slash <= 0) sdExplorerPath = "/";
    else sdExplorerPath = parent.substring(0, slash);

    sdExplorerRefresh();
    screenDirty = true;
    navigationOnlyDirty = false;
    return;
  }

  if (sdExplorerDirs[index]) {
    sdExplorerPath = sdExplorerPaths[index];
    sdExplorerRefresh();
    screenDirty = true;
    navigationOnlyDirty = false;
    return;
  }

  // Open a file using the existing Book Viewer.
  // Open a file using the existing Book Viewer.
  String selectedPath = sdExplorerPaths[index];

  bookReturnPage = PAGE_SETTINGS;
  bookScroll = 0;
  configBookActive = false;

  // Keep Explorer active so B can return to the same folder.
  sdExplorerActive = true;

  bookLoadFile(selectedPath.c_str());

  currentPage = PAGE_BOOK;
  screenDirty = true;
  navigationOnlyDirty = false;
}

static void sdExplorerDraw() {
  beginPage("SD FILE EXPLORER", false);
  tft.fillRect(0, 66, 320, 144, C_BG);

  tft.setTextColor(C_MUTED, C_BG);
  String pathLabel = sdExplorerPath;
  if (pathLabel.length() > 38)
    pathLabel = "..." + pathLabel.substring(pathLabel.length() - 35);
  tft.drawString(pathLabel, 8, 68, 1);

  if (sdExplorerCount == 0) {
    tft.setTextColor(C_AMBER, C_BG);
    tft.drawString("No entries, or SD folder unavailable.", 8, 91, 1);
  } else {
    for (uint8_t row = 0; row < EXPLORER_VISIBLE_ROWS; row++) {
      uint8_t index = sdExplorerTop + row;
      if (index >= sdExplorerCount) break;

      int y = 84 + row * 11;
      bool selected = (index == sdExplorerIndex);

      if (selected)
        tft.fillRect(4, y - 1, 312, 11, C_PANEL2);

      tft.setTextColor(selected ? C_ACCENT : C_TEXT,
                       selected ? C_PANEL2 : C_BG);

      String label = sdExplorerNames[index];
      if (index > 0 && sdExplorerDirs[index])
        label += "/";

      if (label.length() > 37)
        label = label.substring(0, 34) + "...";

      tft.drawString(selected ? ">" : " ", 6, y, 1);
      tft.drawString(label, 17, y, 1);

      if (index > 0 && !sdExplorerDirs[index]) {
        String sizeLabel = String(sdExplorerSizes[index]) + " B";
        tft.drawRightString(sizeLabel, 312, y, 1);
      }
    }
  }

  endPage();
}
// Cardputer Monitor ring buffer (L: lines). 40 x 121 bytes = ~4.8 KB.
#define MON_LINES 40
#define MON_LINE_LEN 121
static char monBuf[MON_LINES][MON_LINE_LEN];
static uint16_t monHead = 0;   // next slot to write
static uint16_t monCount = 0;  // valid lines, max MON_LINES

// Monitor layout: 14 rows of font 1 (10 px pitch) from y=68, 49 columns.
// Lines longer than 49 characters wrap onto extra rows.
#define MON_ROWS_VIS 14
#define MON_COLS 49
#define MON_SCROLL_STEP 5
static uint16_t monScroll = 0;  // rows scrolled back from the newest; 0 = follow newest

static uint16_t monLineRows(const char *s) {
  uint16_t n = (uint16_t)strlen(s);
  uint16_t r = (n + MON_COLS - 1) / MON_COLS;
  return r ? r : 1;
}

// k = 0 is the newest line.
static const char *monLineAt(uint16_t k) {
  return monBuf[(monHead + MON_LINES - 1 - k) % MON_LINES];
}

static uint16_t monTotalRows() {
  uint16_t total = 0;
  for (uint16_t k = 0; k < monCount; k++) total += monLineRows(monLineAt(k));
  return total;
}

// Ask the GUI to repaint the Monitor body only (partialRedraw path). If a
// repaint is already pending, it will pick the new line up anyway.
static void monRequestRedraw() {
  if (currentPage == PAGE_CARDPUTER && !screenDirty) {
    screenDirty = true;
    navigationOnlyDirty = true;
  }
}

static void monPush(const char *text) {
  strncpy(monBuf[monHead], text, MON_LINE_LEN - 1);
  monBuf[monHead][MON_LINE_LEN - 1] = 0;
  // Scrolled back: keep the view steady by moving the offset with the new rows.
  if (monScroll > 0) monScroll += monLineRows(monBuf[monHead]);
  monHead = (monHead + 1) % MON_LINES;
  if (monCount < MON_LINES) monCount++;
  monRequestRedraw();
}

static void monClear() {
  monHead = 0;
  monCount = 0;
  monScroll = 0;
  monRequestRedraw();
}

// Paint the 14 monitor rows. Text is drawn opaque and the rest of the row is
// cleared to the right, so partial repaints never blank. On a full repaint
// (page entry) each row band is cleared just before it is drawn.
static void monDrawRows() {
  uint16_t total = monTotalRows();
  uint16_t maxScroll = total > MON_ROWS_VIS ? total - MON_ROWS_VIS : 0;
  if (monScroll > maxScroll) monScroll = maxScroll;

  const char *rowPtr[MON_ROWS_VIS];
  uint8_t rowLen[MON_ROWS_VIS];
  for (uint8_t i = 0; i < MON_ROWS_VIS; i++) {
    rowPtr[i] = nullptr;
    rowLen[i] = 0;
  }

  bool placeholder = (monCount == 0);
  if (placeholder) {
    const char *msg = (linkState == LS_BUSY) ? "Cardputer busy / standby."
                      : (linkState == LS_UP) ? "Waiting for Cardputer output."
                                             : "Cardputer not connected.";
    rowPtr[0] = msg;
    rowLen[0] = (uint8_t)strlen(msg);
  } else {
    // Fill from the bottom row upward, newest line first.
    uint16_t outIdx = 0;
    uint16_t need = MON_ROWS_VIS + monScroll;
    for (uint16_t k = 0; k < monCount && outIdx < need; k++) {
      const char *ln = monLineAt(k);
      uint16_t len = (uint16_t)strlen(ln);
      int nr = monLineRows(ln);
      for (int r = nr - 1; r >= 0 && outIdx < need; r--) {
        if (outIdx >= monScroll) {
          uint16_t slot = MON_ROWS_VIS - 1 - (outIdx - monScroll);
          rowPtr[slot] = ln + r * MON_COLS;
          uint16_t remain = len - r * MON_COLS;
          rowLen[slot] = remain > MON_COLS ? MON_COLS : remain;
        }
        outIdx++;
      }
    }
  }

  bool full = !partialRedraw;
  for (uint8_t slot = 0; slot < MON_ROWS_VIS; slot++) {
    int y0 = 68 + slot * 10;
    if (full) tft.fillRect(0, y0, 320, 10, C_BG);
    int w = 0;
    if (rowPtr[slot] && rowLen[slot]) {
      char tmp[MON_COLS + 1];
      for (uint8_t i = 0; i < rowLen[slot]; i++) {
        char c = rowPtr[slot][i];
        tmp[i] = (c >= 32 && c <= 126) ? c : '?';  // control bytes / ANSI escapes
      }
      tmp[rowLen[slot]] = 0;
      tft.setTextColor(placeholder ? C_MUTED : C_TEXT, C_BG);
      tft.drawString(tmp, 8, y0 + 1, 1);
      w = tft.textWidth(tmp, 1);
    }
    int x0 = 8 + w;
    if (x0 < 320) tft.fillRect(x0, y0, 320 - x0, 10, C_BG);
  }
  // Amber dot at the top-right while scrolled back from the newest line.
  if (monScroll > 0) tft.fillCircle(314, 72, 3, C_AMBER);
}

static void linkSend(const char *s) {
  Serial1.print(s);
  Serial1.print('\n');  // newline only, never CRLF
}

// Heartbeat or READY seen: the link is up. Runs the re-ask on any
// down->up or busy->up transition so the Cardputer sees a fresh takeover edge.
static void linkMarkUp() {
  uint32_t now = millis();
  linkLastHbMs = now;
  lastCardputerSeen = now;  // keeps the GUI's own 6.5 s timeout quiet
  if (linkState == LS_UP) return;

  bool fromBusy = (linkState == LS_BUSY);
  linkState = LS_UP;
  linkReaskCycles = 2;
  linkLastTxMs = now - LINK_TX_PERIOD_MS;  // send the first ask immediately

  if (!cardputerReady) {
    cardputerReady = true;
    markStatusChanged();
  }
  if (fromBusy) setPageNotice(PAGE_CARDPUTER, "Cardputer ready");
  else setPageNotice(PAGE_CARDPUTER, linkEverUp ? "Cardputer reconnected" : "Cardputer connected");
  linkEverUp = true;
}

static int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// B-button behavior, mirrored from pollButtons() so Enter acts like B.
static void linkActionSelect() {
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

static void bookEditorKey(uint8_t code);

// Global key-to-action map. Up/Left = previous, Down/Right = next,
// Enter = select (B), Esc = back. Everything else is ignored for now.
static void linkHandleKey(uint8_t code) {
  if (currentPage == PAGE_BOOK && linkState == LS_UP) {
    bookEditorKey(code);
    return;
  }
  if (code == KEY_UP || code == KEY_LEFT) navigate(-1);
  else if (code == KEY_DOWN || code == KEY_RIGHT) navigate(1);
  else if (code == KEY_ENTER) linkActionSelect();
  else if (code == KEY_ESC) goBack();
}

// ------------------------------ Hooks ------------------------------------

void moduleSetup() {
  sensorsInit();
  linkLastTxMs = millis() - LINK_TX_PERIOD_MS;
  linkReaskCycles = 2;

  // Initialize the Wio Terminal LCD backlight PWM controller.
  brightnessController.initialize();
  brightnessController.setBrightness(brightnessLevel);
}

void moduleLoop() {
  sensorsTick();
  uint32_t now = millis();

  // External UART mode owns Serial1: the Cardputer link is not running.
  if (serialOwner != SERIAL_OWNER_CARDPUTER) {
    linkState = LS_DOWN;
    return;
  }

  // BUSY: Cardputer tool holds G1/G2. Standby, not disconnected. Transmit
  // nothing, and keep the GUI's own timeout from firing.
  if (linkState == LS_BUSY) {
    lastCardputerSeen = now;
    return;
  }

  // Heartbeat watchdog.
  if (linkState == LS_UP && (uint32_t)(now - linkLastHbMs) > LINK_HB_TIMEOUT_MS) {
    linkState = LS_DOWN;
    cardputerReady = false;
    markStatusChanged();
    setPageNotice(PAGE_CARDPUTER, "Cardputer disconnected: no heartbeat");
  }

  // Keyboard ownership ask, repeated every 300 ms (also while DOWN, so a
  // Cardputer that boots later still sees the ask).
  if ((uint32_t)(now - linkLastTxMs) >= LINK_TX_PERIOD_MS) {
    linkLastTxMs = now;
    if (currentPage == PAGE_CARDPUTER) {
      // Monitor page: keyboard goes back to the Cardputer. The takeover edge
      // happens when the user leaves this page.
      linkReaskCycles = 0;
      linkSend("N:OWN:CARD");
    } else if (linkReaskCycles > 0) {
      linkReaskCycles--;
      linkSend("N:OWN:CARD");  // creates the edge for the takeover
    } else {
      linkSend("N:OWN:WIO");
    }
  }
}

// One complete line from the Cardputer (up to 159 chars, newline stripped).
// Returns true for K: / L: / N: lines; anything else (legacy KEY:/STATUS:/
// DATA: wording) falls through to the GUI parser.
bool moduleLinkLine(const String &line) {
  if (line.length() < 2) return false;

  if (line.startsWith("N:")) {
    if (line == "N:HB") {
      linkMarkUp();  // first HB after BUSY = implicit READY
    } else if (line == "N:BUSY") {
      linkState = LS_BUSY;
      lastCardputerSeen = millis();
      if (!cardputerReady) {
        cardputerReady = true;
        markStatusChanged();
      }
      linkReaskCycles = 2;  // ask is pending, not granted
      setPageNotice(PAGE_CARDPUTER, "Cardputer busy / standby");
    } else if (line == "N:READY") {
      linkReaskCycles = 2;
      linkMarkUp();
    } else if (line == "N:PING") {
      if (linkState != LS_BUSY) linkSend("N:PONG");
    } else if (line == "N:CLEAR") {
      monClear();
    }
    return true;
  }

  if (line.startsWith("K:")) {
    if (line.length() >= 4) {
      int hi = hexNibble(line[2]);
      int lo = hexNibble(line[3]);
      if (hi >= 0 && lo >= 0) linkHandleKey((uint8_t)((hi << 4) | lo));
    }
    lastCardputerSeen = millis();
    return true;
  }

  if (line.startsWith("L:")) {
    monPush(line.c_str() + 2);
    lastCardputerSeen = millis();
    return true;
  }

  return false;
}

// This module sends its own N:OWN:* / N:PONG lines, so the GUI must not send
// its legacy CMD:HELLO ping.
bool moduleLinkTxOwned() {
  return true;
}

// Return true if the module draws this page in full. Module 1 draws the
// Cardputer Monitor on PAGE_CARDPUTER; the GUI's old companion-status panels
// for that page are no longer shown (the code stays in Commander.ino).
bool moduleDrawPage(uint8_t page) {
  // Leaving the Workspace page (not into a book) closes the Notes submenu.
  if (page != PAGE_WORKSPACE && page != PAGE_BOOK) notesMenuActive = false;
  if (page != PAGE_SENSORS) sensorView = 0;
  if (page != PAGE_PROBE) swdView = 0;
  if (page == PAGE_PROBE && swdView != 0) {
    swdDraw();
    return true;
  }
  if (page == PAGE_SENSORS && sensorView != 0) {
    sensorsDrawView();
    return true;
  }
  if (page == PAGE_WORKSPACE && notesMenuActive) {
    notesDraw();
    return true;
  }
  if (page == PAGE_SETTINGS && sdExplorerActive) {
    sdExplorerDraw();
    return true;
  }
  if (commanderSettingsDraw(page)) return true;

  // Brightness editor is a temporary module-owned Settings sub-page.
  if (page == PAGE_SETTINGS && brightnessEditing) {
    beginPage("SCREEN BRIGHTNESS", false);
    tft.fillRect(0, 66, 320, 144, C_BG);

    tft.setTextColor(C_TEXT, C_BG);
    tft.drawCentreString("Display brightness", 160, 78, 2);

    String value = String(brightnessLevel) + "%";
    tft.drawCentreString(value, 160, 112, 4);

    tft.drawRect(30, 165, 260, 16, C_MUTED);
    int barWidth = (256 * brightnessLevel) / 100;
    if (barWidth > 0) tft.fillRect(32, 167, barWidth, 12, C_ACCENT);

    tft.setTextColor(C_MUTED, C_BG);
    tft.drawCentreString("Left / Right: Adjust   B: Done", 160, 190, 1);
    endPage();
    return true;
  }

  if (page != PAGE_CARDPUTER) return false;
  beginPage("CARDPUTER MONITOR", false);  // header (skipped on partial repaint)
  if (!partialRedraw) tft.fillRect(0, 66, 320, 2, C_BG);
  monDrawRows();
  if (!partialRedraw) tft.fillRect(0, 208, 320, 2, C_BG);
  endPage();  // footer (skipped on partial repaint)
  return true;
}

// -------------------------- SD BOOK / EDITOR -----------------------------
// The existing Book Viewer remains the display. This module supplies its
// content from ordinary SD files and enables editing only while the
// Cardputer keyboard link is up. Files are never modified in place.

static const uint16_t BOOK_EDIT_LIMIT = COMMANDER_CONFIG_EDIT_LIMIT;
static const char *BOOK_CONFIG_PATH = COMMANDER_CONFIG_D_PATH;
static const uint8_t EDIT_PROMPT_SAVE = 0;
static const uint8_t EDIT_PROMPT_DISCARD = 1;
static const uint8_t EDIT_PROMPT_CANCEL = 2;

static String bookFilePath = "";
static String bookEditBuffer = "";
static bool bookFileLoaded = false;
static bool bookFileError = false;
static bool bookEditDirty = false;
static bool bookExitPrompt = false;
static uint8_t bookPromptChoice = EDIT_PROMPT_CANCEL;
static uint16_t bookCursorPos = 0;
static uint16_t bookViewTopLine = 0;
static uint16_t bookCursorLine = 0;
static uint16_t bookCursorColumn = 0;
static bool bookFileTooLarge = false;

static bool sdCopyVerified(const String &fromPath, const String &toPath) {
  File src = SD.open(fromPath.c_str(), FILE_READ);
  if (!src) return false;
  if (SD.exists(toPath.c_str())) SD.remove(toPath.c_str());
  File dst = SD.open(toPath.c_str(), FILE_WRITE);
  if (!dst) {
    src.close();
    return false;
  }
  uint32_t copied = 0;
  while (src.available()) {
    int v = src.read();
    if (v < 0) break;
    if (dst.write((uint8_t)v) != 1) {
      src.close();
      dst.close();
      return false;
    }
    copied++;
  }
  src.close();
  dst.flush();
  dst.close();
  File check = SD.open(toPath.c_str(), FILE_READ);
  if (!check) return false;
  uint32_t checked = 0;
  bool same = true;
  File original = SD.open(fromPath.c_str(), FILE_READ);
  if (!original) {
    check.close();
    return false;
  }
  while (original.available() || check.available()) {
    int a = original.read();
    int b = check.read();
    if (a != b) {
      same = false;
      break;
    }
    if (a >= 0) checked++;
  }
  original.close();
  check.close();
  return same && copied == checked;
}

static bool bookLoadFile(const char *path) {
  bookFilePath = path;
  bookEditBuffer = "";
  bookFileLoaded = false;
  bookFileError = false;
  bookFileTooLarge = false;
  bookEditDirty = false;
  bookExitPrompt = false;
  bookCursorPos = 0;
  bookCursorLine = 0;
  bookCursorColumn = 0;
  bookViewTopLine = 0;
  if (!wioSdReady && !SD.begin(SDCARD_SS_PIN)) {
    bookFileError = true;
    setNotice("SD card unavailable");
    return false;
  }
  wioSdReady = true;
  if (!SD.exists(path)) {
    bookFileError = true;
    setNotice(String("File not found: ") + path);
    return false;
  }
  File f = SD.open(path, FILE_READ);
  if (!f) {
    bookFileError = true;
    return false;
  }
  if (f.size() > BOOK_EDIT_LIMIT) {
    bookFileTooLarge = true;
    f.close();
    bookFileError = true;
    setNotice("File exceeds 2048-byte editor limit; original unchanged");
    return false;
  }
  while (f.available()) {
    int v = f.read();
    if (v < 0) break;
    uint8_t c = (uint8_t)v;
    if (c == '\r') continue;
    if (c == '\n' || c == '\t' || (c >= 32 && c <= 126)) bookEditBuffer += (char)c;
    else {
      // Treat non-text data as unsupported rather than corrupting a capture.
      f.close();
      bookEditBuffer = "";
      bookFileError = true;
      setNotice("Binary or non-text file: read only / unsupported");
      return false;
    }
    if (bookEditBuffer.length() > BOOK_EDIT_LIMIT) {
      f.close();
      bookEditBuffer = "";
      bookFileError = true;
      bookFileTooLarge = true;
      setNotice("File exceeds editor limit");
      return false;
    }
  }
  f.close();
  bookFileLoaded = true;
  return true;
}

static uint16_t bookLineCount() {
  uint16_t n = 1;
  for (uint16_t i = 0; i < bookEditBuffer.length(); i++)
    if (bookEditBuffer[i] == '\n') n++;
  return n;
}

static uint16_t bookLineStart(uint16_t line) {
  uint16_t pos = 0;
  while (line && pos < bookEditBuffer.length()) {
    if (bookEditBuffer[pos++] == '\n') line--;
  }
  return pos;
}

static uint16_t bookLineEnd(uint16_t line) {
  uint16_t pos = bookLineStart(line);
  while (pos < bookEditBuffer.length() && bookEditBuffer[pos] != '\n') pos++;
  return pos;
}

static void bookUpdateCursorPosition() {
  uint16_t pos = 0;
  uint16_t line = 0;
  uint16_t col = 0;
  while (pos < bookCursorPos && pos < bookEditBuffer.length()) {
    if (bookEditBuffer[pos++] == '\n') {
      line++;
      col = 0;
    } else col++;
  }
  bookCursorLine = line;
  bookCursorColumn = col;
  if (bookCursorLine < bookViewTopLine) bookViewTopLine = bookCursorLine;
  if (bookCursorLine >= bookViewTopLine + BOOK_VISIBLE_LINES) bookViewTopLine = bookCursorLine - (BOOK_VISIBLE_LINES - 1);
}

static void bookMoveCursorVertical(int direction) {
  bookUpdateCursorPosition();
  int targetLine = (int)bookCursorLine + direction;
  if (targetLine < 0 || targetLine >= bookLineCount()) return;
  uint16_t start = bookLineStart((uint16_t)targetLine);
  uint16_t end = bookLineEnd((uint16_t)targetLine);
  uint16_t target = start + bookCursorColumn;
  bookCursorPos = target > end ? end : target;
  bookUpdateCursorPosition();
}

static void bookInsertChar(char c) {
  if (bookEditBuffer.length() >= BOOK_EDIT_LIMIT) {
    setNotice("Editor limit reached (2048 bytes)");
    return;
  }
  bookEditBuffer = bookEditBuffer.substring(0, bookCursorPos) + String(c) + bookEditBuffer.substring(bookCursorPos);
  bookCursorPos++;
  bookEditDirty = true;
  bookUpdateCursorPosition();
}

static void bookDeleteAtCursor(bool backwards) {
  if (backwards) {
    if (!bookCursorPos) return;
    bookEditBuffer.remove(bookCursorPos - 1, 1);
    bookCursorPos--;
  } else {
    if (bookCursorPos >= bookEditBuffer.length()) return;
    bookEditBuffer.remove(bookCursorPos, 1);
  }
  bookEditDirty = true;
  bookUpdateCursorPosition();
}

// Writes text to a file via a verified temporary copy.
static bool notesWriteFile(const String &path, const String &text) {
  String tempPath = path + ".tmp";
  if (SD.exists(tempPath.c_str())) SD.remove(tempPath.c_str());
  File tmp = SD.open(tempPath.c_str(), FILE_WRITE);
  if (!tmp) return false;
  size_t wrote = tmp.write((const uint8_t *)text.c_str(), text.length());
  tmp.flush();
  tmp.close();
  if (wrote != text.length()) return false;
  if (!sdCopyVerified(tempPath, path)) return false;  // on failure the new text stays in tempPath
  SD.remove(tempPath.c_str());
  return true;
}

static bool bookSaveEditedCopy() {
  if (!bookFileLoaded || bookFileError) return false;
  if (bookNotepadMode) {
    // The notepad saves over its own file.
    if (!notesWriteFile(bookFilePath, bookEditBuffer)) {
      setNotice("Save failed; new text kept in " + bookFilePath + ".tmp");
      return false;
    }
    bookEditDirty = false;
    setNotice("Note saved");
    return true;
  }
  String tempPath = bookFilePath + ".tmp";
  String editedPath = bookFilePath + ".edited";
  String backupPath = editedPath + ".bak";
  if (SD.exists(tempPath.c_str())) SD.remove(tempPath.c_str());
  File tmp = SD.open(tempPath.c_str(), FILE_WRITE);
  if (!tmp) return false;
  size_t wrote = tmp.write((const uint8_t *)bookEditBuffer.c_str(), bookEditBuffer.length());
  tmp.flush();
  tmp.close();
  if (wrote != bookEditBuffer.length()) return false;
  File verify = SD.open(tempPath.c_str(), FILE_READ);
  if (!verify || verify.size() != bookEditBuffer.length()) {
    if (verify) verify.close();
    return false;
  }
  verify.close();
  bool hadEdited = SD.exists(editedPath.c_str());
  if (hadEdited && !sdCopyVerified(editedPath, backupPath)) return false;
  if (SD.exists(editedPath.c_str()) && !SD.remove(editedPath.c_str())) return false;
  if (!sdCopyVerified(tempPath, editedPath)) {
    if (hadEdited && SD.exists(backupPath.c_str())) sdCopyVerified(backupPath, editedPath);
    return false;
  }
  SD.remove(tempPath.c_str());
  bookEditDirty = false;
  setNotice(String("Saved edited copy: ") + editedPath);
  return true;
}

static void bookReturnToParent() {
  notesLeaveBook();
  bookExitPrompt = false;
  bookFileLoaded = false;
  bookFileError = false;
  bookEditBuffer = "";
  currentPage = bookReturnPage;
  configBookActive = false;

  if (currentPage == PAGE_SETTINGS && sdExplorerActive) {
    // Keep the same folder and selected file position.
    screenDirty = true;
  }
  screenDirty = true;
  navigationOnlyDirty = false;
}

static void bookConfirmExitChoice() {
  if (bookPromptChoice == EDIT_PROMPT_SAVE) {
    if (!bookSaveEditedCopy()) {
      setNotice("Save failed; original file is unchanged");
      bookExitPrompt = false;
      screenDirty = true;
      return;
    }
    bookReturnToParent();
  } else if (bookPromptChoice == EDIT_PROMPT_DISCARD) {
    bookEditDirty = false;
    bookReturnToParent();
  } else {
    bookExitPrompt = false;
    screenDirty = true;
  }
}

static void bookEditorKey(uint8_t code) {
  if (bookExitPrompt) {
    if (code == KEY_LEFT || code == KEY_UP) {
      bookPromptChoice = (bookPromptChoice + 2) % 3;
      screenDirty = true;
    } else if (code == KEY_RIGHT || code == KEY_DOWN) {
      bookPromptChoice = (bookPromptChoice + 1) % 3;
      screenDirty = true;
    } else if (code == KEY_ENTER) bookConfirmExitChoice();
    else if (code == KEY_ESC || code == KEY_TAB) {
      bookExitPrompt = false;
      screenDirty = true;
    }
    return;
  }
  if (code == KEY_UP) bookMoveCursorVertical(-1);
  else if (code == KEY_DOWN) bookMoveCursorVertical(1);
  else if (code == KEY_LEFT) {
    if (bookCursorPos) bookCursorPos--;
    bookUpdateCursorPosition();
  } else if (code == KEY_RIGHT) {
    if (bookCursorPos < bookEditBuffer.length()) bookCursorPos++;
    bookUpdateCursorPosition();
  } else if (code == KEY_BACKSPACE) bookDeleteAtCursor(true);
  else if (code == KEY_FWD_DEL) bookDeleteAtCursor(false);
  else if (code == KEY_ENTER) bookInsertChar('\n');
  else if (code == KEY_ESC) {
    if (bookEditDirty) {
      bookExitPrompt = true;
      bookPromptChoice = EDIT_PROMPT_CANCEL;
    } else goBack();
  } else if (code >= 32 && code <= 126) bookInsertChar((char)code);
  screenDirty = true;
  navigationOnlyDirty = false;
}

// This hook is called before the GUI's normal Book Viewer Back action.
// Wio B remains Back; if there are edits, B opens the three-choice prompt.
bool moduleBookBeforeBack() {
  if (!bookFileLoaded) {
    notesLeaveBook();
    if (bookFileError) {
      bookFileError = false;
      bookFileTooLarge = false;
      bookFilePath = "";
    }
    return false;
  }
  if (bookExitPrompt) {
    bookConfirmExitChoice();
    return true;
  }
  if (bookEditDirty) {
    bookExitPrompt = true;
    bookPromptChoice = EDIT_PROMPT_CANCEL;
    screenDirty = true;
    navigationOnlyDirty = false;
    return true;
  }
  bookFileLoaded = false;
  bookEditBuffer = "";
  notesLeaveBook();
  return false;
}

// Existing Settings > Commander config.d entry opens an ordinary root-level
// SD file. The same load/save helpers accept any future file path.
bool moduleSelect(uint8_t page, uint8_t index) {
  if (page == PAGE_WORKSPACE && notesMenuActive) return notesSelect();
  if (page == PAGE_PROBE) {
    if (swdView != 0) {                    // B from an SWD view returns to the list
      swdView = 0;
      screenDirty = true;
      navigationOnlyDirty = false;
      return true;
    }
    if (index <= 3) return swdSelect(index);  // Back (4) is handled by the GUI
  }
  if (page == PAGE_SENSORS) {
    if (sensorView != 0) {                 // B from a sensor view returns to the list
      sensorView = 0;
      screenDirty = true;
      navigationOnlyDirty = false;
      return true;
    }
    if (index < 4) {                        // Accelerometer / Light / Microphone / Analog
      sensorView = index + 1;
      sensorLastRead = 0;
      screenDirty = true;
      navigationOnlyDirty = false;
      return true;
    }
  }
  if (page == PAGE_WORKSPACE && index == 2) {  // Workspace row: Notes / clipboard
    notesMenuActive = true;
    notesIndex = 0;
    screenDirty = true;
    navigationOnlyDirty = false;
    return true;
  }
  if (page == PAGE_SETTINGS && sdExplorerActive) {
    sdExplorerEnter(sdExplorerIndex);
    return true;
  }
  if (commanderSettingsSelect(page, index)) return true;

  // Settings row 2: enter or leave the brightness editor with B.
  if (page == PAGE_SETTINGS && index == 2) {
    brightnessEditing = !brightnessEditing;
    screenDirty = true;
    navigationOnlyDirty = false;
    return true;
  }

  if (page == PAGE_SETTINGS && index == 4) {
    configBookActive = true;
    bookReturnPage = PAGE_SETTINGS;
    bookScroll = 0;
    bookLoadFile(BOOK_CONFIG_PATH);
    currentPage = PAGE_BOOK;
    screenDirty = true;
    navigationOnlyDirty = false;
    return true;
  }
  if (page == PAGE_SETTINGS && index == 5) {
    sdExplorerActive = true;
    sdExplorerPath = "/";
    sdExplorerRefresh();
    screenDirty = true;
    navigationOnlyDirty = false;
    return true;
  }
  return false;
}

bool moduleNavigate(uint8_t page, int direction) {
  if (page == PAGE_WORKSPACE && notesMenuActive) return notesNavigate(direction);
  if (page == PAGE_SENSORS && sensorView != 0) return true;  // live views ignore up/down
  if (page == PAGE_PROBE && swdView != 0) return true;
  if (page == PAGE_SETTINGS && sdExplorerActive) {
    if (sdExplorerCount > 0) {
      if (direction < 0) {
        if (sdExplorerIndex > 0) sdExplorerIndex--;
      } else {
        if (sdExplorerIndex + 1 < sdExplorerCount) sdExplorerIndex++;
      }

      if (sdExplorerIndex < sdExplorerTop)
        sdExplorerTop = sdExplorerIndex;

      if (sdExplorerIndex >= sdExplorerTop + EXPLORER_VISIBLE_ROWS)
        sdExplorerTop = sdExplorerIndex - EXPLORER_VISIBLE_ROWS + 1;
    }

    screenDirty = true;
    navigationOnlyDirty = false;
    return true;
  }
  if (commanderSettingsNavigate(page, direction)) return true;

  // While editing brightness, left/right change it in 5% increments.
  if (page == PAGE_SETTINGS && brightnessEditing) {
    brightnessSet((int)brightnessLevel + (direction > 0 ? BRIGHTNESS_STEP : -BRIGHTNESS_STEP));
    return true;
  }

  if (page == PAGE_BOOK && bookFileLoaded) {
    if (bookExitPrompt) {
      bookPromptChoice = (bookPromptChoice + (direction > 0 ? 1 : 2)) % 3;
      return true;
    }
    uint16_t maxTop = bookLineCount() > BOOK_VISIBLE_LINES ? bookLineCount() - BOOK_VISIBLE_LINES : 0;
    if (direction < 0) bookViewTopLine = bookViewTopLine > 10 ? bookViewTopLine - 10 : 0;
    else {
      uint16_t next = bookViewTopLine + 10;
      bookViewTopLine = next > maxTop ? maxTop : next;
    }
    return true;
  }
  if (page != PAGE_CARDPUTER) return false;
  uint16_t total = monTotalRows();
  uint16_t maxScroll = total > MON_ROWS_VIS ? total - MON_ROWS_VIS : 0;
  if (direction < 0) {
    uint16_t next = monScroll + MON_SCROLL_STEP;
    monScroll = next > maxScroll ? maxScroll : next;
  } else {
    monScroll = monScroll > MON_SCROLL_STEP ? monScroll - MON_SCROLL_STEP : 0;
  }
  return true;
}

bool moduleDrawBookPage() {
  if (!bookFileLoaded && !bookFileError) return false;
  bool entry = !partialRedraw;

  // Same header as every other page; only the title text becomes the file name.
  if (entry) {
    String name = bookFilePath;
    int slash = name.lastIndexOf('/');
    if (slash >= 0) name = name.substring(slash + 1);
    if (!name.length()) name = "SD FILE";
    drawBookHeader(name.c_str());
  }

  // Body band y=26..199 (header band above it is the book's title row).
  tft.fillRect(0, 26, 320, 174, C_BG);
  String status;
  if (bookFileError) {
    tft.setTextColor(C_AMBER, C_BG);
    tft.drawString(bookFileTooLarge ? "File too large for text editor." : "File unavailable or not plain text.", 8, 36, 1);
    tft.drawString("Original file has not been changed.", 8, 50, 1);
    status = "Original file has not been changed.";
    bookRangeText = "";
  } else if (bookExitPrompt) {
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString("UNSAVED CHANGES", 8, 36, 2);
    const char *choices[3] = { bookNotepadMode ? "Save note" : "Save edited copy to SD", "Discard changes", "Cancel and keep editing" };
    for (uint8_t i = 0; i < 3; i++) {
      int y = 66 + i * 24;
      tft.setTextColor(i == bookPromptChoice ? C_ACCENT : C_TEXT, C_BG);
      tft.drawString(i == bookPromptChoice ? ">" : " ", 8, y, 2);
      tft.drawString(choices[i], 25, y, 2);
    }
    tft.setTextColor(C_MUTED, C_BG);
    tft.drawString("A/C or arrows choose; B/Enter confirms", 8, 140, 1);
    status = "Unsaved changes: choose an option";
    bookRangeText = "";
  } else {
    uint16_t total = bookLineCount();
    if (bookViewTopLine + BOOK_VISIBLE_LINES > total)
      bookViewTopLine = total > BOOK_VISIBLE_LINES ? total - BOOK_VISIBLE_LINES : 0;
    if (linkState == LS_UP) bookUpdateCursorPosition();
    uint16_t cursorLine = bookCursorLine;
    uint16_t cursorCol = bookCursorColumn;
    for (uint8_t row = 0; row < BOOK_VISIBLE_LINES; row++) {
      uint16_t line = bookViewTopLine + row;
      if (line >= total) break;
      uint16_t start = bookLineStart(line);
      uint16_t end = bookLineEnd(line);
      String text = bookEditBuffer.substring(start, end);
      if (text.length() > 49) text = text.substring(0, 49);
      int y = 30 + row * 7;
      tft.setTextColor(C_TEXT, C_BG);
      tft.drawString(text, 8, y, 1);
      if (linkState == LS_UP && cursorLine == line && !bookExitPrompt) {
        uint16_t visibleCol = cursorCol > 49 ? 49 : cursorCol;
        String prefix = bookEditBuffer.substring(start, start + visibleCol);
        int x = 8 + tft.textWidth(prefix, 1);
        if (x > 316) x = 316;
        tft.drawFastVLine(x, y, 7, C_ACCENT);
      }
    }
    if (linkState == LS_UP) {
      status = bookEditDirty ? "CARDPUTER EDIT - UNSAVED CHANGES" : "CARDPUTER EDIT - editing enabled";
    } else {
      status = "READ ONLY - Cardputer enables editing";
    }
    int first = bookViewTopLine + 1;
    int last = bookViewTopLine + BOOK_VISIBLE_LINES;
    if (last > (int)total) last = total;
    bookRangeText = String(first) + "-" + String(last);
  }

  bookStatusNotice = status;
  drawFooter();  // footer hints (left), line range (right), notification strip
  return true;
}

// ------------------------------ NOTES / CLIPBOARD (actions) ------------------------------

static const char *notesItems[6] = {
  "Open notepad", "Copy note to clipboard", "Paste clipboard into note",
  "Show clipboard", "Clear clipboard", "Back"
};
static const uint8_t NOTES_MENU_COUNT = 6;

static bool notesReadSmall(const char *path, String &out) {
  out = "";
  if (!SD.exists(path)) return true;  // missing counts as empty
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  if (f.size() > BOOK_EDIT_LIMIT) {
    f.close();
    return false;
  }
  while (f.available()) {
    int v = f.read();
    if (v < 0) break;
    out += (char)v;
  }
  f.close();
  return true;
}

static void notesOpenBook(const char *path, bool notepad) {
  bookFromNotes = true;
  bookNotepadMode = notepad;
  bookScroll = 0;
  configBookActive = false;
  bookReturnPage = PAGE_WORKSPACE;
  notesMenuActive = false;
  if (!bookLoadFile(path)) {
    notesLeaveBook();  // stay on the Notes submenu; bookLoadFile set the notice
    return;
  }
  currentPage = PAGE_BOOK;
  screenDirty = true;
  navigationOnlyDirty = false;
}

static void notesOpenNotepad() {
  if (!ensureWioStorage()) {
    setNotice("No Wio SD card");
    return;
  }
  if (!SD.exists(NOTES_PATH)) {
    File f = SD.open(NOTES_PATH, FILE_WRITE);
    if (!f) {
      setNotice("Could not create notepad");
      return;
    }
    f.close();
  }
  notesOpenBook(NOTES_PATH, true);
}

static void notesShowClip() {
  if (!ensureWioStorage()) {
    setNotice("No Wio SD card");
    return;
  }
  if (!SD.exists(CLIP_PATH)) {
    setNotice("Clipboard is empty");
    return;
  }
  notesOpenBook(CLIP_PATH, false);
}

static void notesCopyToClip() {
  if (!ensureWioStorage()) {
    setNotice("No Wio SD card");
    return;
  }
  if (!SD.exists(NOTES_PATH)) {
    setNotice("Notepad is empty");
    return;
  }
  if (!sdCopyVerified(String(NOTES_PATH), String(CLIP_PATH))) {
    setNotice("Copy to clipboard failed");
    return;
  }
  setNotice("Note copied to clipboard");
}

static void notesPasteClip() {
  if (!ensureWioStorage()) {
    setNotice("No Wio SD card");
    return;
  }
  String clip, note;
  if (!SD.exists(CLIP_PATH) || !notesReadSmall(CLIP_PATH, clip) || clip.length() == 0) {
    setNotice("Clipboard is empty");
    return;
  }
  if (!notesReadSmall(NOTES_PATH, note)) {
    setNotice("Notepad too large to paste into");
    return;
  }
  if (note.length() + clip.length() + 1 > BOOK_EDIT_LIMIT) {
    setNotice("Paste would pass the 2048-byte note limit");
    return;
  }
  String combined = note;
  if (combined.length() && combined[combined.length() - 1] != '\n') combined += '\n';
  combined += clip;
  if (!notesWriteFile(String(NOTES_PATH), combined)) {
    setNotice("Paste failed; note unchanged");
    return;
  }
  setNotice("Clipboard pasted into note");
}

static void notesClearClip() {
  if (!ensureWioStorage()) {
    setNotice("No Wio SD card");
    return;
  }
  if (SD.exists(CLIP_PATH)) SD.remove(CLIP_PATH);
  setNotice("Clipboard cleared");
}

static void notesDraw() {
  beginPage("NOTES / CLIPBOARD", false);
  drawMenuRows(notesItems, NOTES_MENU_COUNT, notesIndex);
  endPage();
}

static bool notesSelect() {
  switch (notesIndex) {
    case 0: notesOpenNotepad(); break;
    case 1: notesCopyToClip(); break;
    case 2: notesPasteClip(); break;
    case 3: notesShowClip(); break;
    case 4: notesClearClip(); break;
    default: notesMenuActive = false; break;  // Back to the Workspace list
  }
  screenDirty = true;
  navigationOnlyDirty = false;
  return true;
}

static bool notesNavigate(int direction) {
  notesIndex = direction > 0 ? (notesIndex + 1) % NOTES_MENU_COUNT
                             : (notesIndex + NOTES_MENU_COUNT - 1) % NOTES_MENU_COUNT;
  screenDirty = true;
  navigationOnlyDirty = false;
  return true;
}
