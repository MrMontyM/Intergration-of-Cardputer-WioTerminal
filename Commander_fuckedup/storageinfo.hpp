
#ifndef COMMANDER_STORAGEINFO_HPP
#define COMMANDER_STORAGEINFO_HPP

#include <Arduino.h>
#include <SD.h>
#include <utility/Sd2Card.h>  // low-level driver bundled with the SD library (card size)

// ============================================================
// COMMANDER - STORAGE INFORMATION
// Wio Terminal / Arduino SD library
// ============================================================

static const uint8_t STORAGEINFO_MAX_GROUPS = 12;
// Rows at y=180/189/198 end above the notification strip (y=200).
static const uint8_t STORAGEINFO_VISIBLE_ROWS = 3;

struct StorageInfoGroup {
  String name;
  uint64_t bytes;
};

static StorageInfoGroup storageInfoGroups[STORAGEINFO_MAX_GROUPS];

static uint8_t storageInfoGroupCount = 0;
static uint64_t storageInfoUsedBytes = 0;
static uint64_t storageInfoTotalBytes = 0;
static uint64_t storageInfoFreeBytes = 0;

static uint32_t storageInfoFileCount = 0;
static uint32_t storageInfoDirectoryCount = 0;

static uint8_t storageInfoScroll = 0;

static bool storageInfoScanOk = false;
static bool storageInfoCapacityAvailable = false;

// ------------------------------------------------------------
// FORMAT BYTES
// ------------------------------------------------------------

static String storageInfoFormatBytes(uint64_t bytes) {
  const char *units[] = { "B", "KB", "MB", "GB", "TB" };

  double value = (double)bytes;
  uint8_t unit = 0;

  while (value >= 1024.0 && unit < 4) {
    value /= 1024.0;
    unit++;
  }

  char out[24];

  if (unit == 0) {
    snprintf(out, sizeof(out), "%lu B",
             (unsigned long)bytes);
  } else {
    snprintf(out, sizeof(out), "%.2f %s",
             value, units[unit]);
  }

  return String(out);
}

// ------------------------------------------------------------
// FIND FOLDER GROUP
// ------------------------------------------------------------

static int8_t storageInfoFindGroup(const String &name) {
  for (uint8_t i = 0; i < storageInfoGroupCount; i++) {
    if (storageInfoGroups[i].name == name)
      return (int8_t)i;
  }

  return -1;
}

// ------------------------------------------------------------
// ADD FILE TO FOLDER GROUP
// ------------------------------------------------------------

static void storageInfoAddGroup(
  const String &name,
  uint64_t bytes) {

  int8_t idx = storageInfoFindGroup(name);

  if (idx >= 0) {
    storageInfoGroups[idx].bytes += bytes;
    return;
  }

  if (storageInfoGroupCount >= STORAGEINFO_MAX_GROUPS)
    return;

  storageInfoGroups[storageInfoGroupCount].name = name;
  storageInfoGroups[storageInfoGroupCount].bytes = bytes;

  storageInfoGroupCount++;
}

// ------------------------------------------------------------
// RECURSIVE DIRECTORY SCAN
// ------------------------------------------------------------

static uint64_t storageInfoScanDirectory(
  File dir,
  const String &topGroup,
  bool root) {

  uint64_t total = 0;

  while (true) {

    File entry = dir.openNextFile();

    if (!entry)
      break;

    String name = String(entry.name());

    if (entry.isDirectory()) {

      storageInfoDirectoryCount++;

      String group = root ? name : topGroup;

      uint64_t childBytes =
        storageInfoScanDirectory(entry, group, false);

      total += childBytes;

      entry.close();

    } else {

      uint64_t bytes = entry.size();

      total += bytes;

      storageInfoUsedBytes += bytes;
      storageInfoFileCount++;

      storageInfoAddGroup(
        topGroup.length() ? topGroup : String("(root files)"),
        bytes);

      entry.close();
    }
  }

  return total;
}

// ------------------------------------------------------------
// READ CARD CAPACITY
//
// Physical card capacity is not available through the Arduino SD library.
// ------------------------------------------------------------

static void storageInfoReadCapacity() {

  storageInfoCapacityAvailable = false;
  storageInfoTotalBytes = 0;
  storageInfoFreeBytes = 0;

  // Read the physical card size from the card itself (512-byte sectors).
  // The SD library's global object does not expose this, so a separate
  // driver instance is initialised on the same chip-select pin.
  Sd2Card card;
  if (!card.init(SPI_HALF_SPEED, SDCARD_SS_PIN)) return;

  uint32_t sectors = card.cardSize();
  if (sectors == 0) return;

  storageInfoTotalBytes = (uint64_t)sectors * 512ULL;

  // FREE is an estimate: total capacity minus the bytes of files that were
  // scanned. It does not count FAT free clusters.
  storageInfoFreeBytes = storageInfoTotalBytes >= storageInfoUsedBytes
                           ? storageInfoTotalBytes - storageInfoUsedBytes
                           : 0;
  storageInfoCapacityAvailable = true;
}

// ------------------------------------------------------------
// REFRESH STORAGE INFORMATION
// ------------------------------------------------------------

static void storageInfoRefresh() {

  storageInfoGroupCount = 0;

  storageInfoUsedBytes = 0;
  storageInfoTotalBytes = 0;
  storageInfoFreeBytes = 0;

  storageInfoFileCount = 0;
  storageInfoDirectoryCount = 0;

  storageInfoScroll = 0;

  storageInfoScanOk = false;
  storageInfoCapacityAvailable = false;

  if (!wioSdReady && !SD.begin(SDCARD_SS_PIN)) {
    return;
  }

  wioSdReady = true;

  File root = SD.open("/");

  if (!root)
    return;

  storageInfoScanDirectory(root, "", true);

  root.close();

  storageInfoScanOk = true;

  storageInfoReadCapacity();
}

// ------------------------------------------------------------
// DRAW STORAGE INFORMATION PAGE
// ------------------------------------------------------------

static void storageInfoDrawPage() {
  // Data is scanned once when the page is entered (commanderSettingsSelect
  // calls storageInfoRefresh). Re-scanning here reset the scroll position on
  // every A/C press, so the folder list could never be scrolled.

  beginPage("STORAGE INFORMATION", false);

  tft.fillRect(0, 66, 320, 144, C_BG);

  if (!storageInfoScanOk) {

    tft.setTextColor(C_RED, C_BG);

    tft.drawString(
      "Wio SD unavailable / scan failed", 8, 78, 1);

    tft.setTextColor(C_MUTED, C_BG);

    tft.drawString(
      "Insert a card and reopen this page.", 8, 94, 1);

    endPage();
    return;
  }

  // ----------------------------------------------------------
  // THREE-COLUMN CAPACITY DISPLAY
  // ----------------------------------------------------------

  const int16_t colX[] = { 54, 160, 266 };

  tft.setTextColor(C_MUTED, C_BG);

  tft.drawCentreString("TOTAL", colX[0], 68, 2);
  tft.setTextColor(C_AMBER, C_BG);
  tft.drawCentreString("USED", colX[1], 68, 2);
  tft.setTextColor(C_GREEN, C_BG);
  tft.drawCentreString("FREE", colX[2], 68, 2);

  tft.setTextColor(C_TEXT, C_BG);

  String totalText = storageInfoCapacityAvailable
                       ? storageInfoFormatBytes(storageInfoTotalBytes)
                       : "--";

  String usedText =
    storageInfoFormatBytes(storageInfoUsedBytes);

  String freeText = storageInfoCapacityAvailable
                      ? storageInfoFormatBytes(storageInfoFreeBytes)
                      : "--";

  tft.drawCentreString(totalText, colX[0], 88, 2);
  tft.drawCentreString(usedText, colX[1], 88, 2);
  tft.drawCentreString(freeText, colX[2], 88, 2);

  // ----------------------------------------------------------
  // STORAGE UTILIZATION BAR
  // ----------------------------------------------------------

  tft.setTextColor(C_GREEN, C_BG);

  tft.drawString("SCANNED FILE USAGE", 8, 111, 1);

  if (storageInfoCapacityAvailable && storageInfoTotalBytes > 0) {

    double pct =
      100.0 * (double)storageInfoUsedBytes / (double)storageInfoTotalBytes;

    if (pct > 100.0)
      pct = 100.0;

    char percentage[16];

    snprintf(percentage, sizeof(percentage),
             "%.1f%%", pct);

    tft.drawRightString(percentage, 312, 111, 1);

    tft.drawRect(8, 123, 304, 8, C_MUTED);

    int barWidth = (int)(302.0 * pct / 100.0);

    if (barWidth > 0) {
      tft.fillRect(9, 124, barWidth, 6, C_AMBER);
    }

  } else {

    tft.drawString(
      "Card capacity unavailable", 8, 123, 1);
  }

  // ----------------------------------------------------------
  // FOLDER INFORMATION
  // ----------------------------------------------------------

  tft.setTextColor(C_TEXT, C_BG);

  tft.drawString("FOLDER USAGE", 8, 140, 2);

  tft.setTextColor(C_MUTED, C_BG);

  String counts =
    String("Files: ") + storageInfoFileCount + " Folders: " + storageInfoDirectoryCount;

  tft.drawRightString(counts, 312, 141, 2);

  // ----------------------------------------------------------
  // SCROLLING FOLDER LIST
  // ----------------------------------------------------------

  uint8_t maxScroll =
    storageInfoGroupCount > STORAGEINFO_VISIBLE_ROWS
      ? storageInfoGroupCount - STORAGEINFO_VISIBLE_ROWS
      : 0;

  if (storageInfoScroll > maxScroll)
    storageInfoScroll = maxScroll;

  for (uint8_t row = 0;
       row < STORAGEINFO_VISIBLE_ROWS;
       row++) {

    uint8_t idx = storageInfoScroll + row;

    if (idx >= storageInfoGroupCount)
      break;

    String line = storageInfoGroups[idx].name;

    if (line.length() > 14)
      line = line.substring(0, 14);

    line += ": ";

    line += storageInfoFormatBytes(
      storageInfoGroups[idx].bytes);

    if (storageInfoUsedBytes > 0) {

      double pct =
        100.0 * (double)storageInfoGroups[idx].bytes / (double)storageInfoUsedBytes;
      char p[12];
      snprintf(p, sizeof(p), " %.1f%%", pct);
      line += p;
    }
    tft.setTextColor(C_TEXT, C_BG);
    tft.drawString(line, 8, 180 + row * 9, 2);
  }
  endPage();
}
// ------------------------------------------------------------
// NAVIGATION
// ------------------------------------------------------------

static bool storageInfoNavigate(int direction) {

  uint8_t maxScroll =
    storageInfoGroupCount > STORAGEINFO_VISIBLE_ROWS
      ? storageInfoGroupCount - STORAGEINFO_VISIBLE_ROWS
      : 0;

  if (direction > 0 && storageInfoScroll < maxScroll) {
    storageInfoScroll++;
  } else if (direction < 0 && storageInfoScroll > 0) {
    storageInfoScroll--;
  }

  screenDirty = true;
  navigationOnlyDirty = false;

  return true;
}

#endif  // COMMANDER_STORAGEINFO_HPP
