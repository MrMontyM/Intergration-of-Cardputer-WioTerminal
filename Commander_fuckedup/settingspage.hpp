
#ifndef COMMANDER_SETTINGSPAGE_HPP
#define COMMANDER_SETTINGSPAGE_HPP

#include "bandwidth.hpp"
#include "storageinfo.hpp"
#include "commander_config_d.hpp"

// Settings menu item identifiers.
// Keep these in the same order as the menu labels below.
// New items should be inserted before COMMANDER_SETTINGS_BACK.

enum CommanderSettingsItem : uint8_t {
  COMMANDER_SETTINGS_UART_BANDWIDTH = 0,
  COMMANDER_SETTINGS_TEXT_SIZE,
  COMMANDER_SETTINGS_SCREEN_BRIGHTNESS,
  COMMANDER_SETTINGS_STORAGE_INFORMATION,
  COMMANDER_SETTINGS_CONFIG_D,
  COMMANDER_SETTINGS_SD_EXPLORER,
  COMMANDER_SETTINGS_BACK
};


void commanderDrawSettingsMenu() {
  beginPage("SETTINGS", false);

  String zoomLabel = "Text size: " + String(textSizeLevel) + " / 3";

  const char *items[] = {
    "UART bandwidth",
    zoomLabel.c_str(),
    "Screen brightness",
    "Storage information",
    "Commander config.d",
    "SD file explorer",
    "Back"
  };

  const uint8_t itemCount = sizeof(items) / sizeof(items[0]);

  drawMenuRows(items, itemCount, settingsIndex);

  endPage();
}


enum CommanderSettingsView : uint8_t {
  SETTINGS_VIEW_MENU = 0,
  SETTINGS_VIEW_BANDWIDTH,
  SETTINGS_VIEW_STORAGE
};

static CommanderSettingsView commanderSettingsView = SETTINGS_VIEW_MENU;


static bool commanderSettingsDraw(uint8_t page) {
  if (page != PAGE_SETTINGS) return false;

  if (commanderSettingsView == SETTINGS_VIEW_BANDWIDTH) {
    commanderDrawBandwidthPage();
  }
  else if (commanderSettingsView == SETTINGS_VIEW_STORAGE) {
    storageInfoDrawPage();
  }
  else {
    return false;
  }

  return true;
}


static bool commanderSettingsSelect(uint8_t page, uint8_t index) {
  if (page != PAGE_SETTINGS) return false;

  if (commanderSettingsView != SETTINGS_VIEW_MENU) {
    commanderSettingsView = SETTINGS_VIEW_MENU;  // B returns to Settings.
    screenDirty = true;
    navigationOnlyDirty = false;
    return true;
  }

  if (index == COMMANDER_SETTINGS_UART_BANDWIDTH) {
    commanderBandwidthScroll = 0;
    commanderSettingsView = SETTINGS_VIEW_BANDWIDTH;
  }
  else if (index == COMMANDER_SETTINGS_STORAGE_INFORMATION) {
    storageInfoRefresh();
    commanderSettingsView = SETTINGS_VIEW_STORAGE;
  }
  else {
    return false;
  }

  screenDirty = true;
  navigationOnlyDirty = false;

  return true;
}


static bool commanderSettingsNavigate(uint8_t page, int direction) {
  if (page != PAGE_SETTINGS ||
      commanderSettingsView == SETTINGS_VIEW_MENU) {
    return false;
  }

  if (commanderSettingsView == SETTINGS_VIEW_BANDWIDTH) {
    return commanderBandwidthNavigate(direction);
  }

  if (commanderSettingsView == SETTINGS_VIEW_STORAGE) {
    return storageInfoNavigate(direction);
  }

  return false;
}


bool commanderSettingsSubpageActive() {
  return commanderSettingsView != SETTINGS_VIEW_MENU;
}


#endif  // COMMANDER_SETTINGSPAGE_HPP
