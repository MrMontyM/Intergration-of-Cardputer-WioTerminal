#ifndef COMMANDER_CONFIG_D_HPP
#define COMMANDER_CONFIG_D_HPP

// Shared settings for the existing on-device text editor. The editor reads
// /config.d and writes a verified edited copy (/config.d.edited), preserving
// the original until a deliberate replacement workflow is specified.
static const uint16_t COMMANDER_CONFIG_EDIT_LIMIT = 2048;
static const char COMMANDER_CONFIG_D_PATH[] = "/config.d";

#endif // COMMANDER_CONFIG_D_HPP
