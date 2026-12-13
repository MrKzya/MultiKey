#pragma once

#include <stdint.h>

constexpr uint8_t savedKeyLimit = 50;
constexpr uint8_t keyNameSize = sizeof("Saved RFID 50");

void initEEPROM();
uint8_t keyCount(bool rfid);
void loadKeyName(bool rfid, uint8_t index, char* name);
uint64_t loadKey(bool rfid, uint8_t index);
void saveToEEPROM(bool rfid, uint8_t* data8, uint64_t id64);
void clearKeyCount(bool rfid);
