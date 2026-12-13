#include "KeyStore.h"

#include <EEPROM.h>
#include <avr/pgmspace.h>
#include <stdlib.h>

namespace {

constexpr uint8_t magicAddress = 0;
constexpr uint8_t magicValue = 0x55;
constexpr uint8_t iButtonCountAddress = 2;
constexpr uint8_t rfidCountAddress = 3;
constexpr int iButtonStart = 10;
constexpr int rfidStart = 420;
constexpr uint8_t recordSize = 8;

static_assert(iButtonStart + savedKeyLimit * recordSize <= rfidStart,
              "EEPROM key ranges overlap");
static_assert(rfidStart + savedKeyLimit * recordSize <= E2END + 1,
              "EEPROM key range exceeds the target capacity");

struct KeyData {
  const char* name;
  uint64_t id;
};

const char universalName[] PROGMEM = "Universal";
const char ffffName[] PROGMEM = "FFFF";
const KeyData rfidKeys[] PROGMEM = {{universalName, 0xFFFFFFFFFF}};
const KeyData iButtonKeys[] PROGMEM = {{ffffName, 0x01FFFFFFFFFFFF2F}};

uint8_t savedRfidCount;
uint8_t savedIButtonCount;

// Count the entries in the selected flash table.
uint8_t builtInCount(bool rfid) {
  return rfid ? sizeof(rfidKeys) / sizeof(rfidKeys[0])
              : sizeof(iButtonKeys) / sizeof(iButtonKeys[0]);
}

// Locate a built-in record without copying it from flash.
const KeyData* builtInKey(bool rfid, uint8_t index) {
  return rfid ? &rfidKeys[index] : &iButtonKeys[index];
}

// Locate the persistent length for the selected key family.
uint8_t countAddress(bool rfid) {
  return rfid ? rfidCountAddress : iButtonCountAddress;
}

// Translate a zero-based slot into the original EEPROM layout.
int recordAddress(bool rfid, uint8_t slot) {
  return (rfid ? rfidStart : iButtonStart) + slot * recordSize;
}

// Treat an invalid length as empty to keep navigation within the partition.
uint8_t readSavedCount(bool rfid) {
  const uint8_t stored = EEPROM.read(countAddress(rfid));
  return stored <= savedKeyLimit ? stored : 0;
}

}  // namespace

// Write the signature last so an interrupted initialization can be repeated.
void initEEPROM() {
  if (EEPROM.read(magicAddress) != magicValue) {
    EEPROM.write(iButtonCountAddress, 0);
    EEPROM.write(rfidCountAddress, 0);
    EEPROM.write(magicAddress, magicValue);
  }
  savedIButtonCount = readSavedCount(false);
  savedRfidCount = readSavedCount(true);
}

// Combine the built-in entries and saved records for the list.
uint8_t keyCount(bool rfid) {
  return builtInCount(rfid) + (rfid ? savedRfidCount : savedIButtonCount);
}

// Generate the label without reading a saved ID on every display page.
void loadKeyName(bool rfid, uint8_t index, char* name) {
  const uint8_t builtIn = builtInCount(rfid);
  if (index < builtIn) {
    strcpy_P(name, static_cast<PGM_P>(pgm_read_ptr(&builtInKey(rfid, index)->name)));
    return;
  }
  strcpy_P(name, rfid ? PSTR("Saved RFID ") : PSTR("Saved Key "));
  const uint8_t prefixSize = rfid ? sizeof("Saved RFID ") - 1 : sizeof("Saved Key ") - 1;
  utoa(index - builtIn + 1, name + prefixSize, 10);
}

// Read an ID when an operation needs its bytes.
uint64_t loadKey(bool rfid, uint8_t index) {
  const uint8_t builtIn = builtInCount(rfid);
  uint64_t id = 0;
  if (index < builtIn) {
    memcpy_P(&id, &builtInKey(rfid, index)->id, sizeof(id));
    return id;
  }
  const int address = recordAddress(rfid, index - builtIn);
  for (uint8_t i = 0; i < recordSize; ++i) {
    id = (id << 8) | EEPROM.read(address + i);
  }
  return id;
}

// Append a record before publishing its new count.
void saveToEEPROM(bool rfid, uint8_t* data8, uint64_t id64) {
  const uint8_t counter = countAddress(rfid);
  const uint8_t slot = EEPROM.read(counter);
  if (slot >= savedKeyLimit) return;

  const int address = recordAddress(rfid, slot);
  if (rfid) {
    for (uint8_t i = 0; i < recordSize; ++i) {
      EEPROM.put(address + i, static_cast<uint8_t>(id64 >> ((recordSize - 1 - i) * 8)));
    }
  } else {
    for (uint8_t i = 0; i < recordSize; ++i) {
      EEPROM.put(address + i, data8[i]);
    }
  }
  EEPROM.write(counter, slot + 1);
  (rfid ? savedRfidCount : savedIButtonCount) = slot + 1;
}

// Hide saved records by resetting the count and leaving their bytes in place.
void clearKeyCount(bool rfid) {
  EEPROM.write(countAddress(rfid), 0);
  (rfid ? savedRfidCount : savedIButtonCount) = 0;
}
