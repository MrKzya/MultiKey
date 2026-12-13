#include "Display.h"

#include <U8g2lib.h>
#include <Wire.h>
#include "KeyStore.h"

namespace {

U8G2_SSD1306_128X64_NONAME_1_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

constexpr uint8_t displayWidth = 128;
constexpr uint8_t titleY = 4;
constexpr uint8_t dividerY = 15;
constexpr uint8_t footerY = 54;
constexpr uint8_t menuY = 20;
constexpr uint8_t menuPitch = 11;
constexpr uint8_t menuTextX = 12;
constexpr uint8_t scrollTop = 18;
constexpr uint8_t scrollTravel = 35;
constexpr uint8_t bytePitch = 18;

char text[sizeof("[Clear RFID keys]")];
static_assert(sizeof(text) >= keyNameSize, "Menu buffer must fit saved key names");

const char rfidMenuItem[] PROGMEM = "RFID 125kHz";
const char iButtonMenuItem[] PROGMEM = "iButton";
const char utilsMenuItem[] PROGMEM = "Utils";
const char backItem[] PROGMEM = "Back";
const char readItem[] PROGMEM = "Read";
const char emulateItem[] PROGMEM = "Emulate";
const char writeItem[] PROGMEM = "Write";
const char clearAllItem[] PROGMEM = "[Clear EEPROM]";
const char clearRfidItem[] PROGMEM = "[Clear RFID keys]";
const char clearIButtonItem[] PROGMEM = "[Clear iBut keys]";
const char* const mainItems[menuRows] PROGMEM = {rfidMenuItem, iButtonMenuItem, utilsMenuItem, backItem};
const char* const subItems[menuRows] PROGMEM = {readItem, emulateItem, writeItem, backItem};
const char* const utilityItems[menuRows] PROGMEM = {clearAllItem, clearRfidItem, clearIButtonItem, backItem};

// Keep fixed menu titles in flash alongside the item labels.
PGM_P menuTitle(Screen screen) {
  switch (screen) {
    case Screen::Main: return PSTR("Main Menu");
    case Screen::RfidMenu: return PSTR("RFID Menu");
    case Screen::IButtonMenu: return PSTR("iButton Menu");
    case Screen::RfidEmulate: return PSTR("Emulate RFID");
    case Screen::IButtonEmulate: return PSTR("Emulate iButton");
    case Screen::RfidWrite: return PSTR("Write RFID");
    case Screen::IButtonWrite: return PSTR("Write iButton");
    case Screen::Utilities: return PSTR("Utilities");
    case Screen::Idle: return PSTR("MultiKey");
  }
  return nullptr;
}

// Center using the configured font's measured width.
void centered(uint8_t y, const char* value) {
  const int width = display.getStrWidth(value);
  display.drawStr((displayWidth - width) / 2, y, value);
}

// Stage one flash string in RAM for U8g2's string API.
void centeredFlash(uint8_t y, PGM_P value) {
  strlcpy_P(text, value, sizeof(text));
  centered(y, text);
}

// Reuse the scratch buffer for labels with fixed positions.
void drawFlash(uint8_t x, uint8_t y, PGM_P value) {
  strlcpy_P(text, value, sizeof(text));
  display.drawStr(x, y, text);
}

// Draw the fixed boundary between the title and content.
void divider() {
  display.drawLine(0, dividerY, displayWidth - 1, dividerY);
}

// Use the same title placement on menus and operation screens.
void header(PGM_P title) {
  centeredFlash(titleY, title);
  divider();
}

// Convert a nibble without storing a lookup table in SRAM.
char hexDigit(uint8_t digit) {
  return digit < 10 ? '0' + digit : 'A' + digit - 10;
}

// Draw two uppercase digits with leading zeros.
void hexByte(uint8_t value, uint8_t x, uint8_t y) {
  const char hex[] = {hexDigit(value >> 4), hexDigit(value & 0x0F), '\0'};
  display.drawStr(x, y, hex);
}

// Draw the five displayed bytes in their original order.
void rfidRow(uint64_t id, uint8_t y) {
  constexpr uint8_t uidBytes = 5;
  for (uint8_t i = 0; i < uidBytes; ++i) {
    hexByte(id >> ((uidBytes - 1 - i) * 8), 20 + i * bytePitch, y);
  }
}

// Fit the eight bytes into two groups of four.
void iButtonRows(const uint8_t* id, uint8_t firstY, uint8_t secondY) {
  constexpr uint8_t bytesPerRow = 4;
  for (uint8_t column = 0; column < bytesPerRow; ++column) {
    hexByte(id[column], 28 + column * bytePitch, firstY);
  }
  for (uint8_t column = 0; column < bytesPerRow; ++column) {
    hexByte(id[bytesPerRow + column], 28 + column * bytePitch, secondY);
  }
}

// Keep the read-screen footer aligned across both key families.
void retryAndSave(bool saved) {
  drawFlash(0, footerY, PSTR("< Retry"));
  drawFlash(80, footerY, saved ? PSTR("[Saved]") : PSTR("Save >"));
}

// Paint the startup screen for the current page.
void idlePage(PGM_P title) {
  drawFlash(0, titleY, PSTR("vOm1"));
  header(title);
  centeredFlash(30, PSTR("ostorozhno-modern"));
  centeredFlash(45, PSTR("Press OK btn"));
}

// Paint the visible rows and scale the thumb over the full list.
void menuPage(const Navigation& nav, uint8_t count, bool keyList,
              const char* const* items, PGM_P title, bool rfid) {
  header(title);
  for (uint8_t row = 0; row < visibleRows; ++row) {
    const uint8_t index = nav.offset + row;
    if (index >= count) break;

    const uint8_t y = menuY + row * menuPitch;
    const bool selected = index == nav.cursor;
    if (selected) drawFlash(0, y, PSTR(">"));
    if (!keyList) {
      drawFlash(menuTextX, y, static_cast<PGM_P>(pgm_read_ptr(&items[index])));
    } else if (index == count - 1) {
      drawFlash(menuTextX, y, backItem);
    } else {
      loadKeyName(rfid, index, text);
      display.drawStr(menuTextX, y, text);
    }
    if (selected) display.drawFrame(10, y - 2, 106, 13);
  }
  display.drawLine(122, scrollTop, 122, 62);
  if (count > 1) {
    const uint8_t barY = scrollTop + (nav.cursor * scrollTravel) / (count - 1);
    display.drawFrame(119, barY, 7, 10);
  }
}

}  // namespace

// Set the original font and use top-aligned text coordinates.
void initDisplay() {
  display.begin();
  display.setFontPosTop();
  display.setFont(u8g2_font_6x10_tr);
}

// Render a stable navigation state across all eight page passes.
void drawNavigation(const Navigation& nav) {
  const bool keyList = isKeyList(nav.screen);
  const bool rfid = isRfid(nav.screen);
  const uint8_t count = nav.rowCount(keyCount(rfid));
  const char* const* items = subItems;
  if (nav.screen == Screen::Main) items = mainItems;
  if (nav.screen == Screen::Utilities) items = utilityItems;
  PGM_P title = menuTitle(nav.screen);

  display.firstPage();
  do {
    if (nav.screen == Screen::Idle) idlePage(title);
    else menuPage(nav, count, keyList, items, title, rfid);
  } while (display.nextPage());
}

// Operation screens

// Share the page loop for status screens with one or two centered lines.
void showMessage(PGM_P line, uint8_t y, PGM_P second, uint8_t secondY) {
  display.firstPage();
  do {
    centeredFlash(y, line);
    if (second) centeredFlash(secondY, second);
  } while (display.nextPage());
}

// Show the read prompt until a result is available, then offer Retry and Save.
void showRfidRead(bool found, bool saved, uint64_t id) {
  display.firstPage();
  do {
    header(PSTR("Read RFID"));
    if (found) {
      centeredFlash(22, PSTR("Key Found!"));
      rfidRow(id, 36);
      display.drawFrame(10, 34, 108, 12);
      retryAndSave(saved);
    } else {
      centeredFlash(30, PSTR("Bring Key..."));
      centeredFlash(footerY, PSTR("Press OK to exit"));
    }
  } while (display.nextPage());
}

// Share the selected-key layout between emulation and writing.
void showRfidTarget(bool emulate, const char* name, uint64_t id) {
  display.firstPage();
  do {
    header(emulate ? PSTR("RFID Emulation") : PSTR("Ready to Write"));
    centered(18, name);
    rfidRow(id, 35);
    centeredFlash(footerY, emulate ? PSTR("Press OK to stop") : PSTR("Hold Tag..."));
    if (emulate) display.drawFrame(16, 33, 96, 14);
  } while (display.nextPage());
}

// Show the verification result and any ID read back.
void showRfidWriteResult(bool verified, uint64_t id) {
  display.firstPage();
  do {
    centeredFlash(titleY, verified ? PSTR("Write SUCCESS!") : PSTR("Write FAILED!"));
    if (verified || id != 0) rfidRow(id, 30);
    else centeredFlash(30, PSTR("No Data"));
    if (verified) centeredFlash(50, PSTR("[ OK ]"));
    else centeredFlash(48, PSTR("Retrying..."));
    divider();
  } while (display.nextPage());
}

// Use a null ID for the waiting screen and a byte array for the result.
void showIButtonRead(const uint8_t* id, bool saved) {
  display.firstPage();
  do {
    header(PSTR("Read iButton"));
    if (id) {
      iButtonRows(id, 25, 38);
      retryAndSave(saved);
    } else {
      centeredFlash(30, PSTR("Attach Key..."));
    }
  } while (display.nextPage());
}

// Show the selected name and bytes before polling starts.
void showIButtonEmulation(const char* name, const uint8_t* id) {
  display.firstPage();
  do {
    header(PSTR("iButton Emul"));
    centered(18, name);
    iButtonRows(id, 30, 40);
    centeredFlash(footerY, PSTR("Press OK to stop"));
  } while (display.nextPage());
}

// Present the selected key and cancellation prompt before polling.
void showIButtonWritePrompt(const char* name) {
  display.firstPage();
  do {
    header(PSTR("Auto Write..."));
    centered(18, name);
    centeredFlash(35, PSTR("Attach BLANK key"));
    centeredFlash(footerY, PSTR("OK to Cancel"));
  } while (display.nextPage());
}

// Show the written bytes on success and the retry message on failure.
void showIButtonWriteResult(bool success, const uint8_t* id) {
  if (!success) {
    showMessage(PSTR("WRITE FAILED"), 25, PSTR("Retrying..."), 45);
    return;
  }
  display.firstPage();
  do {
    header(PSTR("SUCCESS!"));
    iButtonRows(id, 25, 38);
    centeredFlash(footerY, PSTR("Press OK to exit"));
  } while (display.nextPage());
}

// Name the affected key family before asking for confirmation.
void showClearConfirmation(Action action) {
  PGM_P title = PSTR("Clear EEPROM");
  if (action == Action::ClearRfid) title = PSTR("Clear RFID keys");
  if (action == Action::ClearIButton) title = PSTR("Clear iBut keys");
  display.firstPage();
  do {
    header(title);
    centeredFlash(30, PSTR("Down -> CONFIRM"));
    centeredFlash(50, PSTR("OK -> CANCEL"));
  } while (display.nextPage());
}

// Select the acknowledgement for the completed clear action.
void showCleared(Action action) {
  PGM_P result = PSTR("ALL CLEARED!");
  if (action == Action::ClearRfid) result = PSTR("RFID CLEARED!");
  if (action == Action::ClearIButton) result = PSTR("iButton CLEARED!");
  showMessage(result, 25);
}
