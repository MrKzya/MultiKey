#include <Arduino.h>

#include "Buttons.h"
#include "Display.h"
#include "KeyStore.h"
#include "Navigation.h"
#include "Operations.h"

namespace {

Navigation navigation{Screen::Idle, 0, 0};
ButtonState buttons;
bool needsRefresh = true;

// Handle confirmation and acknowledgement for all three utility actions.
void clearKeys(Action action) {
  // The confirmation screen reacts to the same button levels
  showClearConfirmation(action);
  while (true) {
    if (!digitalRead(btnOk)) {
      delay(200);
      return;
    }
    if (!digitalRead(btnDown)) {
      if (action != Action::ClearRfid) clearKeyCount(false);
      if (action != Action::ClearIButton) clearKeyCount(true);
      showCleared(action);
      while (!digitalRead(btnOk)) delay(10);
      while (digitalRead(btnOk)) delay(10);
      return;
    }
  }
}

// Dispatch menu selections while keeping hardware calls out of Navigation.
void runAction(Action action, bool rfid, uint8_t index) {
  switch (action) {
    case Action::None: break;
    case Action::Read:
      if (rfid) runRFIDRead();
      else runiButtonRead();
      break;
    case Action::Emulate:
      if (rfid) runRFIDEmulation(index);
      else runiButtonEmulation(index);
      break;
    case Action::Write:
      if (rfid) runRFIDWrite(index);
      else runiButtonWrite(index);
      break;
    case Action::ClearAll:
    case Action::ClearRfid:
    case Action::ClearIButton:
      clearKeys(action);
      break;
  }
}

}

// Initialize peripherals and load the saved key counts before drawing.
void setup() {
  initDisplay();
  initOperationPins();
  initButtons();
  initEEPROM();
}

// Process one button sample and redraw only after input or a state change.
void loop() {
  const ButtonLevels levels = readButtons();
  const bool rfid = isRfid(navigation.screen);
  const uint8_t rows = navigation.rowCount(keyCount(rfid));
  const Direction direction = buttons.direction(levels, millis());
  if (direction != Direction::None) {
    navigation.move(direction, rows);
    needsRefresh = true;
    buttons.didMove(millis());
  }

  if (buttons.newOk(levels)) {
    const Action action = navigation.enter(rows);
    runAction(action, rfid, navigation.cursor);
    needsRefresh = true;
    buttons.didEnter(millis());
  } else if (!levels.ok) {
    buttons.releaseOk();
  }

  if (needsRefresh) {
    drawNavigation(navigation);
    needsRefresh = false;
  }
}
