#include "Navigation.h"

// Identify screens whose rows depend on the saved key count.
bool isKeyList(Screen screen) {
  return screen == Screen::RfidEmulate || screen == Screen::IButtonEmulate ||
         screen == Screen::RfidWrite || screen == Screen::IButtonWrite;
}

// Select the key family for the current menu or list.
bool isRfid(Screen screen) {
  return screen == Screen::RfidMenu || screen == Screen::RfidEmulate ||
         screen == Screen::RfidWrite;
}

// Include Back after the last key and give idle a single cursor position.
uint8_t Navigation::rowCount(uint8_t keyCount) const {
  if (screen == Screen::Idle) return 1;
  return isKeyList(screen) ? keyCount + 1 : menuRows;
}

// Wrap at either end and scroll only when the cursor leaves the visible rows.
void Navigation::move(Direction direction, uint8_t rowCount) {
  if (direction == Direction::None) return;
  const uint8_t last = rowCount - 1;
  if (direction == Direction::Up) {
    cursor = cursor > 0 ? cursor - 1 : last;
  } else {
    cursor = cursor < last ? cursor + 1 : 0;
  }
  if (cursor >= offset + visibleRows) offset = cursor - visibleRows + 1;
  if (cursor < offset) offset = cursor;
}

// Reset the cursor and viewport on every screen transition, including Back.
void Navigation::open(Screen next) {
  screen = next;
  cursor = 0;
  offset = 0;
}

// Resolve OK into a screen transition or return an action for the main loop.
Action Navigation::enter(uint8_t rowCount) {
  switch (screen) {
    case Screen::Idle:
      open(Screen::Main);
      break;
    case Screen::Main:
      switch (cursor) {
        case 0: open(Screen::RfidMenu); break;
        case 1: open(Screen::IButtonMenu); break;
        case 2: open(Screen::Utilities); break;
        default: open(Screen::Idle); break;
      }
      break;
    case Screen::RfidMenu:
    case Screen::IButtonMenu: {
      const bool rfid = isRfid(screen);
      switch (cursor) {
        case 0: return Action::Read;
        case 1: open(rfid ? Screen::RfidEmulate : Screen::IButtonEmulate); break;
        case 2: open(rfid ? Screen::RfidWrite : Screen::IButtonWrite); break;
        default: open(Screen::Main); break;
      }
      break;
    }
    case Screen::RfidEmulate:
    case Screen::IButtonEmulate:
    case Screen::RfidWrite:
    case Screen::IButtonWrite:
      if (cursor != rowCount - 1) {
        return screen == Screen::RfidEmulate || screen == Screen::IButtonEmulate
            ? Action::Emulate : Action::Write;
      }
      open(isRfid(screen) ? Screen::RfidMenu : Screen::IButtonMenu);
      break;
    case Screen::Utilities:
      switch (cursor) {
        case 0: return Action::ClearAll;
        case 1: return Action::ClearRfid;
        case 2: return Action::ClearIButton;
        default: open(Screen::Main); break;
      }
      break;
  }
  return Action::None;
}
