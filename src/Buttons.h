#pragma once

#include "Navigation.h"

constexpr uint8_t btnUp = 4;
constexpr uint8_t btnOk = 3;
constexpr uint8_t btnDown = 8;

struct ButtonLevels {
  bool up;
  bool ok;
  bool down;
};

void initButtons();
ButtonLevels readButtons();

class ButtonState {
public:
  // Gate held Up and Down with unsigned elapsed time. Up wins ties.
  Direction direction(ButtonLevels levels, uint32_t now) const {
    if (now - lastPress_ <= repeatDelayMs) return Direction::None;
    if (levels.up) return Direction::Up;
    return levels.down ? Direction::Down : Direction::None;
  }

  // Start the repeat interval from the accepted movement.
  void didMove(uint32_t now) { lastPress_ = now; }

  // Accept OK once per sampled press.
  bool newOk(ButtonLevels levels) const { return levels.ok && !okHeld_; }
  // Latch OK and retain the original repeat timing after an action.
  void didEnter(uint32_t now) {
    okHeld_ = true;
    lastPress_ = now + afterOkOffsetMs;
  }

  // Arm the next OK press once the switch is released.
  void releaseOk() { okHeld_ = false; }

private:
  static constexpr uint32_t repeatDelayMs = 150;
  static constexpr uint32_t afterOkOffsetMs = 200;

  uint32_t lastPress_ = 0;
  bool okHeld_ = false;
};
