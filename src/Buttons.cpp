#include "Buttons.h"

#include <Arduino.h>

// Use the internal pull-ups for the active-low switches.
void initButtons() {
  pinMode(btnUp, INPUT_PULLUP);
  pinMode(btnOk, INPUT_PULLUP);
  pinMode(btnDown, INPUT_PULLUP);
}

// Sample Up, OK, and Down once per menu iteration.
ButtonLevels readButtons() {
  return {!digitalRead(btnUp), !digitalRead(btnOk), !digitalRead(btnDown)};
}
