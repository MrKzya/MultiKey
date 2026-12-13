#pragma once

#include <stdint.h>

enum class Screen : uint8_t {
  Idle,
  Main,
  RfidMenu,
  IButtonMenu,
  RfidEmulate,
  IButtonEmulate,
  RfidWrite,
  IButtonWrite,
  Utilities
};

enum class Direction : uint8_t { None, Up, Down };
enum class Action : uint8_t { None, Read, Emulate, Write, ClearAll, ClearRfid, ClearIButton };

constexpr uint8_t visibleRows = 4;
constexpr uint8_t menuRows = 4;

bool isKeyList(Screen screen);
bool isRfid(Screen screen);

struct Navigation {
  Screen screen;
  uint8_t cursor;
  uint8_t offset;

  uint8_t rowCount(uint8_t keyCount) const;
  void move(Direction direction, uint8_t rowCount);
  Action enter(uint8_t rowCount);

private:
  void open(Screen next);
};
