#include <assert.h>

#include "Buttons.h"
#include "Navigation.h"

namespace {

// Exercise command dispatch and cursor reset across the screen graph.
void checkTransitions() {
  struct Transition {
    Screen from;
    uint8_t row;
    Screen to;
    Action action;
  };

  const Transition transitions[] = {
    {Screen::Idle, 0, Screen::Main, Action::None},
    {Screen::Main, 0, Screen::RfidMenu, Action::None},
    {Screen::Main, 1, Screen::IButtonMenu, Action::None},
    {Screen::Main, 2, Screen::Utilities, Action::None},
    {Screen::Main, 3, Screen::Idle, Action::None},
    {Screen::RfidMenu, 0, Screen::RfidMenu, Action::Read},
    {Screen::RfidMenu, 1, Screen::RfidEmulate, Action::None},
    {Screen::RfidMenu, 2, Screen::RfidWrite, Action::None},
    {Screen::RfidMenu, 3, Screen::Main, Action::None},
    {Screen::IButtonMenu, 0, Screen::IButtonMenu, Action::Read},
    {Screen::IButtonMenu, 1, Screen::IButtonEmulate, Action::None},
    {Screen::IButtonMenu, 2, Screen::IButtonWrite, Action::None},
    {Screen::IButtonMenu, 3, Screen::Main, Action::None},
    {Screen::RfidEmulate, 0, Screen::RfidEmulate, Action::Emulate},
    {Screen::RfidEmulate, 5, Screen::RfidEmulate, Action::Emulate},
    {Screen::RfidEmulate, 6, Screen::RfidMenu, Action::None},
    {Screen::IButtonEmulate, 0, Screen::IButtonEmulate, Action::Emulate},
    {Screen::IButtonEmulate, 5, Screen::IButtonEmulate, Action::Emulate},
    {Screen::IButtonEmulate, 6, Screen::IButtonMenu, Action::None},
    {Screen::RfidWrite, 0, Screen::RfidWrite, Action::Write},
    {Screen::RfidWrite, 5, Screen::RfidWrite, Action::Write},
    {Screen::RfidWrite, 6, Screen::RfidMenu, Action::None},
    {Screen::IButtonWrite, 0, Screen::IButtonWrite, Action::Write},
    {Screen::IButtonWrite, 5, Screen::IButtonWrite, Action::Write},
    {Screen::IButtonWrite, 6, Screen::IButtonMenu, Action::None},
    {Screen::Utilities, 0, Screen::Utilities, Action::ClearAll},
    {Screen::Utilities, 1, Screen::Utilities, Action::ClearRfid},
    {Screen::Utilities, 2, Screen::Utilities, Action::ClearIButton},
    {Screen::Utilities, 3, Screen::Main, Action::None}
  };

  for (const Transition& transition : transitions) {
    Navigation nav{transition.from, 0, 0};
    const uint8_t rows = nav.rowCount(6);
    for (uint8_t row = 0; row < transition.row; ++row) nav.move(Direction::Down, rows);
    const uint8_t offset = nav.offset;
    assert(nav.enter(rows) == transition.action);
    assert(nav.screen == transition.to);
    assert(nav.cursor == (transition.from == transition.to ? transition.row : 0));
    assert(nav.offset == (transition.from == transition.to ? offset : 0));
  }
}

// Check wrapping and scrolling across every supported list length.
void checkViewport() {
  Navigation idle{Screen::Idle, 0, 0};
  assert(idle.rowCount(51) == 1);
  idle.move(Direction::Up, 1);
  idle.move(Direction::Down, 1);
  assert(idle.cursor == 0 && idle.offset == 0);

  Navigation nav{Screen::RfidEmulate, 0, 0};
  assert(nav.rowCount(1) == 2);
  assert(nav.rowCount(51) == 52);

  for (uint8_t keys = 1; keys <= 51; ++keys) {
    const uint8_t rows = nav.rowCount(keys);
    for (uint8_t row = 1; row < rows; ++row) {
      nav.move(Direction::Down, rows);
      assert(nav.cursor == row);
      assert(nav.offset == (row < 4 ? 0 : row - 3));
    }
    nav.move(Direction::Down, rows);
    assert(nav.cursor == 0 && nav.offset == 0);
    nav.move(Direction::Up, rows);
    assert(nav.cursor == keys);
    assert(nav.offset == (keys < 4 ? 0 : keys - 3));
    for (uint8_t row = keys; row > 0; --row) {
      nav.move(Direction::Up, rows);
      assert(nav.cursor == row - 1);
      assert(nav.offset == (keys < 4 || row < 2 ? 0 :
                            row - 1 < keys - 3 ? row - 1 : keys - 3));
    }
    nav.move(Direction::None, rows);
    assert(nav.cursor == 0 && nav.offset == 0);
  }
  assert((Navigation{Screen::Main, 0, 0}.rowCount(51) == 4));
}

// Cover repeat boundaries, rollover, and simultaneous input.
void checkButtons() {
  constexpr ButtonLevels up{true, false, false};
  constexpr ButtonLevels down{false, false, true};
  constexpr ButtonLevels both{true, false, true};
  constexpr ButtonLevels ok{false, true, false};
  constexpr ButtonLevels idle{false, false, false};
  ButtonState buttons;

  assert(buttons.direction(up, 150) == Direction::None);
  assert(buttons.direction(both, 151) == Direction::Up);
  buttons.didMove(151);
  assert(buttons.direction(down, 301) == Direction::None);
  assert(buttons.direction(down, 302) == Direction::Down);
  assert(buttons.direction(idle, 302) == Direction::None);

  assert(buttons.newOk(ok));
  buttons.didEnter(500);
  assert(!buttons.newOk(ok));
  assert(buttons.direction(up, 500) == Direction::Up);
  assert(buttons.direction(up, 699) == Direction::Up);
  assert(buttons.direction(up, 700) == Direction::None);
  assert(buttons.direction(up, 850) == Direction::None);
  assert(buttons.direction(up, 851) == Direction::Up);
  buttons.releaseOk();
  assert(buttons.newOk(ok));
  assert(!buttons.newOk(idle));

  buttons.didMove(UINT32_MAX - 100);
  assert(buttons.direction(down, 49) == Direction::None);
  assert(buttons.direction(down, 50) == Direction::Down);
  buttons.didEnter(UINT32_MAX - 100);
  assert(buttons.direction(up, UINT32_MAX) == Direction::Up);
  assert(buttons.direction(up, 98) == Direction::Up);
  assert(buttons.direction(up, 99) == Direction::None);
  assert(buttons.direction(up, 249) == Direction::None);
  assert(buttons.direction(up, 250) == Direction::Up);

  // The actual loop moves the cursor before dispatching a simultaneous OK.
  ButtonState combined;
  const ButtonLevels downAndOk{false, true, true};
  Navigation nav{Screen::Main, 0, 0};
  nav.move(combined.direction(downAndOk, 151), 4);
  assert(combined.newOk(downAndOk));
  assert(nav.enter(4) == Action::None);
  assert(nav.screen == Screen::IButtonMenu && nav.cursor == 0);
}

}  // namespace

int main() {
  checkTransitions();
  checkViewport();
  checkButtons();
}
