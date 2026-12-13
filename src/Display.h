#pragma once

#include <avr/pgmspace.h>
#include "Navigation.h"

void initDisplay();
void drawNavigation(const Navigation& navigation);

void showMessage(PGM_P line, uint8_t y, PGM_P second = nullptr, uint8_t secondY = 0);
void showRfidRead(bool found, bool saved, uint64_t id);
void showRfidTarget(bool emulate, const char* name, uint64_t id);
void showRfidWriteResult(bool verified, uint64_t id);
void showIButtonRead(const uint8_t* id, bool saved);
void showIButtonEmulation(const char* name, const uint8_t* id);
void showIButtonWritePrompt(const char* name);
void showIButtonWriteResult(bool success, const uint8_t* id);
void showClearConfirmation(Action action);
void showCleared(Action action);
