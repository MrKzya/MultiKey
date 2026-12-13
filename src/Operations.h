#pragma once

#include <stdint.h>

void initOperationPins();
void runRFIDRead();
void runRFIDEmulation(uint8_t keyIndex);
void runRFIDWrite(uint8_t keyIndex);
void runiButtonRead();
void runiButtonEmulation(uint8_t keyIndex);
void runiButtonWrite(uint8_t keyIndex);
