#include "Operations.h"

#include <Arduino.h>
#include <OneWire.h>
#include <OneWireHub.h>
#include <DS2401.h>
#include "Buttons.h"
#include "Display.h"
#include "KeyStore.h"

#define ANTENNA 7
#define FreqGen 11
#define PIN_RFID_RX 2
#define PIN_EMUL_IB 10
#define PIN_READ_IB 12

static auto hub = OneWireHub(PIN_EMUL_IB);
enum emRWType {rwUnknown, TM01, RW1990_1, RW1990_2, TM2004};

static volatile uint8_t bit_counter = 0;
static volatile uint8_t byte_counter = 0;
static volatile uint8_t half = 0;
static volatile uint8_t rfidData[8];
static volatile bool isEmulating = false;

#define RFID_THRESHOLD 380
static volatile unsigned long lastChange = 0;
static volatile uint16_t pulses[150];
static volatile int pulseCount = 0;
static volatile bool captured = false;

// Compute the checksum used by the iButton operations.
uint8_t onewire_crc8(const uint8_t *addr, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    uint8_t inbyte = *addr++;
    for (uint8_t i = 8; i; i--) {
      uint8_t mix = (crc ^ inbyte) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      inbyte >>= 1;
    }
  }
  return crc;
}

// Start the RFID carrier.
void rfidACsetOn(){
  pinMode(FreqGen, OUTPUT);
  TCCR2A = _BV(COM2A0) | _BV(WGM21); TCCR2B = _BV(CS20); OCR2A = 63;
}

// Turn off the carrier and drive its output low.
void rfidACsetOff(){
  TCCR2A &= 0b00111111;
  digitalWrite(FreqGen, LOW);
}

// Briefly interrupt the carrier during transmission.
void rfidGap(unsigned int tm){
  TCCR2A &= 0b00111111; delayMicroseconds(tm); TCCR2A |= _BV(COM2A0);
}

// Enable the timer-driven RFID emulation.
void startRFID() {
  noInterrupts();
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0; OCR1A = 4095;
  TCCR1B |= (1 << CS10); TIMSK1 |= (1 << OCIE1A);
  isEmulating = true; interrupts();
}

// Stop the emulation timer and leave its output low.
void stopRFID() {
  noInterrupts(); TIMSK1 &= ~(1 << OCIE1A); TCCR1B = 0;
  isEmulating = false; digitalWrite(ANTENNA, LOW); interrupts();
}

// Prepare the frame before the emulation interrupt runs.
void data_card_ul(uint64_t id_to_encode) {
  uint64_t data_card = (uint64_t)0x1FFF;
  int32_t i;
  uint8_t tmp_nybble, column_parity_bits = 0;
  for (i = 9; i >= 0; i--) {
    tmp_nybble = (uint8_t) (0x0f & (id_to_encode >> i*4));
    data_card = (data_card << 4) | tmp_nybble;
    data_card = (data_card << 1) | ((tmp_nybble >> 3 & 0x01) ^ (tmp_nybble >> 2 & 0x01) ^\
      (tmp_nybble >> 1 & 0x01) ^ (tmp_nybble  & 0x01));
    column_parity_bits ^= tmp_nybble;
  }
  data_card = (data_card << 4) | column_parity_bits;
  data_card = (data_card << 1);
  for (i = 0; i < 8; i++) rfidData[i] = (uint8_t)(0xFF & (data_card >> (7 - i) * 8));
}

// Advance the emulated waveform one step at each timer interrupt.
ISR(TIMER1_COMPA_vect) {
  if (!isEmulating) return;
  TCNT1 = 0;
  bool signalHigh = (((rfidData[byte_counter] << bit_counter) & 0x80) == 0x00) ? (half == 1) : (half == 0);
  if (signalHigh) PORTD |= B10000000; else PORTD &= ~B10000000;
  half++;
  if (half == 2) {
      half = 0; bit_counter++;
      if (bit_counter == 8) { bit_counter = 0; byte_counter = (byte_counter + 1) % 8; }
  }
}

// Collect edge intervals and hand a full capture to the foreground loop.
void rxISR() {
  unsigned long now = micros();
  unsigned long duration = now - lastChange;
  lastChange = now;
  if (duration < 60) return;
  if (pulseCount < 150) {
    pulses[pulseCount] = (duration > 65535) ? 65535 : (uint16_t)duration;
    pulseCount++;
  } else {
    detachInterrupt(digitalPinToInterrupt(PIN_RFID_RX));
    captured = true;
  }
}

// Check the captured frame before returning an ID.
bool attemptDecode(uint64_t &outID) {
    int startIdx = -1, shortCount = 0;
    for (int i = 0; i < 100; i++) {
       if (pulses[i] > 100 && pulses[i] <= RFID_THRESHOLD) shortCount++;
       else { if (shortCount > 14) { startIdx = i; break; } shortCount = 0; }
    }
    if (startIdx != -1) {
        int bits[64], bitCount = 0, currentLogic = 1;
        for (int i = startIdx; i < pulseCount && bitCount < 64; i++) {
          if (pulses[i] > RFID_THRESHOLD) { currentLogic = !currentLogic; bits[bitCount++] = currentLogic; }
          else { if (i + 1 < pulseCount && pulses[i+1] <= RFID_THRESHOLD) { bits[bitCount++] = currentLogic; i++; } }
        }
        uint64_t currentU64 = 0; bool valid = true;
        for (int row = 0; row < 10; row++) {
          int pos = row * 5; if (pos + 4 >= bitCount) { valid = false; break; }
          int val = (bits[pos] << 3) | (bits[pos+1] << 2) | (bits[pos+2] << 1) | bits[pos+3];
          if ((bits[pos] ^ bits[pos+1] ^ bits[pos+2] ^ bits[pos+3]) != bits[pos+4]) { valid = false; break; }
          currentU64 = (currentU64 << 4) | val;
        }
        if (valid) {
            if (currentU64 == 0x7777777770) currentU64 = 0xFFFFFFFFFF;
            outID = currentU64;
            return true;
        }
    }
    return false;
}

// Set the initial carrier, emulation, and receive pin states.
void initOperationPins() {
  pinMode(ANTENNA, OUTPUT);
  digitalWrite(ANTENNA, LOW);
  pinMode(FreqGen, OUTPUT);
  digitalWrite(FreqGen, LOW);
  pinMode(PIN_RFID_RX, INPUT_PULLUP);
}

void writeEM4100(byte keyID[5]);

// Manage capture, retry, and optional saving until the user exits.
void runRFIDRead() {
  while (!digitalRead(btnOk)) {}
  delay(100);
  rfidACsetOn();
  uint64_t lastReadId = 0;
  pulseCount = 0;
  captured = false;
  lastChange = micros();
  attachInterrupt(digitalPinToInterrupt(PIN_RFID_RX), rxISR, CHANGE);

  bool keyFound = false;
  bool saved = false;
  bool uiNeedsUpdate = true;

  while (digitalRead(btnOk)) {
    if (!digitalRead(btnUp)) {
      keyFound = false;
      saved = false;
      lastReadId = 0;
      pulseCount = 0;
      captured = false;
      attachInterrupt(digitalPinToInterrupt(PIN_RFID_RX), rxISR, CHANGE);
      uiNeedsUpdate = true;
      delay(200);
    }

    if (keyFound && !saved && !digitalRead(btnDown)) {
      saveToEEPROM(true, nullptr, lastReadId);
      saved = true;
      uiNeedsUpdate = true;
      delay(200);
    }

    if (uiNeedsUpdate) {
      showRfidRead(keyFound, saved, lastReadId);
      uiNeedsUpdate = false;
    }

    if (!keyFound && captured) {
      uint64_t tempID;
      if (attemptDecode(tempID)) {
        lastReadId = tempID;
        keyFound = true;
        saved = false;
        uiNeedsUpdate = true;
        detachInterrupt(digitalPinToInterrupt(PIN_RFID_RX));
      } else {
        pulseCount = 0;
        captured = false;
        attachInterrupt(digitalPinToInterrupt(PIN_RFID_RX), rxISR, CHANGE);
      }
    }
  }
  detachInterrupt(digitalPinToInterrupt(PIN_RFID_RX));
  rfidACsetOff();
  while (!digitalRead(btnOk)) delay(10);
}

// Prepare the selected key and emulate it until OK is pressed.
void runRFIDEmulation(uint8_t keyIndex) {
  const uint64_t currentID = loadKey(true, keyIndex);
  data_card_ul(currentID);
  char name[keyNameSize];
  loadKeyName(true, keyIndex, name);
  showRfidTarget(true, name, currentID);

  while (!digitalRead(btnOk)) delay(10);
  startRFID();
  while (digitalRead(btnOk)) delay(10);
  stopRFID();
  while (!digitalRead(btnOk)) delay(10);
}

// Wait for a tag, write the selected ID, and check the readback.
void runRFIDWrite(uint8_t keyIndex) {
  const uint64_t targetID = loadKey(true, keyIndex);
  byte keyBytes[5];
  for (int i = 0; i < 5; i++) keyBytes[i] = (byte)(targetID >> ((4-i)*8)) & 0xFF;
  char name[keyNameSize];
  loadKeyName(true, keyIndex, name);

  while (true) {
    rfidACsetOn();
    pulseCount = 0;
    captured = false;
    lastChange = micros();
    attachInterrupt(digitalPinToInterrupt(PIN_RFID_RX), rxISR, CHANGE);

    bool tagDetected = false;
    while (!tagDetected) {
      showRfidTarget(false, name, targetID);

      if (!digitalRead(btnOk)) {
        detachInterrupt(digitalPinToInterrupt(PIN_RFID_RX));
        rfidACsetOff();
        delay(300);
        return;
      }

      if (captured) {
        uint64_t dummy;
        if (attemptDecode(dummy)) {
          tagDetected = true;
        } else {
          pulseCount = 0;
          captured = false;
          attachInterrupt(digitalPinToInterrupt(PIN_RFID_RX), rxISR, CHANGE);
        }
      }
    }
    detachInterrupt(digitalPinToInterrupt(PIN_RFID_RX));

    showMessage(PSTR("Tag Found!"), 25, PSTR("Writing..."), 40);
    writeEM4100(keyBytes);
    delay(30);
    writeEM4100(keyBytes);
    showMessage(PSTR("Verifying..."), 30);

    rfidACsetOff();
    delay(500);
    rfidACsetOn();
    delay(300);

    pulseCount = 0;
    captured = false;
    lastChange = micros();
    attachInterrupt(digitalPinToInterrupt(PIN_RFID_RX), rxISR, CHANGE);

    const unsigned long startVerify = millis();
    bool verified = false;
    uint64_t readID = 0;

    while (millis() - startVerify < 2500) {
      if (captured) {
        if (attemptDecode(readID) && readID == targetID) {
          verified = true;
          break;
        }
        pulseCount = 0;
        captured = false;
        attachInterrupt(digitalPinToInterrupt(PIN_RFID_RX), rxISR, CHANGE);
      }
      delay(10);
    }

    detachInterrupt(digitalPinToInterrupt(PIN_RFID_RX));
    rfidACsetOff();
    showRfidWriteResult(verified, readID);
    if (verified) {
      while (!digitalRead(btnOk)) delay(10);
      while (digitalRead(btnOk)) delay(10);
      return;
    }
    delay(1500);
  }
}

// RFID transmission

// Send one bit using the existing carrier timing.
void TxBitRfid(byte data){
  if (data & 1) delayMicroseconds(432); else delayMicroseconds(192); rfidGap(152);
}
// Send a single command to the tag.
void sendOpT5557(byte opCode, unsigned long data, byte blokAddr){
  TxBitRfid(opCode >> 1); TxBitRfid(opCode & 1); TxBitRfid(0);
  for (byte i = 0; i<32; i++) { TxBitRfid((data>>(31-i)) & 1); }
  TxBitRfid(blokAddr>>2); TxBitRfid(blokAddr>>1); TxBitRfid(blokAddr & 1);
}
// Build and write the frame for the selected RFID key.
void writeEM4100(byte keyID[5]) {
  uint64_t data64 = 0x1FF;
  for (int i = 0; i < 5; i++) {
    byte b = keyID[i];
    byte n1 = (b >> 4) & 0xF; byte p1 = (n1 ^ (n1 >> 1) ^ (n1 >> 2) ^ (n1 >> 3)) & 1;
    data64 = (data64 << 5) | (n1 << 1) | p1;
    byte n2 = b & 0xF; byte p2 = (n2 ^ (n2 >> 1) ^ (n2 >> 2) ^ (n2 >> 3)) & 1;
    data64 = (data64 << 5) | (n2 << 1) | p2;
  }
  byte col_p = 0;
  for(int bit=0; bit<4; bit++) {
     int count = 0;
     for(int i=0; i<10; i++) {
        byte full_byte = keyID[i/2];
        if ( (( (i%2==0)?(full_byte>>4):(full_byte&0xF) ) >> (3-bit)) & 1 ) count++;
     }
     if (count % 2 != 0) col_p |= (1 << (3-bit));
  }
  data64 = (data64 << 5) | col_p << 1;
  rfidACsetOn(); delay(300);
  rfidGap(240); sendOpT5557(0b10, (unsigned long)(data64 >> 32), 1); delay(15);
  rfidGap(240); sendOpT5557(0b10, (unsigned long)(data64 & 0xFFFFFFFF), 2); delay(15);
  rfidGap(240); sendOpT5557(0b10, 0x00148040, 0); delay(15);
  TCCR2A &= 0b00111111; digitalWrite(FreqGen, LOW);
}

// Attach the selected device and poll until the user exits.
void runiButtonEmulation(uint8_t keyIndex) {
  const uint64_t id = loadKey(false, keyIndex);
  byte kb[8];
  for (int i = 0; i < 8; i++) kb[7-i] = (byte)((id >> (i*8)) & 0xFF);
  kb[7] = onewire_crc8(kb, 7);
  auto ds = DS2401(kb[0], kb[1], kb[2], kb[3], kb[4], kb[5], kb[6]);
  hub.attach(ds);
  char name[keyNameSize];
  loadKeyName(false, keyIndex, name);
  showIButtonEmulation(name, kb);

  while (!digitalRead(btnOk)) delay(10);
  while (digitalRead(btnOk)) hub.poll();
  while (!digitalRead(btnOk)) delay(10);
}

// Search for a valid key and offer Retry or Save.
void runiButtonRead() {
  OneWire ib(PIN_READ_IB);
  byte addr[8];
  while (!digitalRead(btnOk)) delay(10);
  bool showPrompt = true;

  while (digitalRead(btnOk)) {
    if (showPrompt) {
      showIButtonRead(nullptr, false);
      showPrompt = false;
    }
    if (!ib.search(addr)) {
      ib.reset_search();
      delay(200);
      continue;
    }
    if (OneWire::crc8(addr, 7) != addr[7]) {
      showPrompt = true;
      continue;
    }

    bool saved = false;
    bool refresh = true;
    bool retry = false;
    while (digitalRead(btnOk)) {
      if (!digitalRead(btnUp)) {
        retry = true;
        delay(200);
        break;
      }
      if (!digitalRead(btnDown) && !saved) {
        saveToEEPROM(false, addr, 0);
        saved = true;
        refresh = true;
        delay(200);
      }
      if (refresh) {
        showIButtonRead(addr, saved);
        refresh = false;
      }
      delay(20);
    }

    if (retry) {
      ib.reset_search();
      delay(300);
      showPrompt = true;
      continue;
    }
    if (!digitalRead(btnOk)) break;
  }
  while (!digitalRead(btnOk)) delay(10);
}

// iButton write helpers

// Write a byte with the required waits and release the pin afterward.
void BurnByte(OneWire& ib, byte data){
  for(byte n=0; n<8; n++){ ib.write_bit(data & 1); delay(5); data >>= 1; }
  pinMode(PIN_READ_IB, INPUT);
}
// Compare the readback with the intended bytes.
bool checkWrite(OneWire& ib, byte* tID){
  byte b[8]; if (!ib.reset()) return false;
  ib.write(0x33); ib.read_bytes(b, 8);
  for (byte i = 0; i < 8; i++) if (tID[i] != b[i]) return false;
  return true;
}
// Use the selected blank type's write sequence and verify the result.
bool write2iBtn(OneWire& ib, emRWType rt, byte* kID){
  ib.reset();
  if (rt == TM2004) {
      ib.write(0x3C); ib.write(0x00); ib.write(0x00);
      for (byte i = 0; i<8; i++){ ib.write(kID[i]); delayMicroseconds(600); ib.write_bit(1); delay(50); pinMode(PIN_READ_IB, INPUT); }
  } else {
      byte cmd = (rt == TM01) ? 0xC1 : (rt == RW1990_2) ? 0x1D : 0xD1;
      byte flag = (rt == RW1990_1) ? 0 : 1;
      ib.write(cmd); ib.write_bit(flag); delay(5); pinMode(PIN_READ_IB, INPUT);
      ib.reset(); ib.write((rt == TM01)? 0xC5 : 0xD5);
      for (byte i = 0; i< 8; i++){ if (rt == RW1990_1) BurnByte(ib, ~kID[i]); else BurnByte(ib, kID[i]); }
      if (rt != TM01) { ib.write(cmd); ib.write_bit(!flag); delay(5); pinMode(PIN_READ_IB, INPUT); }
  }
  return checkWrite(ib, kID);
}
// Choose the write sequence from the blank's responses.
emRWType getRWtype(OneWire& ib){
  ib.reset(); ib.write(0xD1); ib.write_bit(1); delay(10); pinMode(PIN_READ_IB, INPUT); ib.reset(); ib.write(0xB5);
  if (ib.read() == 0xFE) return RW1990_1;
  ib.reset(); ib.write(0x1D); ib.write_bit(1); delay(10); pinMode(PIN_READ_IB, INPUT); ib.reset(); ib.write(0x1E);
  if (ib.read() == 0xFE){ ib.reset(); ib.write(0x1D); ib.write_bit(0); return RW1990_2; }
  ib.reset(); ib.write(0x33); for (byte i=0; i<8; i++) ib.read();
  ib.write(0xAA); ib.write(0x00); ib.write(0x00); byte answer = ib.read();
  if (OneWire::crc8((uint8_t*)"\xAA\x00\x00", 3) == answer) return TM2004;
  return TM01;
}

// Wait for a blank and display the result of each attempt.
void runiButtonWrite(uint8_t keyIndex) {
  const uint64_t id = loadKey(false, keyIndex);
  byte kb[8];
  for (int i = 0; i < 8; i++) kb[7-i] = (byte)((id >> (i*8)) & 0xFF);
  kb[7] = onewire_crc8(kb, 7);
  OneWire ib(PIN_READ_IB);
  byte addr[8];
  char name[keyNameSize];
  loadKeyName(false, keyIndex, name);
  showIButtonWritePrompt(name);

  while (!digitalRead(btnOk)) delay(10);
  while (digitalRead(btnOk)) {
    if (!ib.search(addr)) {
      ib.reset_search();
      delay(50);
      continue;
    }
    showMessage(PSTR("Key Detected!"), 20, PSTR("Writing..."), 35);
    const emRWType rt = getRWtype(ib);
    const bool success = (rt != rwUnknown) ? write2iBtn(ib, rt, kb) : false;
    showIButtonWriteResult(success, kb);
    if (success) {
      while (digitalRead(btnOk)) delay(10);
      while (!digitalRead(btnOk)) delay(10);
      return;
    }
    delay(1000);
  }
}
