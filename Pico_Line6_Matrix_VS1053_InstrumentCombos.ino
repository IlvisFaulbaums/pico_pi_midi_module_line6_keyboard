#include <Arduino.h>
#include <SPI.h>
#include <EEPROM.h>

// =====================================================
//  Raspberry Pi Pico / RP2040
//  Line 6 25-key matrix -> Pico GPIO
//  Pico -> VS1053 MIDI synth over SPI
// =====================================================
//
// Serial Monitor: 115200 baud, line ending Newline or Both NL & CR
//
// Commands:
//   help / h  - show commands
//   test / t  - play test note C4
//   dreq      - show DREQ status
//   k         - recalibrate 25 keys
//   p         - panic / all notes off
//   dump      - print EEPROM calibration
//   inst 0    - piano
//   inst 12   - marimba
//   base 48   - first key = MIDI note 48
//   ch 0      - MIDI channel 0..15
//   vol 127   - MIDI channel volume 0..127
//
// Instrument change without shift button:
//   lowest C  + lowest C#  = instrument -1, wraps 0 -> 127
//   lowest C  + lowest D   = instrument +1, wraps 127 -> 0
//
// These combinations do NOT play notes.
// Volume is kept high after every instrument change.

// =====================================================
//  VS1053 PINS
// =====================================================
//
// VS1053 SCK        -> Pico GP2
// VS1053 MOSI / SI  -> Pico GP3
// VS1053 MISO / SO  -> Pico GP4
// VS1053 XCS / CS   -> Pico GP5
// VS1053 XDCS / DCS -> Pico GP6
// VS1053 RST        -> Pico GP7
// VS1053 DREQ       -> Pico GP1
//
// If your DREQ wire is physically on another GPIO, change VS_DREQ. This version uses GP1.
// With the 25-key matrix, avoid GP8..GP22 and GP26 for VS1053. GP1 is OK for DREQ.

#define VS_SCK     2
#define VS_MOSI    3
#define VS_MISO    4
#define VS_XCS     5
#define VS_XDCS    6
#define VS_RESET   7
#define VS_DREQ    1

// VS1053 SCI registers
#define SCI_MODE      0x00
#define SCI_CLOCKF    0x03
#define SCI_VOL       0x0B

// Slow/stable SPI for debugging.
SPISettings vsSpi(500000, MSBFIRST, SPI_MODE0);

bool vsReady = false;

// =====================================================
//  KEY MATRIX
// =====================================================
//
// 16 matrix wires to Pico:
// wire 1  -> GP8
// wire 2  -> GP9
// wire 3  -> GP10
// wire 4  -> GP11
// wire 5  -> GP12
// wire 6  -> GP13
// wire 7  -> GP14
// wire 8  -> GP15
// wire 9  -> GP16
// wire 10 -> GP17
// wire 11 -> GP18
// wire 12 -> GP19
// wire 13 -> GP20
// wire 14 -> GP21
// wire 15 -> GP22
// wire 16 -> GP26

const int pins[] = {
  8, 9, 10, 11,
  12, 13, 14, 15,
  16, 17, 18, 19,
  20, 21, 22, 26
};

const int numPins = 16;
const int numKeys = 25;
const int EEPROM_SIG = 0xCF;

struct Connection {
  byte dA, sA;
  byte dB, sB;
};

Connection keys[numKeys];

unsigned long startTime[numKeys];
unsigned long lastActionTime[numKeys];
bool keyActive[numKeys];

bool hitAState[numKeys];
bool hitBState[numKeys];
bool keyDownState[numKeys];

const int DEBOUNCE_MS = 10;
const int STABILIZE_US = 5;

// MIDI settings
int midiBaseNote = 48;       // 25 keys: 48..72
int midiChannel = 0;         // 0 = MIDI channel 1
int midiInstrument = 0;      // 0 = Acoustic Grand Piano
int midiVolume = 127;        // keep highest MIDI channel volume

// Lowest-key instrument combinations:
// key 1 = lowest C, key 2 = lowest C#, key 3 = lowest D
const int LOW_C_KEY  = 0;
const int LOW_CS_KEY = 1;
const int LOW_D_KEY  = 2;

bool instrumentComboLatched = false;
unsigned long lastInstrumentChangeMs = 0;
const int INSTRUMENT_COMBO_DEBOUNCE_MS = 250;

// =====================================================
//  VLSI VS1053b Real-Time MIDI patch
// =====================================================
// This patch table is based on VLSI Solution
// VS1053b Realtime MIDI Start code.
// If publishing this sketch, attribute VLSI Solution Oy for the patch data.

const uint16_t rtMidiPatch[] = {
  0x0007, 0x0001, 0x8050,
  0x0006, 0x0014,
  0x0030, 0x0715, 0xb080, 0x3400,
  0x0007, 0x9255, 0x3d00, 0x0024,
  0x0030, 0x0295, 0x6890, 0x3400,
  0x0030, 0x0495, 0x3d00, 0x0024,
  0x2908, 0x4d40, 0x0030, 0x0200,
  0x000a, 0x0001, 0x0050
};

void readSerialCommandsDuringCalibration();

// =====================================================
//  DREQ / VS1053 FUNCTIONS
// =====================================================

bool dataRequest() {
  return digitalRead(VS_DREQ) == HIGH;
}

bool waitForDreq(unsigned long timeoutMs, const char *where) {
  unsigned long start = millis();

  while (!dataRequest()) {
    if (millis() - start >= timeoutMs) {
      Serial.print("DREQ timeout: ");
      Serial.println(where);
      return false;
    }
    delayMicroseconds(50);
  }

  return true;
}

void printDreqStatus() {
  Serial.print("DREQ pin GP");
  Serial.print(VS_DREQ);
  Serial.print(" = ");
  Serial.println(digitalRead(VS_DREQ));

  Serial.print("VS1053 ready = ");
  Serial.println(vsReady ? "YES" : "NO");

  Serial.print("Current instrument = ");
  Serial.println(midiInstrument);

  Serial.print("Current MIDI volume = ");
  Serial.println(midiVolume);
}

bool writeRegister(uint8_t addr, uint16_t value) {
  if (!waitForDreq(1000, "before SCI write")) return false;

  SPI.beginTransaction(vsSpi);
  digitalWrite(VS_XCS, LOW);
  SPI.transfer(0x02);          // SCI write opcode
  SPI.transfer(addr);
  SPI.transfer(value >> 8);
  SPI.transfer(value & 0xFF);
  digitalWrite(VS_XCS, HIGH);
  SPI.endTransaction();

  if (!waitForDreq(1000, "after SCI write")) return false;
  return true;
}

bool loadRTMidiPatch() {
  int i = 0;
  int patchSize = sizeof(rtMidiPatch) / sizeof(rtMidiPatch[0]);

  while (i < patchSize) {
    uint16_t addr = rtMidiPatch[i++];
    uint16_t n = rtMidiPatch[i++];

    if (n & 0x8000) {
      n &= 0x7FFF;
      uint16_t val = rtMidiPatch[i++];
      while (n--) {
        if (!writeRegister(addr, val)) {
          Serial.println("RT MIDI patch failed.");
          return false;
        }
      }
    } else {
      while (n--) {
        uint16_t val = rtMidiPatch[i++];
        if (!writeRegister(addr, val)) {
          Serial.println("RT MIDI patch failed.");
          return false;
        }
      }
    }
  }

  return true;
}

// VS1053 SDI/SPI MIDI mode: send 0x00 before each MIDI byte.
void sendMidiByte(uint8_t b) {
  SPI.transfer(0x00);
  SPI.transfer(b);
}

void midiMessage2(uint8_t cmd, uint8_t data1) {
  if (!vsReady) return;
  if (!dataRequest() && !waitForDreq(500, "before MIDI 2-byte")) return;

  SPI.beginTransaction(vsSpi);
  digitalWrite(VS_XDCS, LOW);
  sendMidiByte(cmd);
  sendMidiByte(data1);
  digitalWrite(VS_XDCS, HIGH);
  SPI.endTransaction();

  delayMicroseconds(100);
}

void midiMessage3(uint8_t cmd, uint8_t data1, uint8_t data2) {
  if (!vsReady) return;
  if (!dataRequest() && !waitForDreq(500, "before MIDI 3-byte")) return;

  SPI.beginTransaction(vsSpi);
  digitalWrite(VS_XDCS, LOW);
  sendMidiByte(cmd);
  sendMidiByte(data1);
  sendMidiByte(data2);
  digitalWrite(VS_XDCS, HIGH);
  SPI.endTransaction();

  delayMicroseconds(100);
}

void midiNoteOn(uint8_t channel, uint8_t note, uint8_t velocity) {
  midiMessage3(0x90 | (channel & 0x0F), note & 0x7F, velocity & 0x7F);
}

void midiNoteOff(uint8_t channel, uint8_t note) {
  midiMessage3(0x80 | (channel & 0x0F), note & 0x7F, 0);
}

void midiSetInstrument(uint8_t channel, uint8_t instrument) {
  midiMessage2(0xC0 | (channel & 0x0F), instrument & 0x7F);
}

void midiSetVolume(uint8_t channel, uint8_t volume) {
  midiMessage3(0xB0 | (channel & 0x0F), 0x07, volume & 0x7F);
}

void midiAllNotesOff(uint8_t channel) {
  midiMessage3(0xB0 | (channel & 0x0F), 123, 0);
  midiMessage3(0xB0 | (channel & 0x0F), 120, 0);
}

void panicAllNotesOff() {
  if (!vsReady) {
    Serial.println("PANIC skipped: VS1053 not ready.");
    return;
  }

  for (int ch = 0; ch < 16; ch++) midiAllNotesOff(ch);
  Serial.println("PANIC: all notes off.");
}

void applyInstrumentKeepVolume() {
  midiInstrument = constrain(midiInstrument, 0, 127);
  midiVolume = constrain(midiVolume, 0, 127);

  if (vsReady) {
    midiSetInstrument(midiChannel, midiInstrument);
    delayMicroseconds(300);
    midiSetVolume(midiChannel, midiVolume);
  }

  Serial.print("Instrument = ");
  Serial.print(midiInstrument);
  Serial.print(" | MIDI volume kept = ");
  Serial.println(midiVolume);
}

void changeInstrumentBy(int delta) {
  if (delta < 0) {
    if (midiInstrument <= 0) midiInstrument = 127;
    else midiInstrument--;
  } else if (delta > 0) {
    if (midiInstrument >= 127) midiInstrument = 0;
    else midiInstrument++;
  }

  // Avoid hanging notes during program change.
  panicAllNotesOff();
  applyInstrumentKeepVolume();
}

bool initVS1053() {
  vsReady = false;

  Serial.println("Initialising VS1053...");

  pinMode(VS_XCS, OUTPUT);
  pinMode(VS_XDCS, OUTPUT);
  pinMode(VS_RESET, OUTPUT);
  pinMode(VS_DREQ, INPUT);

  digitalWrite(VS_XCS, HIGH);
  digitalWrite(VS_XDCS, HIGH);

  SPI.setSCK(VS_SCK);
  SPI.setTX(VS_MOSI);
  SPI.setRX(VS_MISO);
  SPI.begin();

  Serial.println("Reset VS1053...");

  digitalWrite(VS_RESET, LOW);
  delay(200);

  Serial.print("DREQ while reset LOW = ");
  Serial.println(digitalRead(VS_DREQ));

  digitalWrite(VS_RESET, HIGH);
  delay(1000);

  Serial.print("DREQ after reset HIGH = ");
  Serial.println(digitalRead(VS_DREQ));

  if (!waitForDreq(1500, "after reset")) {
    Serial.println("VS1053 not responding. MIDI disabled.");
    Serial.println("Check: VCC, GND, DREQ, RESET, XCS/XDCS, SPI pins.");
    vsReady = false;
    return false;
  }

  if (!writeRegister(SCI_MODE, 0x0800)) {
    Serial.println("SCI_MODE write failed.");
    vsReady = false;
    return false;
  }

  if (!writeRegister(SCI_CLOCKF, 0x6000)) {
    Serial.println("SCI_CLOCKF write failed.");
    vsReady = false;
    return false;
  }

  // VS1053 physical output volume. Smaller hex number = louder.
  if (!writeRegister(SCI_VOL, 0x2020)) {
    Serial.println("SCI_VOL write failed.");
    vsReady = false;
    return false;
  }

  Serial.println("Loading RT MIDI patch...");

  if (!loadRTMidiPatch()) {
    Serial.println("RT MIDI patch load failed.");
    vsReady = false;
    return false;
  }

  delay(300);
  vsReady = true;

  applyInstrumentKeepVolume();

  Serial.println("VS1053 MIDI ready.");
  return true;
}

// =====================================================
//  MATRIX SCANNING
// =====================================================

void allMatrixPinsInputPullup() {
  for (int i = 0; i < numPins; i++) pinMode(pins[i], INPUT_PULLUP);
}

bool scanCurrentState(byte &foundD, byte &foundS, byte skipD = 255, byte skipS = 255) {
  allMatrixPinsInputPullup();

  for (byte i = 0; i < numPins; i++) {
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
    delayMicroseconds(STABILIZE_US);

    for (byte j = 0; j < numPins; j++) {
      if (i == j) continue;
      if (i == skipD && j == skipS) continue;

      if (digitalRead(pins[j]) == LOW) {
        foundD = i;
        foundS = j;
        pinMode(pins[i], INPUT_PULLUP);
        return true;
      }
    }

    pinMode(pins[i], INPUT_PULLUP);
  }

  return false;
}

bool isConnectionPressed(byte d, byte s) {
  if (d >= numPins || s >= numPins) return false;

  allMatrixPinsInputPullup();

  pinMode(pins[d], OUTPUT);
  digitalWrite(pins[d], LOW);
  delayMicroseconds(STABILIZE_US);

  bool pressed = digitalRead(pins[s]) == LOW;

  pinMode(pins[d], INPUT_PULLUP);
  return pressed;
}

void clearKeyStates() {
  for (int k = 0; k < numKeys; k++) {
    startTime[k] = 0;
    lastActionTime[k] = 0;
    keyActive[k] = false;
    hitAState[k] = false;
    hitBState[k] = false;
    keyDownState[k] = false;
  }
}

void saveCalibration() {
  EEPROM.put(1, keys);
  EEPROM.write(0, EEPROM_SIG);
  EEPROM.commit();
}

void loadCalibration() {
  EEPROM.get(1, keys);
}

bool keyCalibrationValid(int k) {
  if (k < 0 || k >= numKeys) return false;
  if (keys[k].dA >= numPins) return false;
  if (keys[k].sA >= numPins) return false;
  if (keys[k].dB >= numPins) return false;
  if (keys[k].sB >= numPins) return false;
  return true;
}

void readAllKeyStates() {
  for (int k = 0; k < numKeys; k++) {
    hitAState[k] = false;
    hitBState[k] = false;
    keyDownState[k] = false;

    if (!keyCalibrationValid(k)) continue;

    hitAState[k] = isConnectionPressed(keys[k].dA, keys[k].sA);
    hitBState[k] = isConnectionPressed(keys[k].dB, keys[k].sB);
    keyDownState[k] = hitAState[k] || hitBState[k];
  }
}

void dumpCalibration() {
  Serial.println("Saved calibration:");
  for (int k = 0; k < numKeys; k++) {
    Serial.print(k + 1);
    Serial.print(": A=(");
    Serial.print(keys[k].dA);
    Serial.print(",");
    Serial.print(keys[k].sA);
    Serial.print(") B=(");
    Serial.print(keys[k].dB);
    Serial.print(",");
    Serial.print(keys[k].sB);
    Serial.println(")");
  }
}

void runPicoCalibration() {
  Serial.println();
  Serial.println("=====================================");
  Serial.println("25-key matrix calibration");
  Serial.println("Press keys one by one from LEFT to RIGHT.");
  Serial.println("Hold each key until the sketch says OK, then release it.");
  Serial.println("=====================================");
  Serial.println();

  allMatrixPinsInputPullup();

  for (int k = 0; k < numKeys; k++) {
    byte dA = 255, sA = 255;
    byte dB = 255, sB = 255;

    Serial.print("Press key ");
    Serial.print(k + 1);
    Serial.print(" / ");
    Serial.print(numKeys);
    Serial.println(" and hold it...");

    bool foundA = false;
    bool foundB = false;

    while (!foundA) {
      readSerialCommandsDuringCalibration();
      foundA = scanCurrentState(dA, sA);
      delay(2);
    }

    delay(120);

    while (!foundB) {
      readSerialCommandsDuringCalibration();
      foundB = scanCurrentState(dB, sB, dA, sA);
      delay(2);
    }

    keys[k].dA = dA;
    keys[k].sA = sA;
    keys[k].dB = dB;
    keys[k].sB = sB;

    Serial.print("Key ");
    Serial.print(k + 1);
    Serial.print(" OK: A=(");
    Serial.print(dA);
    Serial.print(",");
    Serial.print(sA);
    Serial.print(") B=(");
    Serial.print(dB);
    Serial.print(",");
    Serial.print(sB);
    Serial.println(")");

    Serial.println("Release the key...");

    while (isConnectionPressed(dA, sA) || isConnectionPressed(dB, sB)) {
      readSerialCommandsDuringCalibration();
      delay(5);
    }

    delay(150);
  }

  saveCalibration();
  clearKeyStates();

  Serial.println();
  Serial.println("Calibration saved to EEPROM.");
  Serial.println();
}

// =====================================================
//  KEYS -> MIDI
// =====================================================

int keyToMidiNote(int keyIndex) {
  return midiBaseNote + keyIndex;
}

void cancelActiveKeySilently(int keyIndex) {
  if (keyIndex < 0 || keyIndex >= numKeys) return;

  if (keyActive[keyIndex]) {
    int note = constrain(keyToMidiNote(keyIndex), 0, 127);
    if (vsReady) midiNoteOff(midiChannel, note);
  }

  keyActive[keyIndex] = false;
  startTime[keyIndex] = 0;
  lastActionTime[keyIndex] = millis();
}

bool handleInstrumentCombos() {
  bool cDown  = keyDownState[LOW_C_KEY];
  bool csDown = keyDownState[LOW_CS_KEY];
  bool dDown  = keyDownState[LOW_D_KEY];

  bool downCombo = cDown && csDown;
  bool upCombo   = cDown && dDown;
  bool anyCombo  = downCombo || upCombo;

  if (!anyCombo) {
    instrumentComboLatched = false;
    return false;
  }

  // These three lowest keys are used as command keys while a combo is held.
  cancelActiveKeySilently(LOW_C_KEY);
  cancelActiveKeySilently(LOW_CS_KEY);
  cancelActiveKeySilently(LOW_D_KEY);

  if (instrumentComboLatched) return true;

  unsigned long now = millis();
  if (now - lastInstrumentChangeMs < INSTRUMENT_COMBO_DEBOUNCE_MS) return true;

  if (downCombo && !dDown) {
    Serial.println("Combo: lowest C + lowest C# -> instrument -1");
    changeInstrumentBy(-1);
  } else if (upCombo && !csDown) {
    Serial.println("Combo: lowest C + lowest D -> instrument +1");
    changeInstrumentBy(+1);
  } else {
    Serial.println("Combo ambiguous: release and press only C+C# or C+D.");
  }

  lastInstrumentChangeMs = now;
  instrumentComboLatched = true;
  return true;
}

void triggerMidiKey(int keyIndex, int velocity) {
  int note = constrain(keyToMidiNote(keyIndex), 0, 127);
  velocity = constrain(velocity, 1, 127);

  if (vsReady) midiNoteOn(midiChannel, note, velocity);

  Serial.print("KEY ");
  Serial.print(keyIndex + 1);
  Serial.print(" -> NOTE ON ");
  Serial.print(note);
  Serial.print(" vel=");
  Serial.print(velocity);
  if (!vsReady) Serial.print("  [MIDI disabled: VS1053 not ready]");
  Serial.println();
}

void releaseMidiKey(int keyIndex) {
  int note = constrain(keyToMidiNote(keyIndex), 0, 127);

  if (vsReady) midiNoteOff(midiChannel, note);

  Serial.print("KEY ");
  Serial.print(keyIndex + 1);
  Serial.print(" -> NOTE OFF ");
  Serial.print(note);
  if (!vsReady) Serial.print("  [MIDI disabled: VS1053 not ready]");
  Serial.println();
}

void scanKeyboardMatrix() {
  unsigned long now = millis();

  readAllKeyStates();

  // Handle C+C# and C+D before normal note triggering.
  // While an instrument combo is held, no notes are sent.
  if (handleInstrumentCombos()) {
    return;
  }

  for (int k = 0; k < numKeys; k++) {
    if (!keyCalibrationValid(k)) continue;
    if (now - lastActionTime[k] < DEBOUNCE_MS) continue;

    bool hitA = hitAState[k];
    bool hitB = hitBState[k];

    if (hitA && startTime[k] == 0 && !keyActive[k]) {
      startTime[k] = micros();
    }

    if (hitB && !keyActive[k] && startTime[k] > 0) {
      unsigned long dt = micros() - startTime[k];
      int vel = map(dt, 20000, 600, 20, 127);
      vel = constrain(vel, 20, 127);

      triggerMidiKey(k, vel);

      keyActive[k] = true;
      lastActionTime[k] = now;
    }

    if (!hitA && keyActive[k]) {
      releaseMidiKey(k);
      keyActive[k] = false;
      startTime[k] = 0;
      lastActionTime[k] = now;
    }

    if (!hitA && !keyActive[k]) startTime[k] = 0;
  }
}

// =====================================================
//  SERIAL COMMANDS
// =====================================================

String serialLine = "";

String nextToken(String &s, int &pos) {
  while (pos < s.length() && s[pos] == ' ') pos++;
  int start = pos;
  while (pos < s.length() && s[pos] != ' ') pos++;
  return s.substring(start, pos);
}

void printHelp() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  help / h    show this list");
  Serial.println("  test / t    play middle C test note");
  Serial.println("  dreq        show DREQ and VS1053 status");
  Serial.println("  k           calibrate keys");
  Serial.println("  p           panic / all notes off");
  Serial.println("  dump        print calibration pairs");
  Serial.println("  inst 0      instrument 0..127, 0=piano, 12=marimba");
  Serial.println("  base 48     first key MIDI note; 48 gives 48..72");
  Serial.println("  ch 0        MIDI channel 0..15");
  Serial.println("  vol 127     MIDI channel volume 0..127");
  Serial.println();
}

void playTestNote() {
  Serial.println("Test note C4 / MIDI 60");

  if (!vsReady) {
    Serial.println("Cannot play: VS1053 not ready.");
    printDreqStatus();
    return;
  }

  midiNoteOn(midiChannel, 60, 110);
  delay(500);
  midiNoteOff(midiChannel, 60);
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;

  if (line == "h" || line == "help" || line == "?") {
    printHelp();
    return;
  }
  if (line == "t" || line == "test") {
    playTestNote();
    return;
  }
  if (line == "dreq") {
    printDreqStatus();
    return;
  }
  if (line == "k") {
    runPicoCalibration();
    return;
  }
  if (line == "p") {
    panicAllNotesOff();
    return;
  }
  if (line == "dump") {
    dumpCalibration();
    return;
  }

  int pos = 0;
  String cmd = nextToken(line, pos);
  cmd.toLowerCase();

  if (cmd == "inst") {
    String a = nextToken(line, pos);
    midiInstrument = constrain(a.toInt(), 0, 127);
    applyInstrumentKeepVolume();
  }
  else if (cmd == "base") {
    String a = nextToken(line, pos);
    midiBaseNote = constrain(a.toInt(), 0, 103);
    Serial.print("Base note: ");
    Serial.println(midiBaseNote);
  }
  else if (cmd == "ch") {
    String a = nextToken(line, pos);
    midiChannel = constrain(a.toInt(), 0, 15);
    applyInstrumentKeepVolume();
    Serial.print("MIDI channel: ");
    Serial.println(midiChannel);
  }
  else if (cmd == "vol") {
    String a = nextToken(line, pos);
    midiVolume = constrain(a.toInt(), 0, 127);
    if (vsReady) midiSetVolume(midiChannel, midiVolume);
    Serial.print("MIDI volume: ");
    Serial.println(midiVolume);
  }
  else {
    Serial.print("Unknown command: ");
    Serial.println(line);
    Serial.println("Type help");
  }
}

void readSerialCommands() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        handleCommand(serialLine);
        serialLine = "";
      }
    } else {
      if (serialLine.length() < 120) serialLine += c;
    }
  }
}

void readSerialCommandsDuringCalibration() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (serialLine.length() > 0) {
        String tmp = serialLine;
        tmp.trim();

        if (tmp == "h" || tmp == "help") printHelp();
        else if (tmp == "dreq") printDreqStatus();

        serialLine = "";
      }
    } else {
      if (serialLine.length() < 120) serialLine += c;
    }
  }
}

// =====================================================
//  SETUP / LOOP
// =====================================================

void setup() {
  delay(1000);

  Serial.begin(115200);

  unsigned long serialStart = millis();
  while (!Serial && millis() - serialStart < 3000) delay(10);

  Serial.println();
  Serial.println("Pico + Line 6 25-key matrix + VS1053 MIDI synth");
  Serial.println("No MIDI OUT DIN. Matrix goes directly to Pico.");
  Serial.println("Instrument combos: C+C# = -1, C+D = +1.");

  EEPROM.begin(1024);

  allMatrixPinsInputPullup();
  clearKeyStates();

  initVS1053();

  if (EEPROM.read(0) != EEPROM_SIG) {
    Serial.println("No calibration found.");
    runPicoCalibration();
  } else {
    loadCalibration();
    Serial.println("Calibration loaded from EEPROM.");
  }

  printHelp();
  Serial.println("Ready.");
}

void loop() {
  readSerialCommands();
  scanKeyboardMatrix();
}
