/* Lab 2: Arduino Uno, four positional servos, 115200 baud.
 * Four integer degrees, comma separated, newline terminated.
 * D9/D10/D11/D12 -> joint1/2/3/4. External servo power + common ground.
 * Lab 2 home: 90,90,110,110. Calibrate unloaded before mounting horns.
 * Invalid frames do not move servos. On silence hold the last command.
 */
#include <Servo.h>
#include <stdlib.h>
#include <errno.h>

const long BAUD_RATE = 115200;
const uint8_t PINS[4] = {9, 10, 11, 12};
const int HOME[4] = {90, 90, 110, 110};
const int MIN_ANGLE[4] = {10, 10, 10, 10};
const int MAX_ANGLE[4] = {170, 170, 170, 170};
const unsigned long LINE_TIMEOUT_MS = 500;
Servo servos[4];
char buf[48];
uint8_t len = 0;
bool overflow = false;
unsigned long lastByteMs = 0;

bool parseLine(const char *p, long angles[4]) {
  for (uint8_t i = 0; i < 4; ++i) {
    char *end;
    errno = 0;
    long v = strtol(p, &end, 10);
    if (end == p || errno == ERANGE) return false;
    angles[i] = v;
    if (i < 3) {
      if (*end != ',') return false;
      p = end + 1;
    } else {
      while (*end == ' ' || *end == '\r') ++end;
      return *end == '\0';
    }
  }
  return false;
}
void handleLine() {
  if (overflow) { Serial.println(F("ERR too long")); return; }
  if (!len) return;
  buf[len] = '\0';
  long raw[4];
  if (!parseLine(buf, raw)) {
    Serial.println(F("ERR format (use angle1,angle2,angle3,angle4)"));
    return;
  }
  int a[4];
  for (uint8_t i = 0; i < 4; ++i) {
    a[i] = raw[i] < MIN_ANGLE[i] ? MIN_ANGLE[i] :
           raw[i] > MAX_ANGLE[i] ? MAX_ANGLE[i] : (int)raw[i];
  }
  for (uint8_t i = 0; i < 4; ++i) servos[i].write(a[i]);
  Serial.print(F("OK "));
  for (uint8_t i = 0; i < 4; ++i) {
    if (i) Serial.print(',');
    Serial.print(a[i]);
  }
  Serial.println(F(""));
}
void setup() {
  Serial.begin(BAUD_RATE);
  for (uint8_t i = 0; i < 4; ++i) {
    servos[i].attach(PINS[i]);
    servos[i].write(HOME[i]);
  }
  Serial.println(F("READY arm_servo_firmware 115200 D9,D10,D11,D12"));
}
void loop() {
  if ((len || overflow) && millis() - lastByteMs > LINE_TIMEOUT_MS) {
    len = 0; overflow = false;
  }
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    lastByteMs = millis();
    if (c == '\n') { handleLine(); len = 0; overflow = false; }
    else if (len < sizeof(buf) - 1) buf[len++] = c;
    else overflow = true;
  }
}
