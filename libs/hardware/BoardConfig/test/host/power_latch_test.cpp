// holdPowerRails() against a model of the ESP32-S3 pad hold: a held pad keeps its
// level while the GPIO registers behind it change; a release applies them.
#include <Arduino.h>
using HardwareSerial = SerialStub;  // the Sticky profile names UART0
inline SerialStub Serial0;
#include <BoardConfig.h>

#include <cassert>
#include <cstdio>

namespace {
struct Pad {
  bool output = false;  // GPIO registers, at their reset defaults after a deep-sleep wake
  int level = LOW;
  bool held = false;
  int line = LOW;  // what the board sees
  bool dipped = false;

  void settle() {
    if (held) return;
    line = output ? level : LOW;  // an input pad leaves the latch undriven
    if (line == LOW) dipped = true;
  }
};
Pad pads[49];

void wake(const int heldLevel) {
  for (Pad& pad : pads) pad = {false, LOW, true, heldLevel, false};
  BoardConfig::holdPowerRails();
}
}  // namespace

void pinMode(int pin, int mode) {
  pads[pin].output = mode == OUTPUT;
  pads[pin].settle();
}
void digitalWrite(int pin, int level) {
  pads[pin].level = level;
  pads[pin].settle();
}
void gpio_hold_dis(gpio_num_t pin) {
  pads[pin].held = false;
  pads[pin].settle();
}

int main() {
  int latches = 0;
  for (const int heldLevel : {HIGH, LOW}) {
    wake(heldLevel);
    for (const int8_t pin : {BoardConfig::ACTIVE.power.latch0, BoardConfig::ACTIVE.power.latch1}) {
      if (pin < 0) continue;
      ++latches;
      assert(!pads[pin].dipped);
      assert(!pads[pin].held && pads[pin].line == HIGH);
    }
  }
  assert(latches > 0);
  printf("%s power latch at wake PASS\n", BoardConfig::ACTIVE.name);
}
