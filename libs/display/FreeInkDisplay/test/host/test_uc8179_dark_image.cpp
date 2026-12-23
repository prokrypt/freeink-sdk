// Pictures on a dark page (FreeInkDisplay::setInvertedImageGray) on the UC8179:
// each pixel's final level, which pixels the gray pass drives, DC balance and
// the exit paint, read back from what the driver sends.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
#define private public
#include "FreeInkDisplay.h"
#include "src/driver/Uc8179Driver.h"
#undef private
#include "lut/UltraChipLutBalance.h"

using namespace freeink;
using Bytes = std::vector<uint8_t>;

namespace {
const EpdBus::Write& last(const EpdBus& bus, uint8_t command) {
  for (auto w = bus.writes.rbegin(); w != bus.writes.rend(); ++w)
    if (w->command == command && !w->bytes.empty()) return *w;
  assert(false);
  return bus.writes.front();
}

lutbalance::LutSet uploadedLuts(const EpdBus& bus) {
  lutbalance::LutSet s{};
  for (uint8_t r = 0; r < lutbalance::kRows; ++r) {
    const Bytes& row = last(bus, 0x20 + r).bytes;
    assert(row.size() == lutbalance::kRowBytes);
    memcpy(s.row[r], row.data(), row.size());
  }
  return s;
}

bool drives(const lutbalance::LutSet& s, uint8_t row) {
  for (size_t g = 0; g < lutbalance::kRowBytes; g += lutbalance::kGroupBytes)
    if (s.row[row][g]) return true;
  return false;
}

// Frames of the last pulse to white, 0 when the row ends on black.
int whiteFrames(const lutbalance::LutSet& s, uint8_t row) {
  int frames = 0;
  for (size_t g = 0; g < lutbalance::kRowBytes; g += lutbalance::kGroupBytes) {
    for (int phase = 0; phase < 4; ++phase) {
      const uint8_t level = (s.row[row][g] >> (6 - 2 * phase)) & 3;
      if (level == 1) frames = 0;
      if (level == 2) frames += s.row[row][g + 1 + phase];
    }
  }
  return frames;
}

int totalFrames(const lutbalance::LutSet& s, uint8_t row) {
  int frames = 0;
  for (size_t g = 0; g < lutbalance::kRowBytes; g += lutbalance::kGroupBytes)
    for (int phase = 0; phase < 4; ++phase) frames += s.row[row][g + 1 + phase];
  return frames;
}

bool bit(const Bytes& plane, unsigned x) { return plane[x / 8] & (0x80 >> (x % 8)); }
}  // namespace

int main() {
  Uc8179Driver driver;
  FreeInkDisplay display(1, 2, 3, 4, 5, 6);
  display._driver = &driver;
  display.begin();
  assert(display.supportsInvertedImageGray());
  uint8_t levels[4];
  display.imageGrayLevels(levels);
  assert(levels[0] == 0 && levels[1] == 85 && levels[2] == 170 && levels[3] == 255);

  display.setInverted(true);
  const size_t size = display.getBufferSize();
  // The top panel row (sent last: rows are reversed) shows the four picture
  // levels in turn, the rest is dark page. Logical frame: the NOT of the panel.
  Bytes page(size, 0xFF), lsb(size, 0), msb(size, 0);
  for (unsigned x = 0; x < 100; ++x) {
    page[x] = 0xEE;  // panel: black, dark and light black in the B/W base, white white
    lsb[x] = 0x44;   // dark
    msb[x] = 0x66;   // dark, light
  }
  const auto showBase = [&] {
    memcpy(display.getFrameBuffer(), page.data(), size);
    display.displayGrayscaleBase(FreeInkDisplay::FAST_REFRESH);
  };
  display.displayBuffer(FreeInkDisplay::HALF_REFRESH);
  display.setSmoothGray(true);

  // Off (default): every gray step is dropped, as before.
  showBase();
  display._bus.clear();
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display.displayGrayBuffer();
  assert(display._bus.writes.empty());

  display.setInvertedImageGray(true);
  showBase();
  display._bus.clear();
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  // plane0/plane1: black 00, dark 10, light 01, white 11, as on a light page.
  const size_t sentRow = 479 * 100;
  const Bytes dtm1(last(display._bus, 0x10).bytes.begin() + sentRow, last(display._bus, 0x10).bytes.begin() + sentRow + 100);
  const Bytes dtm2(last(display._bus, 0x13).bytes.begin() + sentRow, last(display._bus, 0x13).bytes.begin() + sentRow + 100);
  for (unsigned x = 0; x < 800; ++x) {
    const unsigned level = x % 4;
    assert(bit(dtm1, x) == (level == 1 || level == 3));
    assert(bit(dtm2, x) == (level == 2 || level == 3));
  }
  assert(last(display._bus, 0x10).bytes[0] == 0 && last(display._bus, 0x13).bytes[0] == 0);  // the page: black
  display.displayGrayBuffer();
  const lutbalance::LutSet picture = uploadedLuts(display._bus);
  assert(lutbalance::balanced(picture, lutbalance::Policy::Absolute));
  assert(!drives(picture, lutbalance::Ww) && !drives(picture, lutbalance::Kk) && !drives(picture, lutbalance::Vcom));
  // Both grays leave black; light gets more white than dark.
  assert(whiteFrames(picture, lutbalance::Wk) == 2 && whiteFrames(picture, lutbalance::Kw) == 4);
  for (uint8_t r = 0; r < lutbalance::kRows; ++r) assert(totalFrames(picture, r) == 50);

  for (size_t i = 0; i < size; ++i) assert(driver._grayBase[i] == uint8_t(~page[i]));  // base recovered

  // Leaving: B/W pixels keep their true OLD, gray ones get the target's complement.
  memset(display.getFrameBuffer(), 0xFF, size);  // all black on the panel
  display._bus.clear();
  display.displayBuffer(FreeInkDisplay::FAST_REFRESH);
  const EpdBus::Write* old = nullptr;
  for (const auto& w : display._bus.writes)
    if (!old && w.command == 0x10) old = &w;
  assert(old && old->bytes[0] == 0);
  for (unsigned x = 0; x < 800; ++x) assert(bit(Bytes(old->bytes.begin() + sentRow, old->bytes.end()), x) == (x % 4 != 0));
  assert(lutbalance::balanced(uploadedLuts(display._bus), lutbalance::Policy::Absolute));

  // Text AA on a dark page keeps its own fold and set.
  display.setInvertedImageGray(false);
  display.setInvertedTextGray(true);
  showBase();
  display._bus.clear();
  display.copyGrayscaleBuffers(lsb.data(), msb.data());
  display.displayGrayBuffer();
  const lutbalance::LutSet text = uploadedLuts(display._bus);
  assert(lutbalance::balanced(text, lutbalance::Policy::Absolute));
  assert(drives(text, lutbalance::Wk) && !drives(text, lutbalance::Kw));

  // Text AA whose every gray pixel is dark (Text Darkness): the hold sets ground
  // that row, so no waveform runs, and the next turn diffs against the B/W base.
  const Bytes picturePage = page;
  for (unsigned x = 0; x < 100; ++x) page[x] = 0x99;  // gray text pixels are ink in the B/W base
  for (const bool dark : {false, true}) {
    display.setInverted(dark);
    memset(display.getFrameBuffer(), 0xFF, size);
    display.displayBuffer(FreeInkDisplay::HALF_REFRESH);
    showBase();
    display._bus.clear();
    display.copyGrayscaleBuffers(msb.data(), msb.data());
    display.displayGrayBuffer();
    for (const auto& w : display._bus.writes) assert(w.command != 0x12);
    assert(!display.grayOnPanel());
    memcpy(display.getFrameBuffer(), page.data(), size);
    display.cleanupGrayscaleBuffers(display.getFrameBuffer());
    const Bytes& oldPlane = last(display._bus, 0x10).bytes;
    for (unsigned x = 0; x < 100; ++x) assert(oldPlane[sentRow + x] == uint8_t(dark ? ~page[x] : page[x]));
    assert(driver._oldPlaneValid && !driver._needFullClear);

    // One light pixel is enough to run it; so is the full swing (smooth off).
    showBase();
    display._bus.clear();
    display.copyGrayscaleBuffers(lsb.data(), msb.data());
    display.displayGrayBuffer();
    assert(display.grayOnPanel());
    display.setSmoothGray(false);
    showBase();
    display.copyGrayscaleBuffers(msb.data(), msb.data());
    display.displayGrayBuffer();
    assert(display.grayOnPanel());
    display.setSmoothGray(true);
  }
  page = picturePage;

  // Pictures on a dark page drive dark gray too.
  display.setInvertedImageGray(true);
  showBase();
  display.copyGrayscaleBuffers(msb.data(), msb.data());
  display.displayGrayBuffer();
  assert(display.grayOnPanel());
  std::puts("UC8179 dark page pictures: levels, hold, balance, exit paint and empty text pass passed");
}
