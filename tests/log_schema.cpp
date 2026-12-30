// Host-only test of the same black-box serializer as the board.
#include "../firmware/r7i_espidf/src/flight_log.h"
#include <string.h>
int main() {
  BbSample s{};
  s.ms = 4199;
  s.dtUs = 1116;
  s.execUs = 653;
  s.vbMv = 3723;
  s.quality = 140;
  s.mode = 1;
  s.armed = 1;
  s.eff = 510;
  s.altMm = 447;
  s.flowSeq = 210;
  s.tofSeq = 150;
  s.boot = 180302;
  s.seq = 4;
  s.gx = -1234;
  s.gy = 4321;
  s.az = 1002;
  s.trust = 92;
  s.motor[0] = 505;
  s.motor[1] = 521;
  s.motor[2] = 498;
  s.motor[3] = 516;
  s.imuAge = 0;
  s.flowAge = 5;
  s.tofAge = 12;
  s.rangeMm = 449;
  s.altCm = 45;
  s.cmdFrame = 70;
  s.cmdAgeMs = 501;
  s.batMv = 3400;
  s.rollSp10 = -32;
  s.pitchSp10 = 18;
  s.refMm = 138;
  char block[480];
  if (formatSample(block, 8, s) != -1) return 1;
  int n = formatSample(block, sizeof(block), s);
  if (n <= 0 || n != (int)strlen(block)) return 2;
  fputs(BB_CSV, stdout);
  fputs(block, stdout);
  uint32_t last = 0;
  BbCamera c{5, 4160, -107, 236, 959, 850};
  if (newCameraSample(c, 4161, 4199, last).seq || newCameraSample(c, 4000, 4361, last).seq ||
      newCameraSample(c, 4000, 4159, last).seq || last)
    return 3;
  s.camera = newCameraSample(c, 4000, 4199, last);
  if (last != 5 || newCameraSample(c, 4000, 4219, last).seq) return 4;
  int size = formatSample(block, sizeof(block), s);
  if (size <= 0 || size != (int)strlen(block)) return 5;
  fputs(block, stdout);
  if (formatSample(block, size, s) != -1 || formatSample(block, size + 1, s) != size) return 6;
  c.seq++;
  c.ms = UINT32_MAX - 19;
  if (newCameraSample(c, UINT32_MAX - 100, 20, last).seq != c.seq) return 7;
  return 0;
}
