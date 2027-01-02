// 离线寄存器回放，覆盖两种物料、补码、量程、读写失败和气压零点冻结。
#include "../firmware/r7i_espidf/src/spl06.h"
#include <cassert>
#include <cmath>
#include <cstring>
#include <cstdio>

int main() {
  r7i::Spl06 baro;
  uint8_t reg[0x25] = {};
  const uint8_t cal[] = {0x03, 0x6f, 0xf8, 0xfb, 0x1e, 0x0e, 0x2b, 0x3f, 0xff, 0xd8, 0x00,
                         0x10, 0xff, 0xec, 0xff, 0xfe, 0x00, 0x21, 0xff, 0x90, 0x0c};
  const uint8_t raw[] = {0xf8, 0x20, 0x00, 0xfe, 0x00, 0x00};  // 压力归一值 −1，温度归一值 −0.25
  std::memcpy(reg + 0x10, cal, sizeof(cal));
  std::memcpy(reg, raw, sizeof(raw));
  int blocked = -1;
  auto read = [&](int addr, uint8_t* dst, size_t len) {
    if (addr == blocked) return false;
    if (addr == 0x10) assert(len == (reg[0x0d] == 0x10 ? 18u : 21u));
    std::memcpy(dst, reg + addr, len);
    return true;
  };
  auto write = [&](int addr, uint8_t value) {
    if (addr == blocked) return false;
    reg[addr] = addr == 8 ? uint8_t(value | 0xc0) : value;
    return true;
  };
  reg[0x08] = 0xc0;
  assert(!baro.setup(read, write));
  reg[0x0d] = 0x10;
  reg[0x08] = 0x40;
  assert(!baro.setup(read, write));
  reg[0x08] = 0xc0;
  blocked = 0x10;
  assert(!baro.setup(read, write));
  blocked = 9;
  assert(!baro.setup(read, write));
  blocked = -1;
  auto badShift = [&](int addr, uint8_t value) { return write(addr, addr == 9 ? 0 : value); };
  assert(!baro.setup(read, badShift));
  assert(baro.setup(read, write));
  assert(reg[6] == 0x45 && reg[7] == 0xc0 && reg[8] == 0xc7 && reg[9] == 4);
  assert(baro.c0 == 54 && baro.c1 == -8 && baro.c00 == -20000 && baro.c10 == -120001);
  assert(baro.c01 == -40 && baro.c11 == 16 && baro.c20 == -20 && baro.c21 == -2 && baro.c30 == 33);
  assert(baro.c31 == 0 && baro.c40 == 0);
  float pa = 0, t = 0;
  assert(!baro.sample(read, pa, t));
  reg[8] = 0xf7;
  blocked = 0;
  assert(!baro.sample(read, pa, t) && !pa && !t);
  blocked = -1;
  assert(baro.sample(read, pa, t) && std::fabs(pa - 99962.5f) < .02f && t == 29.f);
  reg[0x0d] = 0x11;
  assert(baro.setup(read, write));
  assert(reg[7] == 0x40 && baro.c31 == -7 && baro.c40 == 12);
  reg[8] = 0xf7;
  assert(baro.sample(read, pa, t) && std::fabs(pa - 99972.75f) < .02f);
  std::memset(reg, 0, 6);
  assert(!baro.sample(read, pa, t));
  r7i::BaroReference ref;
  float z = 0;
  assert(!ref.height(101325, false, z));
  for (int i = 0; i < 32; ++i) assert(ref.height(101325, true, z) == (i >= 3));
  assert(z == 0);
  for (int i = 0; i < 500; ++i) assert(ref.height(101317.75f, false, z));
  assert(std::fabs(z - .6035f) < .001f && ref.baro_zero_pa == 101325);
  assert(!ref.height(100000, false, z));
  assert(ref.height(101293, true, z) && ref.baro_zero_pa == 101324);
  std::puts("气压计离线校准、采样与零点检查通过");
}
