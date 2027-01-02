#pragma once
#include <stdint.h>

namespace r7i {
// SPL06-001 手册 5.6、8.3～8.6、8.11。旧物料表还列出 SPA06-003，
// 由 0x0D 识别，不能混用温度源位或把保留寄存器当成额外校准项。
struct Spl06 {
  int32_t c00 = 0, c10 = 0;
  int32_t c0 = 0, c1 = 0, c01 = 0, c11 = 0, c20 = 0, c21 = 0, c30 = 0, c31 = 0, c40 = 0;

  static int32_t signedBits(int32_t v, int bits) {
    const int32_t sign = 1 << (bits - 1);
    return (v ^ sign) - sign;
  }
  static int32_t be16(const uint8_t* b) { return (b[0] << 8) | b[1]; }
  static int32_t be24(const uint8_t* b) { return (b[0] << 16) | be16(b + 1); }

  template <class Read, class Write>
  bool setup(Read read, Write write) {
    uint8_t id, status, a[21] = {};
    if (!read(0x0d, &id, 1) || (id != 0x10 && id != 0x11) ||
        !read(0x08, &status, 1) || (status & 0xc0) != 0xc0) return false;
    const bool spa = id == 0x11;
    if (!read(0x10, a, spa ? 21 : 18)) return false;
    c0 = signedBits(be16(a) >> 4, 12);
    c1 = signedBits(be16(a + 1) & 0xfff, 12);
    c00 = signedBits(be24(a + 3) >> 4, 20);
    c10 = signedBits(be24(a + 5) & 0xfffff, 20);
    c01 = signedBits(be16(a + 8), 16);
    c11 = signedBits(be16(a + 10), 16);
    c20 = signedBits(be16(a + 12), 16);
    c21 = signedBits(be16(a + 14), 16);
    c30 = signedBits(be16(a + 16), 16);
    c31 = signedBits(be16(a + 18) >> 4, 12);
    c40 = signedBits(be16(a + 19) & 0xfff, 12);

    // 热重启先停旧模式并清除旧样本。每秒 16 × (53.2 + 3.6) = 908.8 毫秒。
    // 压力 32 倍必须右移，温度单次不移位。SPL 用外部温度，SPA 用内部温度。
    const uint8_t tmp = spa ? 0x40 : 0xc0;
    return write(0x08, 0) && read(0x00, a, 6) &&
           write(0x06, 0x45) && write(0x07, tmp) && write(0x09, 0x04) &&
           write(0x08, 0x07) && read(0x06, a, 4) &&
           a[0] == 0x45 && a[1] == tmp && (a[2] & 0x0f) == 7 && (a[3] & 0x0e) == 4;
  }

  template <class Read>
  bool sample(Read read, float& pa, float& temp) const {
    uint8_t status, b[6];
    // 原始压力、温度均为大端 24 位补码。未就绪时不刷新采样时间。
    if (!read(0x08, &status, 1) || (status & 0xf7) != 0xf7 || !read(0, b, 6)) return false;
    const float p = signedBits(be24(b), 24) * (1.f / 516096.f);
    const float t = signedBits(be24(b + 3), 24) * (1.f / 524288.f);
    const float pressure = c00 + p * (c10 + p * (c20 + p * (c30 + p * c40))) +
                           t * (c01 + p * (c11 + p * (c21 + p * c31)));
    const float temperature = .5f * c0 + c1 * t;
    if (!(pressure >= 30000.f && pressure <= 110000.f && temperature >= -40.f && temperature <= 85.f))
      return false;
    pa = pressure;
    temp = temperature;
    return true;
  }
};

struct BaroReference {
  float baro_zero_pa = 0;
  uint8_t samples = 0;

  // 地面先做算术平均，再以约两秒的时间常数跟踪温漂。空中禁止创建或改写零点。
  bool height(float pa, bool onGround, float& baro_alt_m) {
    if (onGround) {
      if (samples < 32) ++samples;
      baro_zero_pa += (pa - baro_zero_pa) / samples;
    }
    if (samples < 4) return false;
    // 将气压高度公式在起飞点一阶展开，室内不引入幂函数。
    const float z = (baro_zero_pa - pa) * (8434.5f / baro_zero_pa);
    if (!(z > -4.f && z < 4.f)) return false;
    baro_alt_m = z;
    return true;
  }
};
}  // 命名空间 r7i
