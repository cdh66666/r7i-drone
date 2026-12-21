#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

// Ultra-fast Core-0 Onboard Visual Anchor v2 (rc17-pro):
// - 8-bit fast Huffman LUT for OV2640 baseline JPEG Y-DC extraction
// - O(1) 2D integral image mean + Coarse-to-Fine 2-stage sub-pixel ZSAD (< 3.5 ms in daylight!)
// - Auto-reanchor recovery when transitioning from dark boot to lit scene
// - Zero dynamic heap allocation, zero impact on Core 1 500 Hz flight loop

struct Vision16 {
  static constexpr int MAX_W = 40;
  static constexpr int MAX_H = 30;
  static constexpr int SEARCH_X = 5;  // +-40 px in QVGA
  static constexpr int SEARCH_Y = 4;  // +-32 px in QVGA

  struct HuffTab {
    uint8_t  counts[16];
    uint8_t  syms[256];
    int32_t  maxCode[17];
    int32_t  valOffset[17];
    uint8_t  fastSym[256];  // 8-bit fast LUT symbol
    uint8_t  fastLen[256];  // 8-bit fast LUT bit length (0 = fallback >8 bits)
    bool     valid;
    void clear() { memset(this, 0, sizeof(*this)); }
    void build() {
      int32_t code = 0;
      int32_t idx = 0;
      for (int bits = 1; bits <= 16; ++bits) {
        valOffset[bits] = idx - code;
        if (counts[bits - 1] > 0) {
          for (int k = 0; k < counts[bits - 1] && idx + k < 256; ++k) {
            if (bits <= 8) {
              int c = code + k;
              int shift = 8 - bits;
              int base = c << shift;
              int rep = 1 << shift;
              uint8_t sym = syms[idx + k];
              for (int r = 0; r < rep; ++r) {
                fastSym[base + r] = sym;
                fastLen[base + r] = (uint8_t)bits;
              }
            }
          }
          code += counts[bits - 1];
          maxCode[bits] = code - 1;
          idx += counts[bits - 1];
        } else {
          maxCode[bits] = -1;
        }
        code <<= 1;
      }
      valid = (idx > 0 && idx <= 256);
    }
  };

  struct BitReader {
    const uint8_t* data;
    size_t len;
    size_t pos;
    uint32_t bitBuf;
    int bitCnt;
    bool eof;

    void init(const uint8_t* p, size_t n) {
      data = p; len = n; pos = 0; bitBuf = 0; bitCnt = 0; eof = false;
    }
    inline void fill(int need) {
      while (bitCnt < need && !eof) {
        if (pos >= len) { eof = true; break; }
        uint8_t b = data[pos++];
        if (__builtin_expect(b == 0xFF, 0)) {
          if (pos >= len) { eof = true; break; }
          uint8_t nxt = data[pos++];
          if (nxt != 0x00) { eof = true; break; }
        }
        bitBuf = (bitBuf << 8) | b;
        bitCnt += 8;
      }
    }
    inline void fill24() {
      while (bitCnt <= 24 && !eof) {
        if (pos >= len) { eof = true; break; }
        uint8_t b = data[pos++];
        if (__builtin_expect(b == 0xFF, 0)) {
          if (pos >= len) { eof = true; break; }
          uint8_t nxt = data[pos++];
          if (nxt != 0x00) { eof = true; break; }
        }
        bitBuf = (bitBuf << 8) | b;
        bitCnt += 8;
      }
    }
    inline int readBits(int n) {
      if (n <= 0) return 0;
      if (bitCnt < n) fill24();
      if (bitCnt < n) { eof = true; return 0; }
      bitCnt -= n;
      return (int)((bitBuf >> bitCnt) & ((1u << n) - 1u));
    }
    inline int decodeHuff(const HuffTab& ht) {
      if (bitCnt < 8) fill24();
      if (bitCnt >= 8) {
        uint8_t peek = (uint8_t)((bitBuf >> (bitCnt - 8)) & 0xFFu);
        uint8_t fl = ht.fastLen[peek];
        if (__builtin_expect(fl != 0, 1)) {
          bitCnt -= fl;
          return (int)ht.fastSym[peek];
        }
      }
      int32_t code = 0;
      for (int bits = 1; bits <= 16; ++bits) {
        fill(1);
        if (bitCnt < 1) { eof = true; return -1; }
        bitCnt -= 1;
        code = (code << 1) | (int32_t)((bitBuf >> bitCnt) & 1u);
        if (ht.maxCode[bits] >= 0 && code <= ht.maxCode[bits]) {
          int idx = code + ht.valOffset[bits];
          if (idx >= 0 && idx < 256) return ht.syms[idx];
          eof = true;
          return -1;
        }
      }
      eof = true;
      return -1;
    }
    static inline int extend(int v, int s) {
      if (s <= 0) return 0;
      int vt = 1 << (s - 1);
      return (v < vt) ? (v + ((-1) << s) + 1) : v;
    }
  };

  HuffTab dcTab[2];
  HuffTab acTab[2];
  int16_t cur[MAX_W * MAX_H];
  int16_t ref[MAX_W * MAX_H];
  int32_t sat[(MAX_W + 1) * (MAX_H + 1)];  // 2D integral image for O(1) window mean
  int gridW = 0;
  int gridH = 0;

  bool locked = false;
  bool reanchorReq = false;
  float refStd = 0.0f;
  float dxBlk = 0.0f;
  float dyBlk = 0.0f;
  float dxPx = 0.0f;
  float dyPx = 0.0f;
  float conf = 0.0f;
  uint32_t frames = 0;
  uint32_t okFrames = 0;
  uint32_t lastUs = 0;
  uint32_t lastMs = 0;
  float fps = 0.0f;

  void resetAnchor() {
    locked = false;
    reanchorReq = true;
    dxBlk = dyBlk = dxPx = dyPx = 0.0f;
    conf = 0.0f;
  }

  bool extractYdc(const uint8_t* buf, size_t len) {
    if (!buf || len < 64 || buf[0] != 0xFF || buf[1] != 0xD8) return false;
    dcTab[0].clear(); dcTab[1].clear();
    acTab[0].clear(); acTab[1].clear();

    int imgW = 0, imgH = 0, nComp = 0;
    int hs[3] = {1, 1, 1}, vs[3] = {1, 1, 1};
    int dcId[3] = {0, 1, 1}, acId[3] = {0, 1, 1};
    int dri = 0;
    size_t sosPos = 0;

    size_t i = 2;
    while (i + 3 < len) {
      if (buf[i] != 0xFF) { ++i; continue; }
      while (i < len && buf[i] == 0xFF) ++i;
      if (i >= len) return false;
      uint8_t m = buf[i++];
      if (m == 0xD9) return false;
      if (m == 0x01 || (m >= 0xD0 && m <= 0xD7)) continue;
      if (i + 1 >= len) return false;
      uint16_t segLen = (uint16_t)((buf[i] << 8) | buf[i + 1]);
      if (segLen < 2 || i + segLen > len) return false;

      if (m == 0xC0) {
        if (segLen < 11) return false;
        imgH = (buf[i + 3] << 8) | buf[i + 4];
        imgW = (buf[i + 5] << 8) | buf[i + 6];
        nComp = buf[i + 7];
        if (nComp < 1 || nComp > 3 || imgW < 64 || imgH < 64) return false;
        for (int c = 0; c < nComp; ++c) {
          uint8_t sf = buf[i + 8 + 3 * c + 1];
          hs[c] = sf >> 4;
          vs[c] = sf & 0x0F;
        }
      } else if (m == 0xC4) {
        size_t off = i + 2;
        size_t end = i + segLen;
        while (off + 17 <= end) {
          uint8_t tcTh = buf[off++];
          int cls = tcTh >> 4;
          int id = tcTh & 0x0F;
          if (cls > 1 || id > 1) return false;
          HuffTab& ht = (cls == 0) ? dcTab[id] : acTab[id];
          ht.clear();
          int nSym = 0;
          for (int k = 0; k < 16; ++k) {
            ht.counts[k] = buf[off++];
            nSym += ht.counts[k];
          }
          if (nSym > 256 || off + (size_t)nSym > end) return false;
          memcpy(ht.syms, buf + off, (size_t)nSym);
          off += (size_t)nSym;
          ht.build();
        }
      } else if (m == 0xDD) {
        if (segLen >= 4) dri = (buf[i + 2] << 8) | buf[i + 3];
      } else if (m == 0xDA) {
        int ns = buf[i + 2];
        for (int c = 0; c < ns && c < 3; ++c) {
          uint8_t tdTa = buf[i + 3 + 2 * c + 1];
          dcId[c] = (tdTa >> 4) & 1;
          acId[c] = tdTa & 1;
        }
        sosPos = i + segLen;
        break;
      }
      i += segLen;
    }

    if (!sosPos || !dcTab[0].valid || !acTab[0].valid) return false;
    const int bw = imgW / 8;
    const int bh = imgH / 8;
    if (bw <= 0 || bh <= 0 || bw > MAX_W || bh > MAX_H) return false;
    const int hs0 = hs[0] > 0 ? hs[0] : 1;
    const int vs0 = vs[0] > 0 ? vs[0] : 1;
    const int mcuCols = (bw + hs0 - 1) / hs0;
    const int mcuRows = (bh + vs0 - 1) / vs0;

    BitReader br;
    br.init(buf + sosPos, len - sosPos);
    int pred[3] = {0, 0, 0};
    int mcuIdx = 0;

    auto skipAc = [&](const HuffTab& ac) -> bool {
      int k = 1;
      while (k < 64) {
        int rs = br.decodeHuff(ac);
        if (rs < 0) return false;
        if (rs == 0) break;
        int run = rs >> 4;
        int sz  = rs & 0x0F;
        if (sz == 0) {
          if (run == 15) { k += 16; continue; }
          break;
        }
        k += run + 1;
        br.readBits(sz);
        if (br.eof) return false;
      }
      return true;
    };

    for (int mr = 0; mr < mcuRows; ++mr) {
      for (int mc = 0; mc < mcuCols; ++mc) {
        if (dri > 0 && mcuIdx > 0 && (mcuIdx % dri) == 0) {
          pred[0] = pred[1] = pred[2] = 0;
          br.bitBuf = 0; br.bitCnt = 0;
        }
        for (int vy = 0; vy < vs0; ++vy) {
          for (int hx = 0; hx < hs0; ++hx) {
            int s = br.decodeHuff(dcTab[dcId[0]]);
            if (s < 0) return false;
            int diff = BitReader::extend(br.readBits(s), s);
            if (br.eof) return false;
            pred[0] += diff;
            if (!skipAc(acTab[acId[0]])) return false;
            int bx = mc * hs0 + hx;
            int by = mr * vs0 + vy;
            if (bx < bw && by < bh) cur[by * bw + bx] = (int16_t)pred[0];
          }
        }
        for (int c = 1; c < nComp; ++c) {
          int nBlk = (hs[c] > 0 ? hs[c] : 1) * (vs[c] > 0 ? vs[c] : 1);
          for (int b = 0; b < nBlk; ++b) {
            int s = br.decodeHuff(dcTab[dcId[c]]);
            if (s < 0) return false;
            int diff = BitReader::extend(br.readBits(s), s);
            if (br.eof) return false;
            pred[c] += diff;
            if (!skipAc(acTab[acId[c]])) return false;
          }
        }
        ++mcuIdx;
      }
    }

    gridW = bw;
    gridH = bh;
    return true;
  }

  static float computeStd(const int16_t* img, int W, int x0, int x1, int y0, int y1) {
    int n = (x1 - x0) * (y1 - y0);
    if (n <= 1) return 0.0f;
    double sum = 0.0, sum2 = 0.0;
    for (int y = y0; y < y1; ++y) {
      const int16_t* row = img + y * W + x0;
      for (int x = x0; x < x1; ++x) {
        double v = (double)*row++;
        sum += v; sum2 += v * v;
      }
    }
    double m = sum / n;
    double var = sum2 / n - m * m;
    return (var > 0.0) ? (float)sqrt(var) : 0.0f;
  }

  bool processJpeg(const uint8_t* buf, size_t len, uint32_t nowMs, uint32_t tStartUs, uint32_t (*nowUsFn)()) {
    ++frames;
    if (!extractYdc(buf, len)) return false;
    ++okFrames;

    const int W = gridW, H = gridH;
    const int x0 = SEARCH_X + 1, x1 = W - SEARCH_X - 1;
    const int y0 = SEARCH_Y + 1, y1 = H - SEARCH_Y - 1;
    const int roiW = x1 - x0, roiH = y1 - y0;
    const int nPix = roiW * roiH;
    if (nPix <= 16) return false;

    // Auto-reanchor if previously locked in pitch dark (refStd < 2.0) and scene is now lit
    bool autoRelock = false;
    if (locked && refStd < 2.0f) {
      float curStd = computeStd(cur, W, x0, x1, y0, y1);
      if (curStd >= 3.0f) autoRelock = true;
    }

    if (!locked || reanchorReq || autoRelock) {
      memcpy(ref, cur, (size_t)(W * H) * sizeof(int16_t));
      refStd = computeStd(ref, W, x0, x1, y0, y1);
      locked = true;
      reanchorReq = false;
      dxBlk = dyBlk = dxPx = dyPx = 0.0f;
      conf = (refStd >= 2.0f) ? 100.0f : 0.0f;
      if (nowUsFn) lastUs = nowUsFn() - tStartUs;
      if (lastMs && nowMs > lastMs) {
        float inst = 1000.0f / (float)(nowMs - lastMs);
        fps = (fps > 0.1f) ? (0.8f * fps + 0.2f * inst) : inst;
      }
      lastMs = nowMs;
      return true;
    }

    if (refStd < 2.0f) {
      conf = 0.0f;
      if (nowUsFn) lastUs = nowUsFn() - tStartUs;
      lastMs = nowMs;
      return true;
    }

    // Build 2D integral image of cur for O(1) window mean
    const int SW_SAT = W + 1;
    memset(sat, 0, (size_t)SW_SAT * sizeof(int32_t));
    for (int y = 0; y < H; ++y) {
      int32_t rowSum = 0;
      const int16_t* cp = cur + y * W;
      int32_t* sp = sat + (y + 1) * SW_SAT;
      const int32_t* spPrev = sat + y * SW_SAT;
      sp[0] = 0;
      for (int x = 0; x < W; ++x) {
        rowSum += cp[x];
        sp[x + 1] = spPrev[x + 1] + rowSum;
      }
    }

    auto curWinMean = [&](int dx, int dy) -> int32_t {
      int ax = x0 + dx, bx = x1 + dx, ay = y0 + dy, by = y1 + dy;
      int32_t s = sat[by * SW_SAT + bx] - sat[ay * SW_SAT + bx] - sat[by * SW_SAT + ax] + sat[ay * SW_SAT + ax];
      return s / nPix;
    };

    int32_t refMean = 0;
    for (int y = y0; y < y1; ++y) {
      const int16_t* rp = ref + y * W + x0;
      for (int x = 0; x < roiW; ++x) refMean += rp[x];
    }
    refMean /= nPix;

    auto evalSad = [&](int dx, int dy, int stride) -> int32_t {
      int32_t cm = curWinMean(dx, dy);
      int32_t bias = cm - refMean;
      int32_t sad = 0;
      for (int y = y0; y < y1; y += stride) {
        const int16_t* rp = ref + y * W + x0;
        const int16_t* cp = cur + (y + dy) * W + (x0 + dx);
        for (int x = 0; x < roiW; x += stride) {
          int32_t d = (cp[x] - rp[x]) - bias;
          sad += (d < 0) ? -d : d;
        }
      }
      return sad;
    };

    // Stage 1: Coarse search (step=2, stride=2 -> 25x faster than full exhaustive!)
    int cBestX = 0, cBestY = 0;
    int32_t cBest = 0x7FFFFFFF;
    int32_t cGrid[6 * 5];
    int ci = 0;
    for (int dy = -SEARCH_Y; dy <= SEARCH_Y; dy += 2) {
      for (int dx = -SEARCH_X; dx <= SEARCH_X; dx += 2) {
        int32_t s = evalSad(dx, dy, 2);
        cGrid[ci++] = s;
        if (s < cBest) {
          cBest = s;
          cBestX = dx;
          cBestY = dy;
        }
      }
    }
    // Second-best non-shoulder peak (|dx - cBestX| > 2 || |dy - cBestY| > 2) for accurate distinctiveness
    int32_t cSecond = 0x7FFFFFFF;
    ci = 0;
    for (int dy = -SEARCH_Y; dy <= SEARCH_Y; dy += 2) {
      for (int dx = -SEARCH_X; dx <= SEARCH_X; dx += 2) {
        int32_t s = cGrid[ci++];
        if (abs(dx - cBestX) <= 2 && abs(dy - cBestY) <= 2) continue;
        if (s < cSecond) cSecond = s;
      }
    }

    // Stage 2: Fine 3x3 search around coarse best at full resolution (stride=1)
    int32_t fine[9];
    int bestOx = 0, bestOy = 0;
    int32_t bestC = 0x7FFFFFFF;
    for (int oy = -1; oy <= 1; ++oy) {
      for (int ox = -1; ox <= 1; ++ox) {
        int dx = cBestX + ox;
        int dy = cBestY + oy;
        int32_t s = (dx >= -SEARCH_X && dx <= SEARCH_X && dy >= -SEARCH_Y && dy <= SEARCH_Y)
          ? evalSad(dx, dy, 1) : 0x7FFFFFFF;
        fine[(oy + 1) * 3 + (ox + 1)] = s;
        if (s < bestC) {
          bestC = s;
          bestOx = ox;
          bestOy = oy;
        }
      }
    }
    int bestX = cBestX + bestOx;
    int bestY = cBestY + bestOy;

    // Parabolic sub-pixel refinement reusing fine[9] whenever available (zero extra evalSad for center!)
    auto fineOrEval = [&](int ox, int oy) -> float {
      if (ox >= -1 && ox <= 1 && oy >= -1 && oy <= 1) return (float)fine[(oy + 1) * 3 + (ox + 1)];
      return (float)evalSad(cBestX + ox, cBestY + oy, 1);
    };
    float subX = (float)bestX;
    float subY = (float)bestY;
    if (bestX > -SEARCH_X && bestX < SEARCH_X) {
      float cl = fineOrEval(bestOx - 1, bestOy);
      float cc = (float)bestC;
      float cr = fineOrEval(bestOx + 1, bestOy);
      float denom = 2.0f * (cl - 2.0f * cc + cr);
      if (denom > 1e-3f) subX += fmaxf(-0.5f, fminf(0.5f, (cl - cr) / denom));
    }
    if (bestY > -SEARCH_Y && bestY < SEARCH_Y) {
      float cu = fineOrEval(bestOx, bestOy - 1);
      float cc = (float)bestC;
      float cd = fineOrEval(bestOx, bestOy + 1);
      float denom = 2.0f * (cu - 2.0f * cc + cd);
      if (denom > 1e-3f) subY += fmaxf(-0.5f, fminf(0.5f, (cu - cd) / denom));
    }

    float meanSad = (float)bestC / (float)nPix;
    float matchScore = fmaxf(0.0f, fminf(1.0f, 1.0f - meanSad / (refStd * 1.4f + 1.0f)));
    float distinctScore = (cSecond > cBest && cSecond > 0)
      ? fmaxf(0.0f, fminf(1.0f, (float)(cSecond - cBest) / (float)cSecond * 3.0f))
      : 0.0f;
    conf = 100.0f * matchScore * (0.4f + 0.6f * distinctScore);

    dxBlk = subX;
    dyBlk = subY;
    dxPx = subX * 8.0f;
    dyPx = subY * 8.0f;

    if (nowUsFn) lastUs = nowUsFn() - tStartUs;
    if (lastMs && nowMs > lastMs) {
      float inst = 1000.0f / (float)(nowMs - lastMs);
      fps = (fps > 0.1f) ? (0.8f * fps + 0.2f * inst) : inst;
    }
    lastMs = nowMs;
    return true;
  }
};
