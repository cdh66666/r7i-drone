#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

// Ultra-lightweight Core-0 Onboard Visual Anchor (40x30 JPEG Y-DC Extractor + Sub-pixel ZSAD Tracker)
// Works directly on OV2640 PIXFORMAT_JPEG (QVGA 320x240) with zero camera mode switch,
// zero dynamic heap allocation, and < 1.5 ms compute time on ESP32-S3 Core 0.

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
    bool     valid;
    void clear() { memset(this, 0, sizeof(*this)); }
    void build() {
      int32_t code = 0;
      int32_t idx = 0;
      for (int bits = 1; bits <= 16; ++bits) {
        valOffset[bits] = idx - code;
        if (counts[bits - 1] > 0) {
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
        if (b == 0xFF) {
          if (pos >= len) { eof = true; break; }
          uint8_t nxt = data[pos++];
          if (nxt != 0x00) {
            // Marker encountered (e.g. EOI / RST); stop bit stream cleanly
            eof = true;
            break;
          }
        }
        bitBuf = (bitBuf << 8) | b;
        bitCnt += 8;
      }
    }
    inline int readBits(int n) {
      if (n <= 0) return 0;
      fill(n);
      if (bitCnt < n) { eof = true; return 0; }
      bitCnt -= n;
      return (int)((bitBuf >> bitCnt) & ((1u << n) - 1u));
    }
    inline int decodeHuff(const HuffTab& ht) {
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

  // Scratch + anchor state (lives in static BSS/DRAM, ~4 KB total)
  HuffTab dcTab[2];
  HuffTab acTab[2];
  int16_t cur[MAX_W * MAX_H];
  int16_t ref[MAX_W * MAX_H];
  int gridW = 0;
  int gridH = 0;

  // Anchor & telemetry outputs
  bool locked = false;
  bool reanchorReq = false;
  float refStd = 0.0f;
  float dxBlk = 0.0f;     // sub-pixel shift in 8x8 blocks (+dx = scene shifted right)
  float dyBlk = 0.0f;     // sub-pixel shift in 8x8 blocks (+dy = scene shifted down)
  float dxPx = 0.0f;      // shift in QVGA pixels (dxBlk * 8)
  float dyPx = 0.0f;      // shift in QVGA pixels (dyBlk * 8)
  float conf = 0.0f;      // 0..100 confidence (%)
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

  // Decode ONLY Y-channel DC coefficients from a baseline JPEG into cur[gridW * gridH]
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

      if (m == 0xC0) {  // SOF0 baseline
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
      } else if (m == 0xC4) {  // DHT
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
      } else if (m == 0xDD) {  // DRI
        if (segLen >= 4) dri = (buf[i + 2] << 8) | buf[i + 3];
      } else if (m == 0xDA) {  // SOS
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
        if (rs == 0) break;  // EOB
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
        // Y blocks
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
        // Cb, Cr blocks (skip cleanly)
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

  // Run full visual anchor update on a JPEG frame; returns true if frame decoded & tracked
  bool processJpeg(const uint8_t* buf, size_t len, uint32_t nowMs, uint32_t tStartUs, uint32_t (*nowUsFn)()) {
    ++frames;
    if (!extractYdc(buf, len)) return false;
    ++okFrames;

    const int W = gridW, H = gridH;
    const int x0 = SEARCH_X + 1, x1 = W - SEARCH_X - 1;
    const int y0 = SEARCH_Y + 1, y1 = H - SEARCH_Y - 1;
    const int nPix = (x1 - x0) * (y1 - y0);
    if (nPix <= 16) return false;

    // Lock reference if needed
    if (!locked || reanchorReq) {
      memcpy(ref, cur, (size_t)(W * H) * sizeof(int16_t));
      // Compute reference ROI mean & std (texture check)
      double sum = 0.0, sum2 = 0.0;
      for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
          double v = (double)ref[y * W + x];
          sum += v; sum2 += v * v;
        }
      }
      double mean = sum / nPix;
      double var = sum2 / nPix - mean * mean;
      refStd = (var > 0.0) ? (float)sqrt(var) : 0.0f;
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

    // If reference has almost no texture (blank wall), report low confidence
    if (refStd < 2.0f) {
      conf = 0.0f;
      if (nowUsFn) lastUs = nowUsFn() - tStartUs;
      lastMs = nowMs;
      return true;
    }

    // Compute ref ROI mean once
    int32_t refMean = 0;
    for (int y = y0; y < y1; ++y)
      for (int x = x0; x < x1; ++x)
        refMean += ref[y * W + x];
    refMean /= nPix;

    // 2D Zero-mean SAD search over [-SEARCH_X..+SEARCH_X] x [-SEARCH_Y..+SEARCH_Y]
    const int SW = 2 * SEARCH_X + 1;
    const int SH = 2 * SEARCH_Y + 1;
    int32_t cost[(2 * SEARCH_X + 1) * (2 * SEARCH_Y + 1)];
    int bestX = 0, bestY = 0;
    int32_t bestC = 0x7FFFFFFF;
    int32_t secondC = 0x7FFFFFFF;

    for (int dy = -SEARCH_Y; dy <= SEARCH_Y; ++dy) {
      for (int dx = -SEARCH_X; dx <= SEARCH_X; ++dx) {
        int32_t curMean = 0;
        for (int y = y0; y < y1; ++y) {
          const int16_t* cp = cur + (y + dy) * W + (x0 + dx);
          for (int x = x0; x < x1; ++x) curMean += *cp++;
        }
        curMean /= nPix;

        int32_t sad = 0;
        for (int y = y0; y < y1; ++y) {
          const int16_t* rp = ref + y * W + x0;
          const int16_t* cp = cur + (y + dy) * W + (x0 + dx);
          for (int x = x0; x < x1; ++x) {
            int32_t d = (*cp++ - curMean) - (*rp++ - refMean);
            sad += (d < 0) ? -d : d;
          }
        }
        cost[(dy + SEARCH_Y) * SW + (dx + SEARCH_X)] = sad;
        if (sad < bestC) {
          bestC = sad;
          bestX = dx;
          bestY = dy;
        }
      }
    }

    // Second-best non-adjacent peak for distinctiveness confidence
    for (int dy = -SEARCH_Y; dy <= SEARCH_Y; ++dy) {
      for (int dx = -SEARCH_X; dx <= SEARCH_X; ++dx) {
        if (abs(dx - bestX) <= 1 && abs(dy - bestY) <= 1) continue;
        int32_t c = cost[(dy + SEARCH_Y) * SW + (dx + SEARCH_X)];
        if (c < secondC) secondC = c;
      }
    }

    // Parabolic sub-pixel refinement
    float subX = (float)bestX;
    float subY = (float)bestY;
    if (bestX > -SEARCH_X && bestX < SEARCH_X) {
      float cl = (float)cost[(bestY + SEARCH_Y) * SW + (bestX - 1 + SEARCH_X)];
      float cc = (float)bestC;
      float cr = (float)cost[(bestY + SEARCH_Y) * SW + (bestX + 1 + SEARCH_X)];
      float denom = 2.0f * (cl - 2.0f * cc + cr);
      if (denom > 1e-3f) subX += fmaxf(-0.5f, fminf(0.5f, (cl - cr) / denom));
    }
    if (bestY > -SEARCH_Y && bestY < SEARCH_Y) {
      float cu = (float)cost[(bestY - 1 + SEARCH_Y) * SW + (bestX + SEARCH_X)];
      float cc = (float)bestC;
      float cd = (float)cost[(bestY + 1 + SEARCH_Y) * SW + (bestX + SEARCH_X)];
      float denom = 2.0f * (cu - 2.0f * cc + cd);
      if (denom > 1e-3f) subY += fmaxf(-0.5f, fminf(0.5f, (cu - cd) / denom));
    }

    // Confidence combines normalized match quality + peak distinctiveness
    float meanSad = (float)bestC / (float)nPix;
    float matchScore = fmaxf(0.0f, fminf(1.0f, 1.0f - meanSad / (refStd * 1.4f + 1.0f)));
    float distinctScore = (secondC > bestC && secondC > 0)
      ? fmaxf(0.0f, fminf(1.0f, (float)(secondC - bestC) / (float)secondC * 3.0f))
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
