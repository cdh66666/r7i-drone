#pragma once
#include <stdint.h>
#include <stdio.h>

// Camera time is first DMA buffer time on the same monotonic clock as the control loop.
// Pixel offsets are relative to a visual reference, not metric motion or velocity.
struct BbCamera {
  uint32_t seq, ms;
  int16_t dx100, dy100;
  uint16_t confidence10, edges;
};

inline BbCamera newCameraSample(BbCamera sample, uint32_t start, uint32_t now, uint32_t& last) {
  if (!sample.seq || sample.seq == last || (int32_t)(sample.ms - start) < 0 || now - sample.ms > 200)
    return {};
  last = sample.seq;
  return sample;
}

struct BbSample {
  uint32_t ms, flowSeq, tofSeq;
  uint16_t dtUs, execUs;
  int16_t pxMm, pyMm, altMm, roll10, pitch10, yaw10, dx, dy;
  uint16_t vbMv, thr, eff;
  uint8_t quality, trust, mode, armed, fault;
  uint32_t boot, seq;
  int16_t ax, ay, az;
  int32_t gx, gy, gz;
  uint16_t motor[4];
  uint16_t imuAge, flowAge, tofAge, rangeMm, altCm;
  uint32_t cmdFrame;
  uint16_t cmdAgeMs, batMv;
  int16_t rollSp10, pitchSp10, refMm;
  BbCamera camera;
};

constexpr const char* BB_CSV =
    "ms,dtUs,execUs,pxMm,pyMm,altEst,roll,pitch,vb,thr,yaw,flowSeq,tofSeq,fdx,fdy,fq,trustPct,eff,hov,arm,"
    "fault,boot,seq,axMg,ayMg,azMg,gxMdps,gyMdps,gzMdps,m0,m1,m2,m3,imuAge,flowAge,tofAge,rangeMm,altCm,"
    "cmdFrame,cmdAgeMs,batMv,rollSp,pitchSp,refMm,camSeq,camMs,visDx,visDy,visConf,visEdges\n";

inline int formatSample(char* line, size_t cap, const BbSample& s) {
  int n = snprintf(line, cap,
                   "%lu,%u,%u,%d,%d,%d,%.1f,%.1f,%u,%u,%.1f,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,"
                   "%lu,%lu,%d,%d,%d,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u,%lu,%u,%u,%.1f,%.1f,%d,",
                   (unsigned long)s.ms, s.dtUs, s.execUs, s.pxMm, s.pyMm, s.altMm, s.roll10 * 0.1,
                   s.pitch10 * 0.1, s.vbMv, s.thr, s.yaw10 * 0.1, (unsigned long)s.flowSeq,
                   (unsigned long)s.tofSeq, s.dx, s.dy, s.quality, s.trust, s.eff, s.mode, s.armed, s.fault,
                   (unsigned long)s.boot, (unsigned long)s.seq, s.ax, s.ay, s.az, (long)s.gx, (long)s.gy,
                   (long)s.gz, s.motor[0], s.motor[1], s.motor[2], s.motor[3], s.imuAge, s.flowAge, s.tofAge,
                   s.rangeMm, s.altCm, (unsigned long)s.cmdFrame, s.cmdAgeMs, s.batMv, s.rollSp10 * 0.1,
                   s.pitchSp10 * 0.1, s.refMm);
  if (n <= 0 || (size_t)n >= cap) return -1;
  const auto& c = s.camera;
  int k = c.seq ? snprintf(line + n, cap - n, "%lu,%lu,%.2f,%.2f,%.1f,%u\n", (unsigned long)c.seq,
                           (unsigned long)c.ms, c.dx100 * .01, c.dy100 * .01, c.confidence10 * .1, c.edges)
                : snprintf(line + n, cap - n, ",,,,,\n");
  return k > 0 && (size_t)k < cap - n ? n + k : -1;
}
