#pragma once
#include <stdint.h>
#include <stdio.h>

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
};

constexpr const char* BB_CSV =
    "ms,dtUs,execUs,pxMm,pyMm,altEst,roll,pitch,vb,thr,yaw,flowSeq,tofSeq,fdx,fdy,fq,trustPct,eff,hov,arm,"
    "fault,boot,seq,axMg,ayMg,azMg,gxMdps,gyMdps,gzMdps,m0,m1,m2,m3,imuAge,flowAge,tofAge,rangeMm,altCm\n";

inline int formatSample(char* line, size_t cap, const BbSample& s) {
  int n = snprintf(line, cap,
                   "%lu,%u,%u,%d,%d,%d,%.1f,%.1f,%u,%u,%.1f,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,"
                   "%lu,%lu,%d,%d,%d,%ld,%ld,%ld,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                   (unsigned long)s.ms, s.dtUs, s.execUs, s.pxMm, s.pyMm, s.altMm, s.roll10 * 0.1,
                   s.pitch10 * 0.1, s.vbMv, s.thr, s.yaw10 * 0.1, (unsigned long)s.flowSeq,
                   (unsigned long)s.tofSeq, s.dx, s.dy, s.quality, s.trust, s.eff, s.mode, s.armed, s.fault,
                   (unsigned long)s.boot, (unsigned long)s.seq, s.ax, s.ay, s.az, (long)s.gx, (long)s.gy,
                   (long)s.gz, s.motor[0], s.motor[1], s.motor[2], s.motor[3], s.imuAge, s.flowAge, s.tofAge,
                   s.rangeMm, s.altCm);
  return n > 0 && (size_t)n < cap ? n : -1;
}
