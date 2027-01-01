#pragma once
// V6.2 机载核心：ESP32-S3 纯本地 48x48 (12m x 12m) 2D 占据建图 + 代价场 A* 全局规划
// 已集成优化：#045(A*代价场走走廊正中) #047(前沿信息增益打分) #048(实时返航距离估算) #050(动态障碍衰减) #051(视线拉直)
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

class OnboardMapPlanner {
 public:
  static constexpr int N = 48;
  static constexpr int HALF = N / 2;
  static constexpr float RES = 0.25f;  // 每格 25cm，48格 = 12m x 12m

  // 0=未知, 1=自由可通行, 2=确认障碍物
  uint8_t grid[N][N];
  int8_t log_odds[N][N];
  uint8_t visited[N][N];
  uint8_t blacklist[N][N];  // #054 不可达前沿黑名单
  int origin_gx = HALF, origin_gy = HALF;  // #046 滑动窗口世界原点（突破 12x12m 限制）
  uint8_t mode = 0;  // 0=探索, 1=A*无碰撞返航, 2=已回原点降落
  float tgt_x = 0.0f, tgt_y = 0.0f;
  float rth_dist_m = 0.0f;
  uint16_t explored_cnt = 0;
  uint16_t obs_cnt = 0;
  uint32_t decay_tick = 0;

  void reset() {
    memset(grid, 0, sizeof(grid));
    memset(log_odds, 0, sizeof(log_odds));
    memset(visited, 0, sizeof(visited));
    memset(blacklist, 0, sizeof(blacklist));
    origin_gx = HALF;
    origin_gy = HALF;
    mode = 0;
    tgt_x = tgt_y = rth_dist_m = 0.0f;
    explored_cnt = obs_cnt = 0;
    decay_tick = 0;
  }

  inline int w2gX(float w) const {
    int g = (int)lrintf(w / RES) + origin_gx;
    return g < 0 ? 0 : (g >= N ? N - 1 : g);
  }
  inline int w2gY(float w) const {
    int g = (int)lrintf(w / RES) + origin_gy;
    return g < 0 ? 0 : (g >= N ? N - 1 : g);
  }
  inline float g2wX(int g) const { return (float)(g - origin_gx) * RES; }
  inline float g2wY(int g) const { return (float)(g - origin_gy) * RES; }
  static inline int w2g(float w) {
    int g = (int)lrintf(w / RES) + HALF;
    return g < 0 ? 0 : (g >= N ? N - 1 : g);
  }
  static inline float g2w(int g) { return (float)(g - HALF) * RES; }

  // #046 滑动窗口平移（Rolling Occupancy Grid）：飞机接近边缘时整图平移，突破固定 12x12m 限制
  void shiftWindow(int dx, int dy) {
    if (dx == 0 && dy == 0) return;
    static uint8_t ng[N][N], nv[N][N], nb[N][N];
    static int8_t nl[N][N];
    memset(ng, 0, sizeof(ng));
    memset(nv, 0, sizeof(nv));
    memset(nb, 0, sizeof(nb));
    memset(nl, 0, sizeof(nl));
    for (int y = 0; y < N; ++y) {
      int sy = y + dy;
      if (sy < 0 || sy >= N) continue;
      for (int x = 0; x < N; ++x) {
        int sx = x + dx;
        if (sx < 0 || sx >= N) continue;
        ng[y][x] = grid[sy][sx];
        nl[y][x] = log_odds[sy][sx];
        nv[y][x] = visited[sy][sx];
        nb[y][x] = blacklist[sy][sx];
      }
    }
    memcpy(grid, ng, sizeof(grid));
    memcpy(log_odds, nl, sizeof(log_odds));
    memcpy(visited, nv, sizeof(visited));
    memcpy(blacklist, nb, sizeof(blacklist));
    origin_gx -= dx;
    origin_gy -= dy;
  }

  // #054 标记当前不可达前沿进入黑名单，不再反复死磕
  void blacklistTarget(float wx, float wy) {
    int gx = w2gX(wx), gy = w2gY(wy);
    if (blacklist[gy][gx] < 250) blacklist[gy][gx] += 1;
  }

  void updateFromJepa(float px, float py, float yaw, float cl, float cc, float cr) {
    // #046 若飞机逼近地图边界 6 格以内且不在返航模式，自动滑动窗口扩展探索空间
    int gx0 = w2gX(px), gy0 = w2gY(py);
    if (mode == 0) {
      int sdx = (gx0 < 6) ? -6 : (gx0 > N - 7 ? 6 : 0);
      int sdy = (gy0 < 6) ? -6 : (gy0 > N - 7 ? 6 : 0);
      if (sdx != 0 || sdy != 0) {
        shiftWindow(sdx, sdy);
        gx0 = w2gX(px);
        gy0 = w2gY(py);
      }
    }
    // RES=25cm 时仅标记机身所在格为已访问自由区，避免 3x3=75cm 大块覆盖掉 30cm 处的近距障碍！
    visited[gy0][gx0] = 1;
    log_odds[gy0][gx0] = -20;
    grid[gy0][gx0] = 1;

    // #050 动态障碍物衰减：每 12 帧对旧障碍缓慢衰减，行人走开后通道自动恢复可通行
    if ((++decay_tick % 12u) == 0u) {
      for (int y = 0; y < N; ++y) {
        for (int x = 0; x < N; ++x) {
          if (log_odds[y][x] > 0) {
            log_odds[y][x] -= 1;
            if (log_odds[y][x] < 6 && grid[y][x] == 2) grid[y][x] = 1;
          }
        }
      }
    }

    const float offs[3] = {0.45f, 0.0f, -0.45f};
    const float dists[3] = {cl, cc, cr};
    // 先写全部自由射线，再写末端障碍命中，防止 25cm 粗网格下相邻侧射线误擦除正前障碍！
    for (int k = 0; k < 3; ++k) {
      float ang = yaw + offs[k];
      float ca = cosf(ang), sa = sinf(ang);
      float dm = dists[k];
      float free_d = dm - 0.18f;
      if (free_d > 2.00f) free_d = 2.00f;
      for (float d = 0.18f; d < free_d; d += 0.15f) {
        int gx = w2gX(px + ca * d), gy = w2gY(py + sa * d);
        int lo = (int)log_odds[gy][gx] - 3;
        if (lo < -25) lo = -25;
        log_odds[gy][gx] = (int8_t)lo;
        if (lo < 6) grid[gy][gx] = 1;
      }
    }
    for (int k = 0; k < 3; ++k) {
      float ang = yaw + offs[k];
      float ca = cosf(ang), sa = sinf(ang);
      float dm = dists[k];
      if (dm < 0.42f) {
        int ox = w2gX(px + ca * (dm + 0.06f));
        int oy = w2gY(py + sa * (dm + 0.06f));
        int lo = (int)log_odds[oy][ox] + 8;
        if (lo > 30) lo = 30;
        log_odds[oy][ox] = (int8_t)lo;
        if (lo >= 10) grid[oy][ox] = 2;
      }
    }

    uint16_t ec = 0, oc = 0;
    for (int y = 0; y < N; ++y)
      for (int x = 0; x < N; ++x) {
        if (grid[y][x] == 1) ++ec;
        else if (grid[y][x] == 2) ++oc;
      }
    explored_cnt = ec;
    obs_cnt = oc;
  }

  // #051 视线无障碍检测（Bresenham 直线拉直）
  bool hasLineOfSight(int x0, int y0, int x1, int y1) const {
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    int cx = x0, cy = y0;
    while (true) {
      if (cx < 0 || cx >= N || cy < 0 || cy >= N) return false;
      if (grid[cy][cx] == 2) return false;
      if (cx == x1 && cy == y1) return true;
      int e2 = 2 * err;
      int nx = cx, ny = cy;
      if (e2 >= dy) { err += dy; nx += sx; }
      if (e2 <= dx) { err += dx; ny += sy; }
      // 禁止斜穿障碍物拐角！
      if (nx != cx && ny != cy) {
        if (grid[cy][nx] == 2 || grid[ny][cx] == 2) return false;
      }
      cx = nx; cy = ny;
    }
  }

  // #045 A* 代价场 + #047 前沿信息增益打分 + #048 实时返航距离 + #052 原点精对准 + #054 黑名单 + #057 沿墙兜底
  bool planNextWaypoint(float px, float py, bool returnHome, float maxRadiusM) {
    int sx = w2gX(px), sy = w2gY(py);
    const int hx = origin_gx < 0 ? 0 : (origin_gx >= N ? N - 1 : origin_gx);
    const int hy = origin_gy < 0 ? 0 : (origin_gy >= N ? N - 1 : origin_gy);
    // #052 返航最后 15cm 精准归巢收敛判定
    if (returnHome && (px * px + py * py) <= 0.16f * 0.16f) {
      mode = 2;
      tgt_x = 0.0f;
      tgt_y = 0.0f;
      rth_dist_m = 0.0f;
      return true;
    }

    static uint16_t dist_g[N * N];
    static int16_t parent[N * N];
    static uint8_t closed[N * N];
    static uint16_t heap_idx[N * N];
    static uint16_t heap_f[N * N];
    memset(closed, 0, sizeof(closed));
    for (int i = 0; i < N * N; ++i) {
      dist_g[i] = 65000;
      parent[i] = -1;
    }

    int start = sy * N + sx;
    dist_g[start] = 0;
    int hsz = 0;
    auto push = [&](uint16_t node, uint16_t f) {
      int i = hsz++;
      heap_idx[i] = node;
      heap_f[i] = f;
      while (i > 0) {
        int p = (i - 1) >> 1;
        if (heap_f[p] <= heap_f[i]) break;
        uint16_t ti = heap_idx[p], tf = heap_f[p];
        heap_idx[p] = heap_idx[i]; heap_f[p] = heap_f[i];
        heap_idx[i] = ti; heap_f[i] = tf;
        i = p;
      }
    };
    auto pop = [&]() -> uint16_t {
      uint16_t top = heap_idx[0];
      --hsz;
      if (hsz > 0) {
        heap_idx[0] = heap_idx[hsz];
        heap_f[0] = heap_f[hsz];
        int i = 0;
        while (true) {
          int l = (i << 1) + 1, r = l + 1, sm = i;
          if (l < hsz && heap_f[l] < heap_f[sm]) sm = l;
          if (r < hsz && heap_f[r] < heap_f[sm]) sm = r;
          if (sm == i) break;
          uint16_t ti = heap_idx[i], tf = heap_f[i];
          heap_idx[i] = heap_idx[sm]; heap_f[i] = heap_f[sm];
          heap_idx[sm] = ti; heap_f[sm] = tf;
          i = sm;
        }
      }
      return top;
    };

    push((uint16_t)start, 0);
    static const int8_t DX[8] = {1, -1, 0, 0, 1, -1, 1, -1};
    static const int8_t DY[8] = {0, 0, 1, -1, 1, -1, -1, 1};
    static const uint8_t STEP[8] = {10, 10, 10, 10, 14, 14, 14, 14};

    int target = -1;
    int best_front = -1;
    int best_score = -999999;
    const float r2max = maxRadiusM * maxRadiusM;
    int expanded = 0;

    while (hsz > 0 && expanded < 900) {
      uint16_t cur = pop();
      if (closed[cur]) continue;
      closed[cur] = 1;
      ++expanded;
      int cx = cur % N, cy = cur / N;

      if (returnHome) {
        if (cx == hx && cy == hy) {
          target = cur;
          break;
        }
      } else {
        int d2 = (cx - sx) * (cx - sx) + (cy - sy) * (cy - sy);
        if (d2 >= 4 && blacklist[cy][cx] < 2) {
          int unk = 0;
          for (int k = 0; k < 4; ++k) {
            int nx = cx + DX[k], ny = cy + DY[k];
            if (nx >= 0 && nx < N && ny >= 0 && ny < N && grid[ny][nx] == 0) {
              float wx = g2wX(nx), wy = g2wY(ny);
              if (wx * wx + wy * wy <= r2max) ++unk;
            }
          }
          if (unk > 0 || visited[cy][cx] == 0) {
            // #047 信息增益打分：未知邻格越多分数越高，减去路径代价，优先探索大片未知区！
            int score = unk * 28 + (visited[cy][cx] == 0 ? 12 : 0) - (int)(dist_g[cur] / 2) - blacklist[cy][cx] * 40;
            if (score > best_score) {
              best_score = score;
              best_front = cur;
            }
          }
        }
      }

      for (int k = 0; k < 8; ++k) {
        int nx = cx + DX[k], ny = cy + DY[k];
        if (nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
        int ni = ny * N + nx;
        if (closed[ni] || grid[ny][nx] != 1) continue;
        // 禁止 8 邻域斜穿障碍物拐角！
        if (k >= 4 && (grid[cy][nx] == 2 || grid[ny][cx] == 2)) continue;
        float wx = g2wX(nx), wy = g2wY(ny);
        if (!returnHome && (wx * wx + wy * wy > r2max)) continue;
        // #045 软代价场：紧邻障碍物的格子可通行（穿窄缝）但增加 +8 代价，优先走走廊正中！
        uint16_t pen = 0;
        for (int oy = -1; oy <= 1 && !pen; ++oy)
          for (int ox = -1; ox <= 1; ++ox) {
            int tx = nx + ox, ty = ny + oy;
            if (tx >= 0 && tx < N && ty >= 0 && ty < N && grid[ty][tx] == 2) pen = 8;
          }
        uint16_t ng = dist_g[cur] + STEP[k] + pen;
        if (ng < dist_g[ni]) {
          dist_g[ni] = ng;
          parent[ni] = (int16_t)cur;
          uint16_t h = returnHome ? (uint16_t)(10 * (abs(nx - hx) + abs(ny - hy))) : 0;
          push((uint16_t)ni, (uint16_t)(ng + h));
        }
      }
    }

    if (!returnHome) target = best_front;
    if (target < 0) {
      // #057 右手法则沿墙探索兜底：全局前沿暂不可达时，挑选最近未访问自由邻格脱困
      if (!returnHome) {
        for (int k = 0; k < 8; ++k) {
          int nx = sx + DX[k], ny = sy + DY[k];
          if (nx >= 0 && nx < N && ny >= 0 && ny < N && grid[ny][nx] == 1 && !visited[ny][nx]) {
            tgt_x = g2wX(nx);
            tgt_y = g2wY(ny);
            return true;
          }
        }
      }
      return false;
    }

    int path_nodes[96];
    int plen = 0;
    int cur = target;
    while (cur >= 0 && plen < 96) {
      path_nodes[plen++] = cur;
      cur = parent[cur];
    }
    if (returnHome) {
      rth_dist_m = (float)dist_g[target] * (RES / 10.0f);
    } else {
      rth_dist_m = hypotf(px, py) * 1.25f;
    }

    // #051 视线拉直（String Pulling）：path_nodes[0]=终点, path_nodes[plen-1]=起点；绝不选回起点本身！
    int pick = (plen >= 2) ? (plen - 2) : 0;
    int max_check = plen > 7 ? (plen - 7) : 0;
    for (int i = max_check; i < plen - 1; ++i) {
      int wx_g = path_nodes[i] % N, wy_g = path_nodes[i] / N;
      if (hasLineOfSight(sx, sy, wx_g, wy_g)) {
        pick = i;
        break;
      }
    }
    int wp = path_nodes[pick];
    tgt_x = g2wX(wp % N);
    tgt_y = g2wY(wp / N);
    return true;
  }
};
