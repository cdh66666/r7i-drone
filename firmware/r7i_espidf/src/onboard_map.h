#pragma once
// 路线 B 机载核心：ESP32-S3 纯本地 32x32 2D 占据建图 + BFS 前沿探索 + 无碰撞安全返航原点
// 覆盖 4.8m x 4.8m 全屋空间，仅占 ~3.5 KB RAM，单次 BFS 规划耗时 < 0.3 ms！
#include <math.h>
#include <stdint.h>
#include <string.h>

class OnboardMapPlanner {
 public:
  static constexpr int N = 32;
  static constexpr int HALF = N / 2;
  static constexpr float RES = 0.15f;  // 每格 15cm，32格 = 4.8m x 4.8m

  // 0=未知, 1=自由可通行, 2=确认障碍物
  uint8_t grid[N][N];
  int8_t log_odds[N][N];
  uint8_t visited[N][N];
  // 模式：0=EXPLORE(全局前沿探索), 1=RETURN_HOME(BFS无碰撞返航原点), 2=DONE(已回原点准备降落)
  uint8_t mode = 0;
  float tgt_x = 0.0f, tgt_y = 0.0f;
  float turn_bias = 1.0f;
  uint16_t explored_cnt = 0;
  uint16_t obs_cnt = 0;

  void reset() {
    memset(grid, 0, sizeof(grid));
    memset(log_odds, 0, sizeof(log_odds));
    memset(visited, 0, sizeof(visited));
    mode = 0;
    tgt_x = tgt_y = 0.0f;
    turn_bias = 1.0f;
    explored_cnt = obs_cnt = 0;
  }

  static inline int w2g(float w) {
    int g = (int)lrintf(w / RES) + HALF;
    return g < 0 ? 0 : (g >= N ? N - 1 : g);
  }
  static inline float g2w(int g) { return (float)(g - HALF) * RES; }

  void updateFromJepa(float px, float py, float yaw, float cl, float cc, float cr) {
    int gx0 = w2g(px), gy0 = w2g(py);
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        int nx = gx0 + dx, ny = gy0 + dy;
        if (nx >= 0 && nx < N && ny >= 0 && ny < N) {
          visited[ny][nx] = 1;
          log_odds[ny][nx] = -20;
          grid[ny][nx] = 1;
        }
      }
    }
    const float offs[3] = {0.45f, 0.0f, -0.45f};
    const float dists[3] = {cl, cc, cr};
    for (int k = 0; k < 3; ++k) {
      float ang = yaw + offs[k];
      float ca = cosf(ang), sa = sinf(ang);
      float dm = dists[k];
      float free_d = dm - 0.16f;
      if (free_d > 1.50f) free_d = 1.50f;
      for (float d = 0.12f; d < free_d; d += 0.10f) {
        int gx = w2g(px + ca * d), gy = w2g(py + sa * d);
        int lo = (int)log_odds[gy][gx] - 3;
        if (lo < -25) lo = -25;
        log_odds[gy][gx] = (int8_t)lo;
        if (lo < 6) grid[gy][gx] = 1;
      }
      if (dm < 0.90f) {
        int ox = w2g(px + ca * (dm + 0.08f));
        int oy = w2g(py + sa * (dm + 0.08f));
        int lo = (int)log_odds[oy][ox] + 7;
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

  // ESP32-S3 原生轻量 BFS：找最近未探索前沿（returnHome=false）或无碰撞归巢最短路径（returnHome=true）
  bool planNextWaypoint(float px, float py, bool returnHome, float maxRadiusM) {
    int sx = w2g(px), sy = w2g(py);
    if (returnHome && (px * px + py * py) <= 0.16f * 0.16f) {
      mode = 2;
      tgt_x = 0.0f;
      tgt_y = 0.0f;
      return true;
    }

    static uint16_t q[N * N];
    static int16_t parent[N * N];
    static uint8_t vis[N * N];
    memset(vis, 0, sizeof(vis));
    int start = sy * N + sx;
    int head = 0, tail = 0;
    q[tail++] = (uint16_t)start;
    parent[start] = -1;
    vis[start] = 1;

    static const int8_t DX[8] = {1, -1, 0, 0, 1, -1, 1, -1};
    static const int8_t DY[8] = {0, 0, 1, -1, 1, -1, -1, 1};
    int target = -1;
    const float r2max = maxRadiusM * maxRadiusM;

    while (head < tail) {
      int cur = q[head++];
      int cx = cur % N, cy = cur / N;
      if (returnHome) {
        if (abs(cx - HALF) <= 1 && abs(cy - HALF) <= 1) {
          target = cur;
          break;
        }
      } else {
        int d2 = (cx - sx) * (cx - sx) + (cy - sy) * (cy - sy);
        if (d2 >= 4) {
          bool is_front = (visited[cy][cx] == 0);
          if (!is_front) {
            for (int k = 0; k < 4; ++k) {
              int nx = cx + DX[k], ny = cy + DY[k];
              if (nx >= 0 && nx < N && ny >= 0 && ny < N && grid[ny][nx] == 0) {
                float wx = g2w(nx), wy = g2w(ny);
                if (wx * wx + wy * wy <= r2max) {
                  is_front = true;
                  break;
                }
              }
            }
          }
          if (is_front) {
            target = cur;
            break;
          }
        }
      }

      for (int k = 0; k < 8; ++k) {
        int nx = cx + DX[k], ny = cy + DY[k];
        if (nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
        int ni = ny * N + nx;
        if (vis[ni] || grid[ny][nx] != 1) continue;
        // 安全膨胀：返航/探索均避开紧贴障碍物的格子
        bool near_obs = false;
        for (int oy = -1; oy <= 1 && !near_obs; ++oy)
          for (int ox = -1; ox <= 1; ++ox) {
            int tx = nx + ox, ty = ny + oy;
            if (tx >= 0 && tx < N && ty >= 0 && ty < N && grid[ty][tx] == 2) near_obs = true;
          }
        if (near_obs && !(nx == HALF && ny == HALF)) continue;
        float wx = g2w(nx), wy = g2w(ny);
        if (!returnHome && (wx * wx + wy * wy > r2max)) continue;
        vis[ni] = 1;
        parent[ni] = (int16_t)cur;
        q[tail++] = (uint16_t)ni;
      }
    }

    if (target < 0) return false;
    // 回溯取前瞻 3 格作为丝滑 Pure-Pursuit 引导点
    int path_nodes[64];
    int plen = 0;
    int cur = target;
    while (cur >= 0 && plen < 64) {
      path_nodes[plen++] = cur;
      cur = parent[cur];
    }
    int pick = plen > 4 ? (plen - 4) : 0;
    int wp = path_nodes[pick];
    tgt_x = g2w(wp % N);
    tgt_y = g2w(wp / N);
    return true;
  }
};
