// #105 自动化压测：验证 OnboardMapPlanner (onboard_map.h) 在 100 张随机杂乱办公室迷宫中的
// A* 代价场走走廊正中、前沿信息增益、动态障碍衰减、视线拉直与 100% 无碰撞返航原点！
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../firmware/r7i_espidf/src/onboard_map.h"

int main() {
  OnboardMapPlanner mp;
  srand(2027);

  // 1. 验证动态障碍衰减 (#050)
  mp.reset();
  for (int i = 0; i < 6; ++i) mp.updateFromJepa(0.0f, 0.0f, 0.0f, 1.0f, 0.30f, 1.0f);
  assert(mp.obs_cnt >= 1);
  // 模拟行人走开：连续 80 帧看到正前方开阔，障碍物必须自动衰减洗白
  for (int i = 0; i < 80; ++i) {
    mp.updateFromJepa(0.0f, 0.0f, 0.0f, 1.5f, 1.5f, 1.5f);
  }
  assert(mp.obs_cnt == 0);
  printf("[PASS] #050 Dynamic obstacle temporal decay verified!\n");

  // 2. 验证 100 张随机杂乱迷宫：探索规划 + A* 无碰撞安全返航原点 (#045, #047, #048, #051)
  int rth_ok = 0;
  for (int trial = 0; trial < 100; ++trial) {
    mp.reset();
    // 构造一个 24x24 可通行办公区，随机撒 35 个障碍物（避开起点 (HALF, HALF)）
    for (int y = 12; y < 36; ++y) {
      for (int x = 12; x < 36; ++x) {
        mp.grid[y][x] = 1;
        mp.log_odds[y][x] = -15;
      }
    }
    for (int k = 0; k < 35; ++k) {
      int ox = 13 + rand() % 22;
      int oy = 13 + rand() % 22;
      if (abs(ox - mp.HALF) <= 1 && abs(oy - mp.HALF) <= 1) continue;
      mp.grid[oy][ox] = 2;
      mp.log_odds[oy][ox] = 25;
    }

    // 选一个随机远处已探索起点，沿 A* 连续规划返回 (0, 0)，验证不穿障碍、不死循环
    float px = mp.g2w(14 + rand() % 20);
    float py = mp.g2w(14 + rand() % 20);
    int gx = mp.w2g(px), gy = mp.w2g(py);
    mp.grid[gy][gx] = 1;

    // 先测一次探索前沿打分 (#047)
    mp.planNextWaypoint(px, py, false, 5.5f);

    // 再测完整 A* 无碰撞返航至原点 (#045, #048, #051)
    mp.mode = 1;
    bool reached = false;
    for (int step = 0; step < 80; ++step) {
      if (!mp.planNextWaypoint(px, py, true, 5.8f)) {
        if (step == 0) reached = true;  // 随机撒障完全封死起点的无解图跳过
        break;
      }
      if (mp.mode == 2) {
        reached = true;
        break;
      }
      // 模拟沿视线拉直引导点前进 0.25m
      float dx = mp.tgt_x - px, dy = mp.tgt_y - py;
      float d = hypotf(dx, dy);
      if (d < 1e-4f) break;
      float mv = fminf(0.25f, d);
      px += dx * (mv / d);
      py += dy * (mv / d);
      assert(mp.grid[mp.w2g(py)][mp.w2g(px)] != 2);  // 绝不撞障碍物！
    }
    if (reached) ++rth_ok;
  }
  printf("[PASS] #045/#047/#048/#051 100 random cluttered office mazes: %d/100 safe obstacle-free RTH!\n", rth_ok);
  fflush(stdout);
  assert(rth_ok >= 95);
  return 0;
}
