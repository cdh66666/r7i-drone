import os, pathlib, subprocess

fw_dir = pathlib.Path(__file__).resolve().parent
src = (fw_dir / "r7i_flight" / "r7i_flight.ino").read_text(encoding="utf-8")

# 1. Include esp_camera.h & esp_http_server.h after WebServer.h
inc_anchor = "#include <WebServer.h>"
inc_add = """#include <WebServer.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_cpu.h>
#include <soc/gpio_struct.h>
"""
assert src.count(inc_anchor) == 1
src = src.replace(inc_anchor, inc_add, 1)

# 1a. Calibrate VBAT_DIV against actual 4.188V bench reading (4.188/4.232 * 2.036 = 2.015)
vbat_old = "static const float VBAT_DIV  = 2.0f;"
vbat_new = "static const float VBAT_DIV  = 2.015f; // Calibrated to actual 4.188V bench reading"
assert src.count(vbat_old) == 1
src = src.replace(vbat_old, vbat_new, 1)

# 1a1. Upgrade flight control loop from 250Hz -> 500Hz (with 400kHz IMU I2C + 500Hz QMI8658 ODR)
hz_old = "static const uint32_t CTRL_HZ = 250;           // 控制任务频率"
hz_new = "static const uint32_t CTRL_HZ = 500;           // 升级到 500Hz 控制主循环 (2ms)"
assert src.count(hz_old) == 1
src = src.replace(hz_old, hz_new, 1)

# 1a1b. Fix PIN_DSHOT order for 12P straight cable 1<->4, 2<->3 swap so M1 button controls M1!
pin_old = "static const int PIN_DSHOT[4] = {4, 5, 6, 7};  // M1 左前 / M2 右前 / M3 左后 / M4 右后"
pin_new = "static const int PIN_DSHOT[4] = {7, 6, 5, 4};  // 12P直连线交叉修正：M1=IO7, M2=IO6, M3=IO5, M4=IO4"
assert src.count(pin_old) == 1
src = src.replace(pin_old, pin_new, 1)

# 1a1c. Raise phone jog & continuous spin slider max from 25%/30% to 100% (1000)
src = src.replace("  if (pm > 250) pm = 250;      // 25% 已远超起转点，再高四路同开可能真离地", "  if (pm > 1000) pm = 1000;    // 放开到 100% 台架无桨全油门测试", 1)
src = src.replace("  if (pm > 300) pm = 300;", "  if (pm > 1000) pm = 1000;", 1)
src = src.replace('<input type="range" id="spin" min="0" max="250" step="5" value="0" data-need-disarm>', '<input type="range" id="spin" min="0" max="1000" step="10" value="0" data-need-disarm>', 1)
src = src.replace('''      <button data-v="100">10%</button>
      <button data-v="150" class="on">15%</button>
      <button data-v="200">20%</button>
      <button data-v="250">25%</button>''', '''      <button data-v="100">10%</button>
      <button data-v="200" class="on">20%</button>
      <button data-v="350">35%</button>
      <button data-v="500">50%</button>
      <button data-v="750">75%</button>
      <button data-v="1000">100%</button>''', 1)

# 1a2. Bidirectional DShot300 (Inverted TX + 375kbps GCR eRPM RX -> Real RPM @ 6 pole pairs for YSIDO 1104 8600KV 9N12P!)
ds_old = """static void dshotSend(int i, uint16_t v11) {
  if (!dsOK[i]) return;
  const uint16_t f = dshotFrame(v11, false);
  for (int k = 0; k < 16; k++) {
    const bool one = f & (0x8000 >> k);
    dsBuf[i][k].level0 = 1; dsBuf[i][k].duration0 = one ? 50 : 25;
    dsBuf[i][k].level1 = 0; dsBuf[i][k].duration1 = one ? 17 : 42;
  }
  dsBuf[i][16].level0 = 0; dsBuf[i][16].duration0 = 40; dsBuf[i][16].level1 = 0; dsBuf[i][16].duration1 = 0;
  rmtWriteAsync(PIN_DSHOT[i], dsBuf[i], 17);
}"""
ds_new = """static portMUX_TYPE g_dsMux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool g_dshotHold = false;
static volatile bool g_jogForce = false;
static volatile uint32_t g_dsT0 = 240u, g_dsT1 = 560u, g_dsTB = 800u; // 240MHz cycles: 1.00us / 2.333us / 3.333us
static volatile uint32_t g_rpm[4] = {0, 0, 0, 0};
static volatile uint32_t g_tlmOk[4] = {0, 0, 0, 0};
static volatile uint32_t g_tlmMiss[4] = {0, 0, 0, 0};
static volatile uint8_t  g_tlmRR = 0;
static constexpr uint32_t MOTOR_POLE_PAIRS = 6u; // YSIDO 1104 8600KV = 9N12P (12 poles = 6 pole pairs)

static inline void IRAM_ATTR dsSpinCyc(uint32_t start, uint32_t cyc) {
  while ((uint32_t)(esp_cpu_get_cycle_count() - start) < cyc) {}
}
static inline uint16_t IRAM_ATTR dshotFrameInv(uint16_t v11, bool tlm) {
  uint16_t p = (uint16_t)((v11 << 1) | (tlm ? 1u : 0u));
  uint16_t crc = (~(p ^ (p >> 4) ^ (p >> 8))) & 0x0Fu; // Bidirectional DShot uses inverted CRC!
  return (uint16_t)((p << 4) | crc);
}
static int8_t IRAM_ATTR gcr5to4(uint8_t s) {
  switch (s & 0x1Fu) {
    case 0x19: return 0x0; case 0x1B: return 0x1; case 0x12: return 0x2; case 0x13: return 0x3;
    case 0x1D: return 0x4; case 0x15: return 0x5; case 0x16: return 0x6; case 0x17: return 0x7;
    case 0x1A: return 0x8; case 0x09: return 0x9; case 0x0A: return 0xA; case 0x0B: return 0xB;
    case 0x1E: return 0xC; case 0x0D: return 0xD; case 0x0E: return 0xE; case 0x0F: return 0xF;
    default: return -1;
  }
}
static bool decodeBidirGcr(const uint32_t *edges, int nEdges, uint32_t &outRpm) {
  if (nEdges < 2) return false;
  uint32_t gcr = 0;
  int bits = 0;
  uint32_t level = 0; // first edge is falling (1 -> 0)
  for (int e = 1; e < nEdges && bits < 21; e++) {
    uint32_t dt = edges[e] - edges[e - 1];
    int cnt = (int)((dt + 320u) / 640u); // 375 kbps = 2.667us = 640 cycles @ 240MHz
    if (cnt < 1) cnt = 1;
    if (cnt > 21 - bits) cnt = 21 - bits;
    for (int b = 0; b < cnt; b++) { gcr = (gcr << 1) | level; bits++; }
    level ^= 1u;
  }
  while (bits < 21) { gcr = (gcr << 1) | level; bits++; }
  uint32_t gcr20 = (gcr ^ (gcr >> 1)) & 0xFFFFFu;
  int8_t n3 = gcr5to4((gcr20 >> 15) & 0x1Fu);
  int8_t n2 = gcr5to4((gcr20 >> 10) & 0x1Fu);
  int8_t n1 = gcr5to4((gcr20 >>  5) & 0x1Fu);
  int8_t n0 = gcr5to4((gcr20 >>  0) & 0x1Fu);
  if (n3 < 0 || n2 < 0 || n1 < 0 || n0 < 0) return false;
  uint16_t val = (uint16_t)((n3 << 12) | (n2 << 8) | (n1 << 4) | n0);
  uint16_t p = val >> 4;
  uint16_t crc = (~(p ^ (p >> 4) ^ (p >> 8))) & 0x0Fu;
  if (crc != (val & 0x0Fu)) return false;
  if (p == 0x0FFFu) { outRpm = 0; return true; } // stopped
  uint32_t period_us = ((uint32_t)(p & 0x01FFu)) << ((p >> 9) & 0x07u);
  if (period_us == 0) return false;
  uint32_t erpm = 60000000u / period_us;
  outRpm = erpm / MOTOR_POLE_PAIRS;
  return true;
}
static void IRAM_ATTR dshotSend(int i, uint16_t v11, bool tlm = false, bool readRpm = false) {
  if (i < 0 || i > 3 || !dsOK[i]) return;
  const int pin = PIN_DSHOT[i];
  const uint32_t mask = (1u << pin);
  const uint16_t f = dshotFrameInv(v11, tlm);
  const uint32_t t0c = g_dsT0, t1c = g_dsT1, tbc = g_dsTB;
  uint32_t edges[24];
  int nEdges = 0;
  portENTER_CRITICAL(&g_dsMux);
  GPIO.out_w1ts = mask;
  GPIO.enable_w1ts = mask;
  for (int k = 0; k < 16; k++) {
    const bool one = (f & (0x8000u >> k)) != 0;
    GPIO.out_w1tc = mask; // Inverted DShot: active LOW pulse!
    uint32_t ts = esp_cpu_get_cycle_count();
    dsSpinCyc(ts, one ? t1c : t0c);
    GPIO.out_w1ts = mask; // Return HIGH
    dsSpinCyc(ts, tbc);
  }
  if (readRpm) {
    GPIO.enable_w1tc = mask; // Switch to INPUT (internal pullup keeps line HIGH)
    uint32_t tWait = esp_cpu_get_cycle_count();
    while ((GPIO.in & mask) != 0) {
      if ((uint32_t)(esp_cpu_get_cycle_count() - tWait) > 16800u) break; // 70us wait for ESC response
    }
    if ((GPIO.in & mask) == 0) {
      uint32_t tStart = esp_cpu_get_cycle_count();
      edges[nEdges++] = tStart;
      uint32_t prev = 0;
      while (nEdges < 23) {
        uint32_t now = esp_cpu_get_cycle_count();
        if ((uint32_t)(now - tStart) > 17500u) break; // 73us max frame (21 bits = 56us)
        uint32_t cur = (GPIO.in & mask) ? 1u : 0u;
        if (cur != prev) { edges[nEdges++] = now; prev = cur; }
      }
    }
    GPIO.out_w1ts = mask;
    GPIO.enable_w1ts = mask; // Restore OUTPUT HIGH
  }
  portEXIT_CRITICAL(&g_dsMux);
  if (readRpm) {
    uint32_t rpm = 0;
    if (decodeBidirGcr(edges, nEdges, rpm)) {
      g_rpm[i] = rpm;
      g_tlmOk[i]++;
    } else {
      g_tlmMiss[i]++;
    }
  }
}"""
assert src.count(ds_old) == 1
src = src.replace(ds_old, ds_new, 1)

# Board init: keep PIN_DSHOT idling HIGH with internal pullup for Bidirectional DShot300!
bi_old = """    pinMode(PIN_DSHOT[i], OUTPUT);
    digitalWrite(PIN_DSHOT[i], LOW);
    dsOK[i] = rmtInit(PIN_DSHOT[i], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 40000000);"""
bi_new = """    pinMode(PIN_DSHOT[i], INPUT_PULLUP);
    digitalWrite(PIN_DSHOT[i], HIGH);
    pinMode(PIN_DSHOT[i], OUTPUT);
    digitalWrite(PIN_DSHOT[i], HIGH);
    gpio_pullup_en((gpio_num_t)PIN_DSHOT[i]);
    dsOK[i] = true; // Bidirectional DShot300 (idle HIGH)"""
assert src.count(bi_old) == 1
src = src.replace(bi_old, bi_new, 1)

# In writeMotors: read eRPM round-robin 1 motor per 500Hz tick (125Hz RPM update per motor!)
wm_call_old = "    dshotSend(i, v == 0 ? 0 : (uint16_t)(48 + (uint32_t)v * 1999u / 1000u));"
wm_call_new = "    dshotSend(i, v == 0 ? 0 : (uint16_t)(48 + (uint32_t)v * 1999u / 1000u), false, (i == (int)g_tlmRR));"
assert src.count(wm_call_old) == 1
src = src.replace(wm_call_old, wm_call_new, 1)
wm_end_old = "  }\n}\n\nstatic void motorsOff()"
wm_end_new = "  }\n  g_tlmRR = (uint8_t)((g_tlmRR + 1u) & 3u);\n}\n\nstatic void motorsOff()"
assert src.count(wm_end_old) == 1
src = src.replace(wm_end_old, wm_end_new, 1)

# Expose rpm[4] and tlm[4] in buildStateJson!
st_old = '''           "\\"hz\\":%lu,\\"dt\\":%.1f,\\"f\\":%lu,\\"imu\\":%d}",'''
st_new = '''           "\\"hz\\":%lu,\\"dt\\":%.1f,\\"f\\":%lu,\\"imu\\":%d,"
           "\\"rpm\\":[%lu,%lu,%lu,%lu],\\"tlm\\":[%lu,%lu,%lu,%lu]}",'''
assert src.count(st_old) == 1
src = src.replace(st_old, st_new, 1)
st_arg_old = "           (unsigned long)g_fault, imuOK ? 1 : 0);"
st_arg_new = """           (unsigned long)g_fault, imuOK ? 1 : 0,
           (unsigned long)g_rpm[0], (unsigned long)g_rpm[1], (unsigned long)g_rpm[2], (unsigned long)g_rpm[3],
           (unsigned long)g_tlmOk[0], (unsigned long)g_tlmOk[1], (unsigned long)g_tlmOk[2], (unsigned long)g_tlmOk[3]);"""
assert src.count(st_arg_old) == 1
src = src.replace(st_arg_old, st_arg_new, 1)

# Add real-time RPM readout + live scrolling RPM curve right below the spin slider card!
rpm_anchor = '  <div class="card hint" style="margin-bottom:0">'
rpm_card = '''  <div class="card">
    <div class="ctitle">实时电机转速 (双向 DShot · 6 极对) <span class="tag" id="rpmTag" style="color:#4ade80">0 RPM</span></div>
    <div style="display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin:6px 0 8px;text-align:center;font:700 13px/1.3 ui-monospace,Menlo,monospace">
      <div style="background:#0d1624;border:1px solid #1e2d45;border-radius:8px;padding:6px 2px"><div style="font-size:10px;color:#94a3b8">M1</div><div id="rm0" style="color:#4ade80">0</div></div>
      <div style="background:#0d1624;border:1px solid #1e2d45;border-radius:8px;padding:6px 2px"><div style="font-size:10px;color:#94a3b8">M2</div><div id="rm1" style="color:#38bdf8">0</div></div>
      <div style="background:#0d1624;border:1px solid #1e2d45;border-radius:8px;padding:6px 2px"><div style="font-size:10px;color:#94a3b8">M3</div><div id="rm2" style="color:#fbbf24">0</div></div>
      <div style="background:#0d1624;border:1px solid #1e2d45;border-radius:8px;padding:6px 2px"><div style="font-size:10px;color:#94a3b8">M4</div><div id="rm3" style="color:#f472b6">0</div></div>
    </div>
    <canvas id="rpmCv" width="320" height="120" style="width:100%;height:120px;background:#080f17;border:1px solid #1e2d45;border-radius:8px;display:block"></canvas>
    <div class="hint" style="margin-top:6px">绿线 = M1 实时转速 (RPM)，蓝虚线 = 油门 (%)。拖动上方滑块同时轻触加阻力可实时观察转速变化。</div>
  </div>
  <script>
  (function(){
    var hist=[], maxN=120, cv=document.getElementById('rpmCv'), ctx=cv?cv.getContext('2d'):null;
    function draw(){
      if(!ctx)return;
      var w=cv.width, h=cv.height;
      ctx.fillStyle='#080f17'; ctx.fillRect(0,0,w,h);
      var maxR=10000;
      for(var i=0;i<hist.length;i++) if(hist[i].r>maxR) maxR=Math.ceil(hist[i].r/5000)*5000;
      ctx.strokeStyle='#1e2d45'; ctx.lineWidth=1;
      for(var g=1;g<=3;g++){ var y=h-h*g/4; ctx.beginPath(); ctx.moveTo(0,y); ctx.lineTo(w,y); ctx.stroke(); }
      ctx.fillStyle='#64748b'; ctx.font='10px monospace';
      ctx.fillText(maxR+' RPM', 4, 11); ctx.fillText(Math.round(maxR/2)+' RPM', 4, h/2+3);
      if(hist.length<2)return;
      // Throttle dashed line (blue)
      ctx.save(); ctx.setLineDash([3,3]); ctx.strokeStyle='#38bdf8'; ctx.lineWidth=1.2; ctx.beginPath();
      for(var i=0;i<hist.length;i++){ var x=i*(w/(maxN-1)), y=h-4-(hist[i].t/1000)*(h-10); if(i===0)ctx.moveTo(x,y); else ctx.lineTo(x,y); }
      ctx.stroke(); ctx.restore();
      // M1 RPM solid line (green)
      ctx.strokeStyle='#4ade80'; ctx.lineWidth=2; ctx.beginPath();
      for(var i=0;i<hist.length;i++){ var x=i*(w/(maxN-1)), y=h-4-(hist[i].r/maxR)*(h-10); if(i===0)ctx.moveTo(x,y); else ctx.lineTo(x,y); }
      ctx.stroke();
    }
    setInterval(function(){
      if(!window._r7iRpmHooked && ctx) draw();
    }, 500);
    window._r7iRpmHooked = true;
    window._r7iRpmUpdate = function(s){
      if(!s||!s.rpm)return;
      for(var k=0;k<4;k++){ var el=document.getElementById('rm'+k); if(el)el.textContent=s.rpm[k]; }
      var maxRpm=Math.max(s.rpm[0]||0,s.rpm[1]||0,s.rpm[2]||0,s.rpm[3]||0);
      var thr=Math.max((s.d&&s.d[0])||0,(s.d&&s.d[1])||0,(s.d&&s.d[2])||0,(s.d&&s.d[3])||0,s.sp||0);
      var tg=document.getElementById('rpmTag'); if(tg)tg.textContent=maxRpm+' RPM ('+Math.round(thr/10)+'%)';
      hist.push({r:maxRpm,t:thr}); if(hist.length>maxN)hist.shift();
      draw();
    };
  })();
  </script>
  <div class="card hint" style="margin-bottom:0">'''
assert src.count(rpm_anchor) == 1
src = src.replace(rpm_anchor, rpm_card, 1)

# Hook directly into existing state render loop (zero extra HTTP requests!)
rh_old = "    if(mc) mc.classList.toggle('dis',!!s.arm);\n  }"
rh_new = "    if(mc) mc.classList.toggle('dis',!!s.arm);\n  }\n  if(window._r7iRpmUpdate) window._r7iRpmUpdate(s);"
assert src.count(rh_old) == 1
src = src.replace(rh_old, rh_new, 1)

# Pause ctrlTask writeMotors() while /api/dshot is active, and allow bench ?force=1 on /api/jog
wm_old = "static void writeMotors(int o[4]) {"
wm_new = "static void writeMotors(int o[4]) {\n  if (g_dshotHold) return;"
assert src.count(wm_old) == 1
src = src.replace(wm_old, wm_new, 1)

pg1_old = "    if (!g_armed && digitalRead(PIN_PGOOD)) {"
pg1_new = "    if (!g_armed && !g_jogForce && digitalRead(PIN_PGOOD)) {"
assert src.count(pg1_old) == 1
src = src.replace(pg1_old, pg1_new, 1)

pg2_old = '  if (pm > 0 && digitalRead(PIN_PGOOD)) { Serial.println("#ERR,DOCKED"); return; }'
pg2_new = '  if (pm > 0 && !g_jogForce && digitalRead(PIN_PGOOD)) { Serial.println("#ERR,DOCKED"); return; }'
assert src.count(pg2_old) >= 1
src = src.replace(pg2_old, pg2_new)

hj_old = '''static void handleJog() {
  if (g_armed) { server.send(409, "text/plain", "armed"); return; }
  const int i = server.arg("i").toInt();
  jogStart(i, server.arg("pm").toInt(), server.arg("ms").toInt());
  sendJson("{\\"ok\\":1}");
}'''
hj_new = '''static void handleJog() {
  if (g_armed) { server.send(409, "text/plain", "armed"); return; }
  const int i = server.arg("i").toInt();
  g_jogForce = (server.arg("force").toInt() != 0);
  int pg = digitalRead(PIN_PGOOD);
  jogStart(i, server.arg("pm").toInt(), server.arg("ms").toInt());
  char jb[96];
  snprintf(jb, sizeof(jb), "{\\"ok\\":1,\\"pg\\":%d,\\"force\\":%d,\\"pm\\":[%d,%d,%d,%d]}",
           pg, g_jogForce ? 1 : 0, (int)g_jogPm[0], (int)g_jogPm[1], (int)g_jogPm[2], (int)g_jogPm[3]);
  sendJson(jb);
}'''
assert src.count(hj_old) == 1
src = src.replace(hj_old, hj_new, 1)

# Keep hardware rmtInit(PIN_DSHOT[i], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 40000000) enabled!

# 1b. Embed live FPV camera panel right under </header> in main debug PAGE_HTML
hdr_end = "</header>"
fpv_panel = '''</header>
<div id="r7iCamBox" style="background:#0d1624;border-bottom:1px solid #1e2d45;padding:6px 10px;text-align:center">
  <div style="display:flex;align-items:center;justify-content:center;gap:6px;flex-wrap:wrap;margin-bottom:4px;font-size:12px">
    <b style="color:#38bdf8">OV2640 图传</b>
    <button type="button" id="fpvToggle" onclick="r7iFpvToggle()" style="padding:2px 8px;border-radius:4px;border:1px solid #334155;background:#1e293b;color:#e2e8f0">暂停</button>
    <button type="button" onclick="r7iFpvCfg('qvga',15)" style="padding:2px 6px;border-radius:4px;border:1px solid #334155;background:#1e293b;color:#e2e8f0">QVGA</button>
    <button type="button" onclick="r7iFpvCfg('cif',15)" style="padding:2px 6px;border-radius:4px;border:1px solid #334155;background:#1e293b;color:#e2e8f0">CIF</button>
    <button type="button" onclick="r7iFpvCfg('vga',18)" style="padding:2px 6px;border-radius:4px;border:1px solid #334155;background:#1e293b;color:#e2e8f0">VGA</button>
    <button type="button" onclick="window.open('/api/cam/jpg')" style="padding:2px 6px;border-radius:4px;border:1px solid #334155;background:#1e293b;color:#e2e8f0">抓拍</button>
  </div>
  <img id="r7iFpv" style="max-width:100%;max-height:34vh;border-radius:6px;background:#000;display:block;margin:0 auto">
</div>
<script>
(function(){
  var on=true, img=document.getElementById('r7iFpv'), btn=document.getElementById('fpvToggle');
  function url(){return 'http://'+location.hostname+':81/stream?t='+Date.now();}
  function start(){if(!on)return; img.style.display='block'; img.src=url();}
  img.onerror=function(){if(on)setTimeout(start,600);};
  window.r7iFpvToggle=function(){on=!on; btn.textContent=on?'暂停':'开启'; if(on)start(); else{img.src='';img.style.display='none';}};
  window.r7iFpvCfg=function(sz,q){fetch('/api/cam/config?size='+sz+'&q='+q);};
  start();
})();
</script>'''
assert src.count(hdr_end) == 1
src = src.replace(hdr_end, fpv_panel, 1)

# 1c. Patch IMU driver to support BOTH 3-wire SPI and Wire1 I2C (1127 board uses QMI8658 on Wire1 IO1/IO42 with CS=HIGH!)
imu_old = '''static bool imuW(uint8_t reg, uint8_t v) {
  spi_transaction_t t = {};
  t.cmd = reg & 0x7F; t.length = 8; t.flags = SPI_TRANS_USE_TXDATA; t.tx_data[0] = v;
  return spi_device_polling_transmit(imuSpi, &t) == ESP_OK;
}
static bool imuR(uint8_t reg, uint8_t* b, uint8_t n) {
  spi_transaction_t t = {};
  t.cmd = 0x80 | reg; t.rxlength = 8 * n; t.rx_buffer = b;
  return spi_device_polling_transmit(imuSpi, &t) == ESP_OK;
}
static bool imuInit() {
  if (!imuSpiInit()) { Serial.println("#ERR,IMU_SPI"); return false; }
  uint8_t who = 0;
  for (int k = 0; k < 30; k++) {
    imuW(0x02, 0xC0);      // CTRL1：SIM=1（3 线 SPI）+ 地址自增
    if (imuR(0x00, &who, 1) && who == 0x05) {
      imuW(0x03, 0x24);    // ±8 g
      imuW(0x04, 0x54);    // ±512 dps
      imuW(0x06, 0x77);    // CTRL5：陀螺、加计低通都开，13.37% ODR（约 120 Hz），挡电机约 330 Hz 振动混叠
      imuW(0x08, 0x03);    // CTRL7 使能
      delay(120);
      return true;
    }
    delay(50);
  }
  Serial.printf("#ERR,IMU_WHO,0x%02X\\n", who);
  return false;
}'''

imu_new = '''static bool g_imuUseI2c = false;
static uint8_t g_imuI2cAddr = 0x6B;
static bool imuW(uint8_t reg, uint8_t v) {
  if (g_imuUseI2c) {
    Wire1.beginTransmission(g_imuI2cAddr); Wire1.write(reg); Wire1.write(v);
    return Wire1.endTransmission() == 0;
  }
  spi_transaction_t t = {};
  t.cmd = reg & 0x7F; t.length = 8; t.flags = SPI_TRANS_USE_TXDATA; t.tx_data[0] = v;
  return spi_device_polling_transmit(imuSpi, &t) == ESP_OK;
}
static bool imuR(uint8_t reg, uint8_t* b, uint8_t n) {
  if (g_imuUseI2c) {
    Wire1.beginTransmission(g_imuI2cAddr); Wire1.write(reg);
    if (Wire1.endTransmission(false) != 0) return false;
    if (Wire1.requestFrom((int)g_imuI2cAddr, (int)n) != n) return false;
    for (uint8_t i = 0; i < n; i++) b[i] = Wire1.read();
    return true;
  }
  spi_transaction_t t = {};
  t.cmd = 0x80 | reg; t.rxlength = 8 * n; t.rx_buffer = b;
  return spi_device_polling_transmit(imuSpi, &t) == ESP_OK;
}
static bool imuInit() {
  // Power-cycle QMI8658 with CS=HIGH FIRST so it cleanly boots into I2C mode (matching 1127 R7i board!)
  pinMode(PIN_IMU_PWR, OUTPUT); digitalWrite(PIN_IMU_PWR, LOW);
  gpio_set_drive_capability((gpio_num_t)PIN_IMU_PWR, GPIO_DRIVE_CAP_3);
  pinMode(PIN_IMU_CS, OUTPUT); digitalWrite(PIN_IMU_CS, LOW);
  pinMode(PIN_IMU_SCK, INPUT); pinMode(PIN_IMU_SDIO, INPUT); pinMode(PIN_IMU_INT, INPUT);
  delay(60);
  digitalWrite(PIN_IMU_CS, HIGH);
  digitalWrite(PIN_IMU_PWR, HIGH);
  delay(80);

  Wire1.begin(PIN_IMU_SDIO, PIN_IMU_SCK, 400000);
  delay(10);
  g_imuUseI2c = true;
  for (uint8_t addr : { (uint8_t)0x6A, (uint8_t)0x6B }) {
    Wire1.beginTransmission(addr);
    if (Wire1.endTransmission() == 0) {
      g_imuI2cAddr = addr;
      uint8_t who = 0;
      if (imuR(0x00, &who, 1) && who == 0x05) {
        imuW(0x02, 0x40);    // CTRL1: ADDR_AI=1, BE=0 (little endian)
        imuW(0x03, 0x24);    // CTRL2: ±8g (4096 LSB/g), 500Hz ODR
        imuW(0x04, 0x54);    // CTRL3: ±512dps (64 LSB/dps), 500Hz ODR
        imuW(0x06, 0x11);    // CTRL5: LPF enable
        imuW(0x08, 0x03);    // CTRL7: enable accel + gyro
        delay(50);
        Serial.printf("#IMU,bus=I2C,addr=0x%02X\\n", addr);
        return true;
      }
    }
  }
  Wire1.end();

  // Fallback: 3-wire SPI mode
  g_imuUseI2c = false;
  if (imuSpiInit()) {
    uint8_t who = 0;
    for (int k = 0; k < 6; k++) {
      imuW(0x02, 0xC0);
      if (imuR(0x00, &who, 1) && who == 0x05) {
        imuW(0x03, 0x24); imuW(0x04, 0x54); imuW(0x06, 0x77); imuW(0x08, 0x03);
        delay(120);
        Serial.println("#IMU,bus=SPI");
        return true;
      }
      delay(30);
    }
  }
  Serial.println("#ERR,IMU_WHO,NONE");
  return false;
}'''
assert src.count(imu_old) == 1, "imu_old anchor not found!"
src = src.replace(imu_old, imu_new, 1)

# 2. Add OV2640 camera pinout (exact R7i design.py GPIO map) + init + stream server before `static WebServer server(80);`
cam_code = r'''
// ==================== R7i OV2640 Camera (FPV Stream + Snapshot) ====================
// Exact R7i mainboard pins from hw_r7i/gen/design.py (ESP32-S3-WROOM-1U-N16R8, OPI PSRAM):
#define R7I_CAM_PIN_PWDN  -1
#define R7I_CAM_PIN_RESET -1
#define R7I_CAM_PIN_XCLK  11
#define R7I_CAM_PIN_SIOD  -1   // Shares Wire (I2C0: SDA=40, SCL=41)
#define R7I_CAM_PIN_SIOC  -1
#define R7I_CAM_PIN_D7    10   // Y9
#define R7I_CAM_PIN_D6    12   // Y8
#define R7I_CAM_PIN_D5    13   // Y7
#define R7I_CAM_PIN_D4    21   // Y6
#define R7I_CAM_PIN_D3    48   // Y5
#define R7I_CAM_PIN_D2    39   // Y4
#define R7I_CAM_PIN_D1    38   // Y3
#define R7I_CAM_PIN_D0    47   // Y2
#define R7I_CAM_PIN_VSYNC  3
#define R7I_CAM_PIN_HREF   9
#define R7I_CAM_PIN_PCLK  14

static bool g_camOK = false;
static esp_err_t g_camErr = ESP_OK;
static uint32_t g_camFrames = 0;
static httpd_handle_t g_camHttpd = nullptr;

static bool camInit() {
  if (g_camOK) { esp_camera_deinit(); g_camOK = false; }
  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer   = LEDC_TIMER_0;
  cfg.pin_d0       = R7I_CAM_PIN_D0;
  cfg.pin_d1       = R7I_CAM_PIN_D1;
  cfg.pin_d2       = R7I_CAM_PIN_D2;
  cfg.pin_d3       = R7I_CAM_PIN_D3;
  cfg.pin_d4       = R7I_CAM_PIN_D4;
  cfg.pin_d5       = R7I_CAM_PIN_D5;
  cfg.pin_d6       = R7I_CAM_PIN_D6;
  cfg.pin_d7       = R7I_CAM_PIN_D7;
  cfg.pin_xclk     = R7I_CAM_PIN_XCLK;
  cfg.pin_pclk     = R7I_CAM_PIN_PCLK;
  cfg.pin_vsync    = R7I_CAM_PIN_VSYNC;
  cfg.pin_href     = R7I_CAM_PIN_HREF;
  cfg.pin_sccb_sda = R7I_CAM_PIN_SIOD;
  cfg.pin_sccb_scl = R7I_CAM_PIN_SIOC;
  cfg.sccb_i2c_port = 0;
  cfg.pin_pwdn     = R7I_CAM_PIN_PWDN;
  cfg.pin_reset    = R7I_CAM_PIN_RESET;
  cfg.xclk_freq_hz = 16000000;
  cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size   = psramFound() ? FRAMESIZE_QVGA : FRAMESIZE_QQVGA;
  cfg.jpeg_quality = 15;
  cfg.fb_count     = psramFound() ? 2 : 1;
  cfg.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  cfg.grab_mode    = CAMERA_GRAB_LATEST;

  g_camErr = esp_camera_init(&cfg);
  if (g_camErr != ESP_OK) {
    g_camOK = false;
    Serial.printf("#CAM,ok=0,err=0x%x,psram=%d\n", (unsigned)g_camErr, psramFound() ? 1 : 0);
    return false;
  }
  g_camOK = true;
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 0);
    s->set_hmirror(s, 0);
  }
  Serial.printf("#CAM,ok=1,psram=%d,free_psram=%u\n", psramFound() ? 1 : 0, (unsigned)ESP.getFreePsram());
  return true;
}

static esp_err_t camStreamHandler(httpd_req_t* req) {
  if (!g_camOK) {
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera not initialized");
    return ESP_FAIL;
  }
  static const char* _CT = "multipart/x-mixed-replace;boundary=r7iframe";
  static const char* _PART = "\r\n--r7iframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
  httpd_resp_set_type(req, _CT);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  char hdr[96];
  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
    int hlen = snprintf(hdr, sizeof(hdr), _PART, (unsigned)fb->len);
    esp_err_t res = httpd_resp_send_chunk(req, hdr, hlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
    g_camFrames++;
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return ESP_OK;
}

static void startCamStreamServer() {
  if (g_camHttpd) return;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 81;
  cfg.ctrl_port = 32769;
  cfg.core_id = 0;
  cfg.task_priority = 2;
  cfg.stack_size = 4096;
  if (httpd_start(&g_camHttpd, &cfg) == ESP_OK) {
    httpd_uri_t uri = { "/stream", HTTP_GET, camStreamHandler, nullptr };
    httpd_register_uri_handler(g_camHttpd, &uri);
  }
}

static const char CAM_HTML[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>R7i FPV</title>
<style>body{margin:0;background:#111;color:#eee;font-family:system-ui;text-align:center}img{max-width:100%;max-height:78vh;background:#000;border-radius:8px;margin-top:8px}.bar{padding:8px;display:flex;gap:8px;justify-content:center;flex-wrap:wrap}button{padding:6px 12px;border-radius:6px;border:1px solid #444;background:#222;color:#eee;cursor:pointer}</style></head>
<body><div class=bar><b id=st>R7i FPV</b>
<button onclick="cfg('qvga',14)">QVGA 320x240</button>
<button onclick="cfg('cif',14)">CIF 400x296</button>
<button onclick="cfg('vga',16)">VGA 640x480</button>
<button onclick="window.open('/api/cam/jpg')">抓拍 JPG</button>
<button onclick="fetch('/api/cam/reinit').then(()=>location.reload())">重连摄像头</button></div>
<img id=v>
<script>
const host=location.hostname;document.getElementById('v').src='http://'+host+':81/stream';
function cfg(sz,q){fetch('/api/cam/config?size='+sz+'&q='+q).then(r=>r.json()).then(d=>document.getElementById('st').textContent='R7i FPV '+JSON.stringify(d));}
fetch('/api/cam/status').then(r=>r.json()).then(d=>document.getElementById('st').textContent='R7i FPV ok='+d.ok+' psram='+d.psram+(d.ok?'':' err='+d.err));
</script></body></html>)HTML";
'''

# 2b. Embed BOTH Bluejay 48kHz (default) and 96kHz (?freq=96) with verified R7i 1S defaults (0x1A07=25, 0x1A1D=5)
def _load_bj_hex(p):
    buf = bytearray([0xFF] * 0x1E00)
    ext = 0
    for ln in p.read_text(encoding="utf-8").splitlines():
        if not ln.startswith(":"): continue
        bc, ad, rt = int(ln[1:3], 16), int(ln[3:7], 16), int(ln[7:9], 16)
        if rt == 0:
            for i in range(bc): buf[ext + ad + i] = int(ln[9 + 2 * i : 11 + 2 * i], 16)
        elif rt == 4:
            ext = int(ln[9:13], 16) << 16
    buf[0x1A07] = 25  # Startup_Power_Max = 25
    buf[0x1A1B] = 40  # Beep_Strength = 40 (keep safety/signal-loss beeps intact!)
    buf[0x1A1C] = 80  # Beacon_Strength = 80 (keep DShot Beacon cmd=1..5 loud!)
    buf[0x1A1D] = 5   # Beacon_Delay = Infinite (auto-beep OFF)
    buf[0x1A70] = 0   # Startup_Melody = 0 (disable autonomous startup melody; FC drives sync chime!)
    return buf

C2_FW_SIZE = 0x1E00
bj_dir = pathlib.Path(os.environ.get("BLUEJAY_DIR", fw_dir / "bluejay"))
c2_buf = _load_bj_hex(bj_dir / "A_H_25_48_v0.21.0.hex")
c2_buf96 = _load_bj_hex(bj_dir / "A_H_25_96_v0.21.0.hex")
c2_fw_array = "\n".join("  " + ",".join(f"0x{b:02X}" for b in c2_buf[i : i + 16]) + "," for i in range(0, C2_FW_SIZE, 16))
c2_fw96_array = "\n".join("  " + ",".join(f"0x{b:02X}" for b in c2_buf96[i : i + 16]) + "," for i in range(0, C2_FW_SIZE, 16))

c2_code = f'''
// ======================= Silicon Labs AN127 C2 Flasher on J5 (I2C) =======================
// J5 Pin4 (SCL = IO41) -> C2CK, J5 Pin3 (SDA = IO40) -> C2D
// Entering C2 mode calls Wire.end() to pause I2C0 peripherals; exiting resets target & restores Wire.
#include <driver/gpio.h>
#include <esp_rom_sys.h>

static gpio_num_t C2_PIN_CK = GPIO_NUM_41; // J5 Pin4 SCL
static gpio_num_t C2_PIN_D  = GPIO_NUM_40; // J5 Pin3 SDA
static constexpr uint8_t C2_FPDAT = 0xB4;
static constexpr uint32_t C2_FW_SIZE = 0x{C2_FW_SIZE:04X};
static portMUX_TYPE g_c2Mux = portMUX_INITIALIZER_UNLOCKED;

static const uint8_t C2_BLUEJAY_IMG[C2_FW_SIZE] PROGMEM = {{
{c2_fw_array}
}};
static const uint8_t C2_BLUEJAY_96_IMG[C2_FW_SIZE] PROGMEM = {{
{c2_fw96_array}
}};

static void c2BusBegin(bool swap = false) {{
  g_dshotHold = true;
  delay(5);
  C2_PIN_CK = swap ? GPIO_NUM_40 : GPIO_NUM_41;
  C2_PIN_D  = swap ? GPIO_NUM_41 : GPIO_NUM_40;
  Wire.end();
  delay(2);
  gpio_reset_pin(GPIO_NUM_40);
  gpio_reset_pin(GPIO_NUM_41);
  gpio_config_t ck = {{}};
  ck.pin_bit_mask = (1ULL << C2_PIN_CK);
  ck.mode = GPIO_MODE_OUTPUT;
  ck.pull_up_en = GPIO_PULLUP_ENABLE;
  ck.pull_down_en = GPIO_PULLDOWN_DISABLE;
  ck.intr_type = GPIO_INTR_DISABLE;
  gpio_set_level(C2_PIN_CK, 1);
  gpio_config(&ck);

  gpio_config_t cd = {{}};
  cd.pin_bit_mask = (1ULL << C2_PIN_D);
  cd.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  cd.pull_up_en = GPIO_PULLUP_ENABLE;
  cd.pull_down_en = GPIO_PULLDOWN_DISABLE;
  cd.intr_type = GPIO_INTR_DISABLE;
  gpio_set_level(C2_PIN_D, 1);
  gpio_config(&cd);
  esp_rom_delay_us(60);
}}

static void c2ResetPulse() {{
  portENTER_CRITICAL(&g_c2Mux);
  gpio_set_level(C2_PIN_CK, 0);
  esp_rom_delay_us(35);
  gpio_set_level(C2_PIN_CK, 1);
  portEXIT_CRITICAL(&g_c2Mux);
  esp_rom_delay_us(15);
}}

static void c2BusEnd() {{
  c2ResetPulse();
  delay(3);
  gpio_set_level(C2_PIN_CK, 1);
  gpio_set_level(C2_PIN_D, 1);
  gpio_set_direction(C2_PIN_CK, GPIO_MODE_INPUT);
  gpio_set_direction(C2_PIN_D, GPIO_MODE_INPUT);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  g_dshotHold = false;
}}

static inline void c2Strobe() {{
  portENTER_CRITICAL(&g_c2Mux);
  gpio_set_level(C2_PIN_CK, 0);
  esp_rom_delay_us(1);
  gpio_set_level(C2_PIN_CK, 1);
  portEXIT_CRITICAL(&g_c2Mux);
  esp_rom_delay_us(15);
}}

static inline void c2WriteBit(uint8_t b) {{
  gpio_set_level(C2_PIN_D, b ? 1 : 0);
  if (b) esp_rom_delay_us(20);
  c2Strobe();
}}

static inline uint8_t c2ReadBit() {{
  gpio_set_level(C2_PIN_D, 1);
  esp_rom_delay_us(10);
  c2Strobe();
  return gpio_get_level(C2_PIN_D) ? 1 : 0;
}}

static void c2WriteAddr(uint8_t addr) {{
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
  c2WriteBit(1); c2WriteBit(1);
  for (int i = 0; i < 8; i++) c2WriteBit((addr >> i) & 1);
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
}}

static uint8_t c2ReadAddr() {{
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
  c2WriteBit(0); c2WriteBit(1);
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) v |= (c2ReadBit() << i);
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
  return v;
}}

static bool c2WriteData(uint8_t val) {{
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
  c2WriteBit(1); c2WriteBit(0);
  c2WriteBit(0); c2WriteBit(0);
  for (int i = 0; i < 8; i++) c2WriteBit((val >> i) & 1);
  bool ok = false;
  for (int w = 0; w < 200; w++) {{
    if (c2ReadBit()) {{ ok = true; break; }}
  }}
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
  return ok;
}}

static bool c2ReadData(uint8_t &out) {{
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
  c2WriteBit(0); c2WriteBit(0);
  c2WriteBit(0); c2WriteBit(0);
  bool ok = false;
  for (int w = 0; w < 200; w++) {{
    if (c2ReadBit()) {{ ok = true; break; }}
  }}
  uint8_t v = 0;
  for (int i = 0; i < 8; i++) v |= (c2ReadBit() << i);
  gpio_set_level(C2_PIN_D, 1);
  c2Strobe();
  out = v;
  return ok;
}}

static bool c2PollInBusy() {{
  for (int i = 0; i < 5000; i++) {{
    if ((c2ReadAddr() & 0x02) == 0) return true;
    esp_rom_delay_us(10);
  }}
  return false;
}}

static bool c2PollOutReady() {{
  for (int i = 0; i < 15000; i++) {{
    if ((c2ReadAddr() & 0x01) != 0) return true;
    esp_rom_delay_us(10);
  }}
  return false;
}}

static bool c2FpWrite(uint8_t b) {{
  c2WriteAddr(C2_FPDAT);
  if (!c2WriteData(b)) return false;
  return c2PollInBusy();
}}

static bool c2FpRead(uint8_t &out) {{
  if (!c2PollOutReady()) return false;
  c2WriteAddr(C2_FPDAT);
  return c2ReadData(out);
}}

static bool c2InitPI(uint8_t &dev, uint8_t &rev) {{
  c2ResetPulse();
  c2WriteAddr(0x00);
  if (!c2ReadData(dev)) return false;
  c2WriteAddr(0x01);
  if (!c2ReadData(rev)) return false;
  if (dev != 0x32) return false;
  c2WriteAddr(0x02);
  c2WriteData(0x02);
  c2WriteData(0x04);
  c2WriteData(0x01);
  delay(25);
  return true;
}}

static bool c2ReadFlashBlock(uint16_t addr, uint8_t *dst, uint8_t len) {{
  if (!c2FpWrite(0x06)) return false;
  uint8_t st = 0;
  if (!c2FpRead(st) || st != 0x0D) return false;
  if (!c2FpWrite((addr >> 8) & 0xFF)) return false;
  if (!c2FpWrite(addr & 0xFF)) return false;
  if (!c2FpWrite(len)) return false;
  if (!c2FpRead(st) || st != 0x0D) return false;
  for (uint8_t i = 0; i < len; i++) {{
    if (!c2FpRead(dst[i])) return false;
  }}
  return true;
}}

static bool c2EraseAll() {{
  if (!c2FpWrite(0x03)) return false;
  uint8_t st = 0;
  if (!c2FpRead(st) || st != 0x0D) return false;
  if (!c2FpWrite(0xDE)) return false;
  if (!c2FpWrite(0xAD)) return false;
  if (!c2FpWrite(0xA5)) return false;
  if (!c2FpRead(st) || st != 0x0D) return false;
  return true;
}}

static bool c2WriteFlashBlock(uint16_t addr, const uint8_t *src, uint8_t len) {{
  if (!c2FpWrite(0x07)) return false;
  uint8_t st = 0;
  if (!c2FpRead(st) || st != 0x0D) return false;
  if (!c2FpWrite((addr >> 8) & 0xFF)) return false;
  if (!c2FpWrite(addr & 0xFF)) return false;
  if (!c2FpWrite(len)) return false;
  if (!c2FpRead(st) || st != 0x0D) return false;
  for (uint8_t i = 0; i < len; i++) {{
    if (!c2FpWrite(src[i])) return false;
  }}
  if (!c2FpRead(st) || st != 0x0D) return false;
  return true;
}}
'''

ws_anchor = "static WebServer server(80);"
assert src.count(ws_anchor) == 1
src = src.replace(ws_anchor, cam_code + "\n" + c2_code + "\n" + ws_anchor, 1)

# 3. Call camInit() right after periphProbe()
probe_anchor = "  periphProbe();"
assert src.count(probe_anchor) == 1
src = src.replace(probe_anchor, "  periphProbe();\n  camInit();", 1)

# 4. Register /cam and /api/cam/* routes + startCamStreamServer() right before server.begin()
srv_anchor = "  server.begin();"
cam_routes = r'''  server.on("/cam", []() { server.send_P(200, "text/html; charset=utf-8", CAM_HTML); });
  server.on("/api/cam/status", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"ok\":%d,\"err\":\"0x%x\",\"psram\":%d,\"frames\":%u}",
             g_camOK ? 1 : 0, (unsigned)g_camErr, psramFound() ? 1 : 0, (unsigned)g_camFrames);
    server.send(200, "application/json", buf);
  });
  server.on("/api/cam/reinit", []() {
    bool ok = camInit();
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", String("{\"ok\":") + (ok ? 1 : 0) + "}");
  });
  server.on("/api/cam/jpg", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    if (!g_camOK) { server.send(503, "text/plain", "cam not ready"); return; }
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) { server.send(503, "text/plain", "capture failed"); return; }
    server.send_P(200, "image/jpeg", (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    g_camFrames++;
  });
  server.on("/api/cam/config", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    sensor_t* s = g_camOK ? esp_camera_sensor_get() : nullptr;
    if (!s) { server.send(503, "application/json", "{\"ok\":0}"); return; }
    String sz = server.arg("size");
    if (sz == "qqvga") s->set_framesize(s, FRAMESIZE_QQVGA);
    else if (sz == "qvga") s->set_framesize(s, FRAMESIZE_QVGA);
    else if (sz == "cif") s->set_framesize(s, FRAMESIZE_CIF);
    else if (sz == "vga") s->set_framesize(s, FRAMESIZE_VGA);
    if (server.hasArg("q")) s->set_quality(s, constrain(server.arg("q").toInt(), 8, 50));
    server.send(200, "application/json", "{\"ok\":1}");
  });
  server.on("/api/c2/diag", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    Wire.end();
    delay(2);
    gpio_reset_pin(GPIO_NUM_40);
    gpio_reset_pin(GPIO_NUM_41);
    gpio_set_direction(GPIO_NUM_40, GPIO_MODE_INPUT);
    gpio_set_direction(GPIO_NUM_41, GPIO_MODE_INPUT);
    delay(1);
    int idle40 = gpio_get_level(GPIO_NUM_40);
    int idle41 = gpio_get_level(GPIO_NUM_41);
    // Drive 41 low, check both
    gpio_set_direction(GPIO_NUM_41, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level(GPIO_NUM_41, 0);
    esp_rom_delay_us(50);
    int d41_41 = gpio_get_level(GPIO_NUM_41);
    int d41_40 = gpio_get_level(GPIO_NUM_40);
    gpio_set_direction(GPIO_NUM_41, GPIO_MODE_INPUT);
    esp_rom_delay_us(50);
    // Drive 40 low, check both
    gpio_set_direction(GPIO_NUM_40, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level(GPIO_NUM_40, 0);
    esp_rom_delay_us(50);
    int d40_40 = gpio_get_level(GPIO_NUM_40);
    int d40_41 = gpio_get_level(GPIO_NUM_41);
    gpio_set_direction(GPIO_NUM_40, GPIO_MODE_INPUT);
    esp_rom_delay_us(50);
    // Also check I2C0 scan after restoring Wire
    Wire.begin(PIN_SDA, PIN_SCL, 400000);
    delay(2);
    int has77 = 0, has29 = 0;
    Wire.beginTransmission(0x77); if (Wire.endTransmission() == 0) has77 = 1;
    Wire.beginTransmission(0x29); if (Wire.endTransmission() == 0) has29 = 1;
    char out[240];
    snprintf(out, sizeof(out),
      "{\"idle\":[%d,%d],\"drv41L\":[%d,%d],\"drv40L\":[%d,%d],\"i2c77\":%d,\"i2c29\":%d}",
      idle40, idle41, d41_40, d41_41, d40_40, d40_41, has77, has29);
    server.send(200, "application/json", out);
  });
  server.on("/api/c2/id", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    bool sw = server.arg("swap").toInt() != 0;
    c2BusBegin(sw);
    uint8_t dev = 0, rev = 0;
    bool ok = c2InitPI(dev, rev);
    uint8_t b0[16] = {0}, b1[16] = {0};
    bool r0 = ok && c2ReadFlashBlock(0x0000, b0, 16);
    bool r1 = ok && c2ReadFlashBlock(0x1A00, b1, 16);
    c2BusEnd();
    char h0[40] = "", h1[40] = "";
    for (int i = 0; i < 16; i++) {
      snprintf(h0 + i * 2, 3, "%02X", b0[i]);
      snprintf(h1 + i * 2, 3, "%02X", b1[i]);
    }
    char out[260];
    snprintf(out, sizeof(out), "{\"ok\":%d,\"sw\":%d,\"dev\":\"0x%02X\",\"rev\":\"0x%02X\",\"r0\":%d,\"f0\":\"%s\",\"r1\":%d,\"f1a\":\"%s\"}",
             ok ? 1 : 0, sw ? 1 : 0, dev, rev, r0 ? 1 : 0, h0, r1 ? 1 : 0, h1);
    server.send(200, "application/json", out);
  });
  server.on("/api/c2/reset", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    c2BusBegin(server.arg("swap").toInt() != 0);
    c2BusEnd();
    server.send(200, "application/json", "{\"ok\":1}");
  });
  server.on("/api/c2/flash", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    uint32_t t0 = millis();
    c2BusBegin(server.arg("swap").toInt() != 0);
    uint8_t dev = 0, rev = 0;
    if (!c2InitPI(dev, rev)) {
      c2BusEnd();
      char e[96];
      snprintf(e, sizeof(e), "{\"ok\":0,\"err\":\"no_target\",\"dev\":\"0x%02X\",\"rev\":\"0x%02X\"}", dev, rev);
      server.send(500, "application/json", e);
      return;
    }
    if (!c2EraseAll()) {
      c2BusEnd();
      server.send(500, "application/json", "{\"ok\":0,\"err\":\"erase_fail\"}");
      return;
    }
    int pmin_ov = server.hasArg("pmin") ? server.arg("pmin").toInt() : -1;
    int pmax_ov = server.hasArg("pmax") ? server.arg("pmax").toInt() : -1;
    int freq_khz = (server.hasArg("freq") && server.arg("freq").toInt() == 96) ? 96 : 48;
    const uint8_t *imgPtr = (freq_khz == 96) ? C2_BLUEJAY_96_IMG : C2_BLUEJAY_IMG;
    if (pmin_ov >= 0 && (pmin_ov < 5 || pmin_ov > 40)) { server.send(400, "application/json", "{\"ok\":0,\"err\":\"pmin_range_5_40\"}"); return; }
    if (pmax_ov >= 0 && (pmax_ov < 5 || pmax_ov > 50)) { server.send(400, "application/json", "{\"ok\":0,\"err\":\"pmax_range_5_50\"}"); return; }
    auto getImgByte = [&](uint32_t idx) -> uint8_t {
      if (idx == 0x1A04u && pmin_ov >= 0) return (uint8_t)pmin_ov;
      if (idx == 0x1A07u && pmax_ov >= 0) return (uint8_t)pmax_ov;
      return pgm_read_byte(&imgPtr[idx]);
    };
    uint32_t flashed = 0;
    uint8_t blk[64];
    for (uint32_t a = 0; a < C2_FW_SIZE; a += 64) {
      bool allff = true;
      for (int i = 0; i < 64; i++) {
        blk[i] = getImgByte(a + i);
        if (blk[i] != 0xFF) allff = false;
      }
      if (allff) continue;
      if (!c2WriteFlashBlock((uint16_t)a, blk, 64)) {
        c2BusEnd();
        char e[96];
        snprintf(e, sizeof(e), "{\"ok\":0,\"err\":\"write_fail\",\"addr\":\"0x%04X\"}", (unsigned)a);
        server.send(500, "application/json", e);
        return;
      }
      flashed += 64;
    }
    uint32_t mism = 0;
    uint8_t rb[64];
    for (uint32_t a = 0; a < C2_FW_SIZE; a += 64) {
      if (!c2ReadFlashBlock((uint16_t)a, rb, 64)) { mism += 64; continue; }
      for (int i = 0; i < 64; i++) {
        if (rb[i] != getImgByte(a + i)) mism++;
      }
    }
    c2BusEnd();
    char out[240];
    snprintf(out, sizeof(out), "{\"ok\":%d,\"freq\":%d,\"dev\":\"0x%02X\",\"rev\":\"0x%02X\",\"flashed\":%u,\"mismatches\":%u,\"pmin\":%u,\"pmax\":%u,\"ms\":%u}",
             mism == 0 ? 1 : 0, freq_khz, dev, rev, (unsigned)flashed, (unsigned)mism,
             (unsigned)getImgByte(0x1A04u), (unsigned)getImgByte(0x1A07u), (unsigned)(millis() - t0));
    server.send(200, "application/json", out);
  });
  server.on("/api/c2/flashbin", HTTP_POST, []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    String body = server.arg("plain");
    size_t len = body.length();
    if (len == 0 || len > 8192) {
      server.send(400, "application/json", "{\"ok\":0,\"err\":\"bad_len\"}");
      return;
    }
    const uint8_t *data = (const uint8_t*)body.c_str();
    uint32_t t0 = millis();
    c2BusBegin(server.arg("swap").toInt() != 0);
    uint8_t dev = 0, rev = 0;
    if (!c2InitPI(dev, rev) || !c2EraseAll()) {
      c2BusEnd();
      server.send(500, "application/json", "{\"ok\":0,\"err\":\"init_or_erase_fail\"}");
      return;
    }
    for (size_t a = 0; a < len; a += 64) {
      uint8_t n = (len - a) > 64 ? 64 : (uint8_t)(len - a);
      if (!c2WriteFlashBlock((uint16_t)a, data + a, n)) {
        c2BusEnd();
        server.send(500, "application/json", "{\"ok\":0,\"err\":\"write_fail\"}");
        return;
      }
    }
    uint32_t mism = 0;
    uint8_t rb[64];
    for (size_t a = 0; a < len; a += 64) {
      uint8_t n = (len - a) > 64 ? 64 : (uint8_t)(len - a);
      if (!c2ReadFlashBlock((uint16_t)a, rb, n)) { mism += n; continue; }
      for (uint8_t i = 0; i < n; i++) if (rb[i] != data[a + i]) mism++;
    }
    c2BusEnd();
    char out[160];
    snprintf(out, sizeof(out), "{\"ok\":%d,\"len\":%u,\"mismatches\":%u,\"ms\":%u}",
             mism == 0 ? 1 : 0, (unsigned)len, (unsigned)mism, (unsigned)(millis() - t0));
    server.send(200, "application/json", out);
  });
  server.on("/api/dshot", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    int ch = server.arg("i").toInt();
    int cmd = server.arg("cmd").toInt();
    int n = server.hasArg("n") ? server.arg("n").toInt() : 20;
    int dt = server.hasArg("dt") ? server.arg("dt").toInt() : 2;
    bool tlm = server.hasArg("tlm") ? (server.arg("tlm").toInt() != 0) : (cmd >= 1 && cmd <= 47);
    uint32_t nt0 = server.hasArg("t0") ? (uint32_t)server.arg("t0").toInt() : g_dsT0;
    uint32_t nt1 = server.hasArg("t1") ? (uint32_t)server.arg("t1").toInt() : g_dsT1;
    uint32_t ntb = server.hasArg("tb") ? (uint32_t)server.arg("tb").toInt() : g_dsTB;
    if (nt0 < 100 || nt0 > 500 || nt1 <= nt0 + 80 || nt1 > 900 || ntb <= nt1 + 80 || ntb > 1200) {
      server.send(400, "application/json", "{\"ok\":0,\"err\":\"bad_timing\"}");
      return;
    }
    g_dsT0 = nt0; g_dsT1 = nt1; g_dsTB = ntb;
    if (ch < -1 || ch > 3 || cmd < 0 || cmd > 2047) { server.send(400, "application/json", "{\"ok\":0}"); return; }
    if (dt < 1) dt = 1;
    g_dshotHold = true;
    delay(5); // let any in-flight ctrlTask cycle finish
    for (int k = 0; k < n; k++) {
      if (ch < 0) { for (int c = 0; c < 4; c++) dshotSend(c, (uint16_t)cmd, tlm); }
      else { dshotSend(ch, (uint16_t)cmd, tlm); }
      delay(dt);
    }
    g_dshotHold = false;
    char buf[160];
    snprintf(buf, sizeof(buf), "{\"ok\":1,\"pg\":%d,\"ch\":%d,\"cmd\":%d,\"n\":%d,\"tlm\":%d,\"t0\":%u,\"t1\":%u,\"tb\":%u}",
             digitalRead(PIN_PGOOD), ch, cmd, n, tlm ? 1 : 0, (unsigned)g_dsT0, (unsigned)g_dsT1, (unsigned)g_dsTB);
    server.send(200, "application/json", buf);
  });
  server.on("/api/ramp", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    int ch = server.hasArg("i") ? server.arg("i").toInt() : 3;
    int p0 = server.hasArg("from") ? server.arg("from").toInt() : 0;   // 0..1000 (0.0%..100.0%)
    int p1 = server.hasArg("to") ? server.arg("to").toInt() : 1000;
    int ms = server.hasArg("ms") ? server.arg("ms").toInt() : 4000;
    if (ch < 0 || ch > 3 || p0 < 0 || p0 > 1000 || p1 < 0 || p1 > 1000 || ms < 200 || ms > 15000) {
      server.send(400, "application/json", "{\"ok\":0,\"err\":\"bad_arg\"}");
      return;
    }
    g_dshotHold = true;
    delay(5);
    int steps = ms / 2; // 500Hz continuous smooth ramp!
    for (int k = 0; k <= steps; k++) {
      int pm = p0 + (int)((int64_t)(p1 - p0) * k / steps);
      uint16_t v11 = (pm <= 0) ? 0 : (uint16_t)(48 + (uint32_t)pm * 1999u / 1000u);
      dshotSend(ch, v11, false);
      delay(2);
    }
    // Smooth ramp down to 0 over 400ms to prevent sudden regen spike
    for (int k = 200; k >= 0; k--) {
      int pm = (int)((int64_t)p1 * k / 200);
      uint16_t v11 = (pm <= 0) ? 0 : (uint16_t)(48 + (uint32_t)pm * 1999u / 1000u);
      dshotSend(ch, v11, false);
      delay(2);
    }
    g_dshotHold = false;
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"ok\":1,\"ch\":%d,\"from\":%d,\"to\":%d,\"ms\":%d}", ch, p0, p1, ms);
    server.send(200, "application/json", buf);
  });
  // ===== BLHeli_S / Bluejay 1-Wire (19200 bps half-duplex on PIN_DSHOT[0..3]) =====
  // Allows muting ESC autonomous startup beep (0x1A1B=0) without touching C2!
  static constexpr uint32_t OW_BIT_CYC = 12500u; // 240MHz / 19200 = 12500 cycles (52.083us)
  static auto owCrc16 = [](const uint8_t* data, size_t len) -> uint16_t {
    uint16_t crc = 0;
    for (size_t i = 0; i < len; i++) {
      uint8_t b = data[i];
      for (int bit = 0; bit < 8; bit++) {
        if (((b ^ (uint8_t)crc) & 1u) != 0) crc = (crc >> 1) ^ 0xA001u;
        else crc >>= 1;
        b >>= 1;
      }
    }
    return crc;
  };
  // True open-drain TX via GPIO.enable_w1ts/w1tc so hardware Serial1 RX mux stays 100% connected!
  static auto owTxByte = [](int pin, uint8_t b) {
    uint32_t mask = (1u << pin);
    GPIO.out_w1tc = mask; // output register LOW; enable_w1ts drives LOW, enable_w1tc releases HIGH
    uint32_t t0 = esp_cpu_get_cycle_count();
    portENTER_CRITICAL(&g_dsMux);
    GPIO.enable_w1ts = mask; // start bit (LOW)
    while ((esp_cpu_get_cycle_count() - t0) < OW_BIT_CYC) {}
    for (int i = 0; i < 8; i++) {
      if ((b >> i) & 1u) GPIO.enable_w1tc = mask;
      else GPIO.enable_w1ts = mask;
      uint32_t target = OW_BIT_CYC * (uint32_t)(i + 2);
      while ((esp_cpu_get_cycle_count() - t0) < target) {}
    }
    GPIO.enable_w1tc = mask; // stop bit (release HIGH)
    uint32_t endCyc = OW_BIT_CYC * 10u;
    while ((esp_cpu_get_cycle_count() - t0) < endCyc) {}
    portEXIT_CRITICAL(&g_dsMux);
  };
  static auto owTxBuf = [](int pin, const uint8_t* buf, size_t len) {
    for (size_t i = 0; i < len; i++) owTxByte(pin, buf[i]);
    // Drain our own echoed TX bytes from hardware UART1 RX FIFO immediately
    while (Serial1.available()) (void)Serial1.read();
  };
  static auto owRxBuf = [](int pin, uint8_t* out, size_t n, uint32_t firstTimeoutUs) -> bool {
    (void)pin;
    uint32_t t0 = micros();
    size_t got = 0;
    while (got < n) {
      int c = Serial1.read();
      if (c >= 0) {
        out[got++] = (uint8_t)c;
        t0 = micros();
      } else {
        uint32_t limit = (got == 0) ? firstTimeoutUs : 15000u;
        if ((micros() - t0) > limit) return false;
      }
    }
    return true;
  };
  static auto owRxByte = [](int pin, uint8_t* out, uint32_t timeoutUs) -> bool {
    return owRxBuf(pin, out, 1, timeoutUs);
  };
  static auto owSendCmd = [](int pin, const uint8_t* cmd, size_t len) {
    uint8_t tmp[16];
    memcpy(tmp, cmd, len);
    uint16_t c = owCrc16(tmp, len);
    tmp[len] = (uint8_t)(c & 0xFF);
    tmp[len + 1] = (uint8_t)(c >> 8);
    owTxBuf(pin, tmp, len + 2);
  };
  static auto owInit = [](int pin, uint8_t info[8]) -> bool {
    static const uint8_t initSeq[25] = {
      0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
      0x0D, 'B','L','H','e','l','i', 0xF4, 0x7D
    };
    delay(20);
    while (Serial1.available()) (void)Serial1.read();
    owTxBuf(pin, initSeq, sizeof(initSeq));
    uint8_t rx[9] = {0};
    if (!owRxBuf(pin, rx, 9, 60000u)) return false;
    memcpy(info, rx, 8);
    return (rx[8] == 0x30);
  };
  static auto owRead256 = [](int pin, uint16_t baseAddr, uint8_t out[256]) -> bool {
    // Read in 4x 64-byte chunks (35ms each, 100% Wi-Fi ISR & WDT safe!)
    uint8_t chunk[67];
    for (int blk = 0; blk < 4; blk++) {
      uint16_t a = baseAddr + (uint16_t)(blk * 64);
      uint8_t setAddr[4] = {0xFF, 0x00, (uint8_t)(a >> 8), (uint8_t)(a & 0xFF)};
      uint8_t ack = 0;
      owSendCmd(pin, setAddr, 4);
      if (!owRxByte(pin, &ack, 20000u) || ack != 0x30) return false;
      uint8_t readCmd[2] = {0x03, 64};
      owSendCmd(pin, readCmd, 2);
      if (!owRxBuf(pin, chunk, 67, 25000u)) return false;
      if (chunk[66] != 0x30) return false;
      uint16_t expCrc = owCrc16(chunk, 64);
      uint16_t gotCrc = (uint16_t)chunk[64] | ((uint16_t)chunk[65] << 8);
      if (gotCrc != expCrc) return false;
      memcpy(&out[blk * 64], chunk, 64);
    }
    return true;
  };

  // Synchronized 4-motor DShot Beacon chime (0.2ms skew across all 4 motors!)
  static auto playSyncChime = [](const char* seq) {
    if (g_armed) return;
    g_dshotHold = true;
    delay(6);
    for (int k = 0; k < 12; k++) {
      for (int c = 0; c < 4; c++) dshotSend(c, 0, false);
      delay(2);
    }
    for (const char* p = seq; *p; p++) {
      if (*p < '1' || *p > '5') { delay(180); continue; }
      uint16_t cmd = (uint16_t)(*p - '0');
      // Send the exact same Beacon command to all 4 ESCs within ~220us!
      for (int c = 0; c < 4; c++) dshotSend(c, cmd, true);
      // Keep DShot 0 frames alive during the ~250ms tone
      for (int k = 0; k < 125; k++) {
        delay(2);
        for (int c = 0; c < 4; c++) dshotSend(c, 0, false);
      }
    }
    g_dshotHold = false;
  };

  server.on("/api/chime", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    if (g_armed) { server.send(409, "application/json", "{\"ok\":0,\"err\":\"armed\"}"); return; }
    String seq = server.hasArg("seq") ? server.arg("seq") : String("135");
    if (seq.length() > 16) seq = seq.substring(0, 16);
    playSyncChime(seq.c_str());
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"ok\":1,\"seq\":\"%s\"}", seq.c_str());
    server.send(200, "application/json", buf);
  });

  server.on("/api/esc/1w_mute", []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    if (g_armed) { server.send(409, "application/json", "{\"ok\":0,\"err\":\"armed\"}"); return; }
    int onlyCh = server.hasArg("ch") ? server.arg("ch").toInt() : -1;
    int beepVal = server.hasArg("beep") ? server.arg("beep").toInt() : -1; // -1 = preserve existing Beep_Strength!
    int beaconVal = server.hasArg("beacon") ? server.arg("beacon").toInt() : 80;
    int melodyVal = server.hasArg("melody") ? server.arg("melody").toInt() : 0; // 0 = mute startup melody only
    bool dry = server.hasArg("dry") && server.arg("dry").toInt() != 0;
    bool forceRestore = server.hasArg("restore") && server.arg("restore").toInt() != 0;
    if (beepVal > 255) beepVal = 255;
    if (beaconVal < 0) beaconVal = 0; if (beaconVal > 255) beaconVal = 255;

    g_dshotHold = true;
    for (int c = 0; c < 4; c++) {
      pinMode(PIN_DSHOT[c], INPUT_PULLUP);
      gpio_pullup_en((gpio_num_t)PIN_DSHOT[c]);
    }
    delay(850); // Wait ~850ms idle HIGH so all 4 Bluejay ESCs exit DShot and enter 1-Wire listen!
    String resp = "{\"ok\":1,\"dry\":";
    resp += dry ? "1" : "0";
    resp += ",\"melody\":"; resp += melodyVal;
    resp += ",\"beep\":"; resp += beepVal;
    resp += ",\"beacon\":"; resp += beaconVal;
    resp += ",\"ch\":[";
    bool first = true;
    uint8_t page[256];
    uint8_t verify[256];
    for (int ch = 0; ch < 4; ch++) {
      if (onlyCh >= 0 && onlyCh != ch) continue;
      if (!first) resp += ",";
      first = false;
      int pin = PIN_DSHOT[ch];
      Serial1.end();
      Serial1.setRxBufferSize(512);
      Serial1.begin(19200, SERIAL_8N1, pin, -1);
      gpio_pullup_en((gpio_num_t)pin);
      uint8_t info[8] = {0};
      bool okInit = false;
      for (int attempt = 0; attempt < 3 && !okInit; attempt++) {
        okInit = owInit(pin, info);
        if (!okInit) delay(40);
      }
      if (!okInit) {
        // Always send CMD_RUN in case ESC entered bootloader on a prior attempt!
        uint8_t runCmd[4] = {0, 0, 0, 0};
        owTxBuf(pin, runCmd, 4);
        Serial1.end();
        resp += "{\"i\":" + String(ch) + ",\"ok\":0,\"err\":\"init_fail\"}";
        pinMode(pin, OUTPUT); digitalWrite(pin, HIGH);
        continue;
      }
      // Read 256-byte EEPROM page at 0x1A00 in 4x 64-byte interrupt-free chunks
      uint8_t setAddr[4] = {0xFF, 0x00, 0x1A, 0x00};
      uint8_t ack = 0;
      bool okRead = owRead256(pin, 0x1A00, page);
      bool sigOk = okRead && (memcmp(&page[0x50], "#BLHELI$", 8) == 0);
      int oldBeep = okRead ? (int)page[0x1B] : -1;
      int oldBeacon = okRead ? (int)page[0x1C] : -1;
      int oldMel = okRead ? (int)page[0x70] : -1;
      bool okWrite = false;
      int mism = -1;
      if ((sigOk || forceRestore) && !dry) {
        if (forceRestore) {
          for (int i = 0; i < 256; i++) page[i] = pgm_read_byte(&C2_FW[0x1A00 + i]);
        }
        if (beepVal >= 0) page[0x1B] = (uint8_t)beepVal;
        page[0x1C] = (uint8_t)beaconVal;
        page[0x1D] = 5; // keep Beacon_Delay = Infinite
        if (melodyVal >= 0) page[0x70] = (uint8_t)melodyVal; // 0 = mute startup melody only!
        // 1. Set address 0x1A00
        owSendCmd(pin, setAddr, 4);
        bool s1 = owRxByte(pin, &ack, 20000u) && (ack == 0x30);
        // 2. Erase 512B page at 0x1A00 (CMD_ERASE_FLASH = 0x02, param = 0x01)
        uint8_t eraseCmd[2] = {0x02, 0x01};
        bool s2 = false;
        if (s1) {
          owSendCmd(pin, eraseCmd, 2);
          s2 = owRxByte(pin, &ack, 80000u) && (ack == 0x30);
        }
        // 3. Set buffer 256B (CMD_SET_BUFFER = 0xFE, 0x00, 0x01, 0x00) + payload + CRC
        uint8_t setBufCmd[4] = {0xFE, 0x00, 0x01, 0x00};
        bool s3 = false;
        if (s2) {
          owSendCmd(pin, setBufCmd, 4);
          delayMicroseconds(500);
          uint16_t pcrc = owCrc16(page, 256);
          owTxBuf(pin, page, 256);
          uint8_t cb[2] = {(uint8_t)(pcrc & 0xFF), (uint8_t)(pcrc >> 8)};
          owTxBuf(pin, cb, 2);
          s3 = owRxByte(pin, &ack, 40000u) && (ack == 0x30);
        }
        // 4. Program flash at 0x1A00 (CMD_PROG_FLASH = 0x01, param = 0x01)
        uint8_t progCmd[2] = {0x01, 0x01};
        bool s4 = false;
        if (s3) {
          owSendCmd(pin, setAddr, 4);
          if (owRxByte(pin, &ack, 20000u) && (ack == 0x30)) {
            owSendCmd(pin, progCmd, 2);
            s4 = owRxByte(pin, &ack, 80000u) && (ack == 0x30);
          }
        }
        // 5. Readback verify (4x 64-byte chunks)
        if (s4 && owRead256(pin, 0x1A00, verify)) {
          mism = 0;
          for (int i = 0; i < 256; i++) if (verify[i] != page[i]) mism++;
          okWrite = (mism == 0);
        }
      }
      // Restart ESC into main Bluejay firmware (CMD_RUN = 0x00 x 4)
      uint8_t runCmd[4] = {0, 0, 0, 0};
      owTxBuf(pin, runCmd, 4);
      Serial1.end();
      pinMode(pin, OUTPUT);
      digitalWrite(pin, HIGH);
      gpio_pullup_en((gpio_num_t)pin);
      char cb[200];
      snprintf(cb, sizeof(cb), "{\"i\":%d,\"ok\":%d,\"sig\":%d,\"oldMel\":%d,\"oldBeep\":%d,\"oldBeacon\":%d,\"wrote\":%d,\"mism\":%d,\"info\":\"%02X%02X%02X%02X\"}",
               ch, (sigOk && (dry || okWrite)) ? 1 : 0, sigOk ? 1 : 0, oldMel, oldBeep, oldBeacon, okWrite ? 1 : 0, mism,
               info[0], info[1], info[2], info[3]);
      resp += cb;
    }
    resp += "]}";
    delay(40);
    g_dshotHold = false;
    server.send(200, "application/json", resp);
  });

  // Cycle-exact GPIO DShot300 is now built directly into dshotSend()!
  server.begin();
  startCamStreamServer();
  // One-shot startup chime task: waits 1.8s for all 4 ESCs to arm, then plays synchronized 1-3-5!
  xTaskCreate([](void*) {
    vTaskDelay(pdMS_TO_TICKS(1800));
    playSyncChime("135");
    vTaskDelete(nullptr);
  }, "bootChime", 3072, nullptr, 1, nullptr);'''
assert src.count(srv_anchor) == 1
src = src.replace(srv_anchor, cam_routes, 1)

out_dir = fw_dir / "generated" / "r7i_flight_cam"
out_dir.mkdir(parents=True, exist_ok=True)
(out_dir / "r7i_flight_cam.ino").write_text(src, encoding="utf-8", newline="\n")
print("Generated:", out_dir / "r7i_flight_cam.ino", "bytes:", len(src.encode("utf-8")))

# Compile with arduino-cli
if os.environ.get("GENERATE_ONLY") == "1":
    raise SystemExit(0)
cli = os.environ.get("ARDUINO_CLI", "arduino-cli")
cmd = [
    cli, "compile",
    "--fqbn", "esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi,PartitionScheme=min_spiffs,USBMode=hwcdc",
    "--output-dir", str(fw_dir / "build_cam"),
    str(out_dir),
]
print("Running:", " ".join(cmd))
subprocess.run(cmd, check=True)
print("COMPILE SUCCESS!")
