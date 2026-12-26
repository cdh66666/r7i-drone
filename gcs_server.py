import socket, threading, time, json, urllib.request, urllib.parse, os
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
import numpy as np, cv2

LOG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gcs_flight_log.csv')
log_lock = threading.Lock()
if not os.path.exists(LOG_PATH):
    with open(LOG_PATH, 'w', encoding='utf-8') as _f:
        _f.write('ts,event,arm,hover,thr,altCm,altEst,roll,pitch,yaw,px,py,vb,vidFps,rttMs,seq,m0,m1,m2,m3,failsafe\n')

def log_event(ev, st=None):
    try:
        s = st if st is not None else latest_state
        m = s.get('m', [0, 0, 0, 0])
        if not isinstance(m, list) or len(m) < 4: m = [0, 0, 0, 0]
        line = f"{time.time():.3f},{ev},{s.get('arm',0)},{cmd_hover},{cmd_thr},{cmd_alt_cm},{s.get('altEst',0)},{s.get('roll',0)},{s.get('pitch',0)},{s.get('yaw',0)},{s.get('px',0)},{s.get('py',0)},{s.get('vb',0)},{s.get('vidFps',0)},{s.get('rttMs',0)},{s.get('seq',0)},{m[0]},{m[1]},{m[2]},{m[3]},{s.get('failsafe','')}\n"
        with log_lock:
            with open(LOG_PATH, 'a', encoding='utf-8') as _f:
                _f.write(line)
    except Exception as e:
        print(f'[LOG_ERR] {e}', flush=True)

DRONE_IP = os.environ.get('R7I_DRONE_IP', '192.168.4.1')
GCS_PORT = int(os.environ.get('R7I_GCS_PORT', '8090'))
UI_TIMEOUT_S = 0.5
DRONE_TIMEOUT_S = 1.0

latest_state = {
    'imuHz': 0, 'exMax': 0, 'execUs': 0, 'roll': 0, 'pitch': 0, 'yaw': 0, 'vb': 0,
    'obs': 0, 'tx': 0, 'ty': 0, 'arm': 0, 'thr': 0, 'vidFps': 0.0,
    'rttMs': 0.0, 'mode': 0, 'visMode': 0, 'online': False, 'protoOk': False, 'failsafe': '',
    'altEst': 0, 'px': 0.0, 'py': 0.0, 'flowHz': 0.0, 'tofHz': 0.0, 'visConf': 0.0,
    'apCh': 0, 'txPwr': 56, 'imu': 0, 'camOk': 0, 'flowOk': 0, 'tofOk': 0, 'seq': 0
}
latest_jpg = b''
vid_seq = 0
vid_lock = threading.Lock()
state_lock = threading.Lock()

cmd_thr = 0
cmd_roll_mr = 0
cmd_pitch_mr = 0
cmd_yaw_mr = 0
cmd_alt_cm = 45
cmd_hover = 0
cmd_armed = False
arm_set_ts = 0.0
active_cid = None
arm_epoch = 0
cmd_seq = 0
proto_ok = False
last_ui_ts = 0.0
last_drone_ts = 0.0

def send_udp_stop_burst(seq=0, n=3):
    """Send idempotent UDP STOP=<seq> burst to port 14551; require EXPLICIT arm==0 and thr==0."""
    global cmd_seq
    confirmed = False
    payload = f'STOP={seq}'.encode() if seq > 0 else b'STOP'
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.25)
    try:
        for _ in range(n):
            try:
                s.sendto(payload, (DRONE_IP, 14551))
                data, _ = s.recvfrom(512)
                d = json.loads(data.decode())
                has_proto = ('arm' in d) and ('thr' in d)
                with state_lock:
                    if 'seq' in d:
                        cmd_seq = max(cmd_seq, int(d['seq']))
                    latest_state.update(d)
                    latest_state['online'] = True
                    latest_state['protoOk'] = has_proto
                if has_proto and d['arm'] == 0 and d['thr'] == 0:
                    confirmed = True
            except Exception:
                pass
    finally:
        s.close()
    return confirmed

def send_http_post(path, timeout=1.0):
    try:
        req = urllib.request.Request(f'http://{DRONE_IP}{path}', data=b'', method='POST')
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status == 200
    except Exception:
        return False

def trigger_failsafe_stop(reason):
    global cmd_armed, cmd_thr, cmd_roll_mr, cmd_pitch_mr, cmd_yaw_mr, cmd_alt_cm, cmd_hover, active_cid, arm_epoch, cmd_seq
    with state_lock:
        arm_epoch += 1
        cmd_seq += 1
        seq = cmd_seq
        cmd_armed = False
        cmd_thr = 0
        cmd_roll_mr = 0
        cmd_pitch_mr = 0
        cmd_yaw_mr = 0
        cmd_alt_cm = 45
        cmd_hover = 0
        active_cid = None
        latest_state['failsafe'] = reason
    udp_ok = send_udp_stop_burst(seq, 3)
    http_ok = send_http_post(f'/api/stop?seq={seq}', timeout=0.8)
    log_event(f'FAILSAFE:{reason}')
    print(f'[FAILSAFE] {reason} -> udp_ok={udp_ok} http_ok={http_ok}', flush=True)
    return udp_ok or http_ok

def http_ext_state_loop():
    """1 Hz background sync of extended telemetry (ToF/Flow/RF/sensors/visMode) without blocking 50Hz UDP."""
    ext_keys = ('altEst', 'px', 'py', 'flowHz', 'tofHz', 'visConf', 'apCh', 'txPwr',
                'imu', 'camOk', 'flowOk', 'tofOk', 'visMode', 'execUs')
    while True:
        try:
            with urllib.request.urlopen(f'http://{DRONE_IP}/api/state', timeout=1.2) as r:
                if r.status == 200:
                    d = json.loads(r.read().decode())
                    with state_lock:
                        for k in ext_keys:
                            if k in d:
                                latest_state[k] = d[k]
                        if 'visMode' in d:
                            latest_state['mode'] = d['visMode']
        except Exception:
            pass
        time.sleep(1.0)

def udp_vid_loop():
    global latest_jpg, vid_seq
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.25)
    last_sub = 0; f_cnt = 0; t_fps = time.perf_counter()
    while True:
        now = time.perf_counter()
        if now - last_sub >= 2.5:
            try: s.sendto(b'SUB', (DRONE_IP, 14552))
            except Exception: pass
            last_sub = now
        try:
            p, _ = s.recvfrom(1500)
            if len(p) == 1416 and p[0] == 0x52 and p[1] == 0x37 and p[5] == 1:
                arr = np.frombuffer(p[8:], dtype=np.uint8)
                g = np.empty(64*44, dtype=np.uint8)
                g[0::2] = (arr >> 4) * 17
                g[1::2] = (arr & 0x0F) * 17
                img = cv2.resize(g.reshape((44, 64)), (480, 330), interpolation=cv2.INTER_CUBIC)
                bgr = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
                with state_lock:
                    tx_v, ty_v, obs_v = latest_state['tx'], latest_state['ty'], latest_state['obs']
                cx = int(240 + tx_v * 240)
                cy = int(165 + ty_v * 165)
                cv2.line(bgr, (cx-18, cy), (cx+18, cy), (34, 197, 94), 2)
                cv2.line(bgr, (cx, cy-18), (cx, cy+18), (34, 197, 94), 2)
                cv2.circle(bgr, (cx, cy), 12, (34, 197, 94), 2)
                ax1 = int(240 + obs_v * 140)
                cv2.arrowedLine(bgr, (240, 300), (ax1, 300), (248, 189, 56), 3, tipLength=0.25)
                ok, enc = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    with vid_lock:
                        latest_jpg = enc.tobytes()
                        vid_seq += 1
                f_cnt += 1
                dt_fps = now - t_fps
                if dt_fps >= 1.0:
                    with state_lock:
                        latest_state['vidFps'] = round(f_cnt / dt_fps, 1) if dt_fps < 3.0 else round(f_cnt, 1)
                    f_cnt = 0; t_fps = now
        except Exception:
            pass

def udp_rc_loop():
    global cmd_armed, cmd_thr, cmd_roll_mr, cmd_pitch_mr, cmd_yaw_mr, cmd_alt_cm, cmd_hover, active_cid, last_drone_ts, proto_ok, cmd_seq
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.1)
    while True:
        t0 = time.perf_counter()
        now_m = time.monotonic()
        ui_alive = (last_ui_ts > 0.0) and ((now_m - last_ui_ts) <= UI_TIMEOUT_S)
        drone_alive = (last_drone_ts > 0.0) and ((now_m - last_drone_ts) <= DRONE_TIMEOUT_S)

        if cmd_armed and not drone_alive:
            trigger_failsafe_stop('TELEMETRY_LOST')
        elif cmd_armed and not ui_alive:
            trigger_failsafe_stop('UI_HEARTBEAT_LOST')

        try:
            with state_lock:
                armed_now = cmd_armed
                thr_now = cmd_thr
                r_now = cmd_roll_mr
                p_now = cmd_pitch_mr
                y_now = cmd_yaw_mr
                a_now = cmd_alt_cm
                h_now = cmd_hover
                p_ok = proto_ok
            if armed_now and ui_alive and drone_alive and p_ok:
                msg = f'THR={thr_now},{r_now},{p_now},{h_now},{y_now},{a_now}'.encode() if (r_now or p_now or h_now or y_now or a_now != 45) else f'THR={thr_now}'.encode()
            else:
                msg = b'PING'
            s.sendto(msg, (DRONE_IP, 14551))
            data, _ = s.recvfrom(512)
            rtt = round((time.perf_counter() - t0) * 1000.0, 1)
            d = json.loads(data.decode())
            has_proto = ('arm' in d) and ('thr' in d)
            last_drone_ts = time.monotonic()
            with state_lock:
                if 'seq' in d:
                    cmd_seq = max(cmd_seq, int(d['seq']))
                proto_ok = has_proto
                latest_state['rttMs'] = rtt
                latest_state['online'] = True
                latest_state['protoOk'] = has_proto
                latest_state.update(d)
                if d.get('arm') == 1 or cmd_armed:
                    log_event('TEL', latest_state)
                if has_proto and d['arm'] == 0 and cmd_armed and (time.monotonic() - arm_set_ts) > 0.35:
                    log_event('DRONE_DISARMED', latest_state)
                    cmd_armed = False
                    cmd_thr = 0
                    cmd_roll_mr = 0
                    cmd_pitch_mr = 0
                    cmd_hover = 0
                    active_cid = None
        except Exception:
            if (time.monotonic() - last_drone_ts) > DRONE_TIMEOUT_S:
                with state_lock:
                    latest_state['online'] = False
                    latest_state['vidFps'] = 0.0
                    latest_state['arm'] = 0

        rem = 0.020 - (time.perf_counter() - t0)
        if rem > 0: time.sleep(rem)

GCS_HTML = r"""<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><title>R7i 专业地面站全功能控制台</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#070d19;color:#e2e8f0;font-family:system-ui,"Microsoft YaHei",sans-serif;padding:14px}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;gap:12px;flex-wrap:wrap}
h1{margin:0;font-size:19px;color:#38bdf8;display:flex;align-items:center;gap:8px}
.badge{font-size:11px;padding:2px 8px;border-radius:999px;background:#0c4a6e;color:#7dd3fc;border:1px solid #0284c7;font-weight:700}
.pill{background:#0f172a;border:1px solid #263450;padding:5px 12px;border-radius:8px;font-family:Consolas,monospace;font-size:12.5px}
.banner{display:none;background:#7f1d1d;border:1px solid #ef4444;color:#fecaca;padding:8px 12px;border-radius:8px;margin-bottom:10px;font-weight:700;font-size:13px}
.main{display:grid;grid-template-columns:460px 1fr 310px;gap:12px;align-items:start}
.card{background:#0f172a;border:1px solid #1e293b;border-radius:12px;padding:12px;margin-bottom:12px}
.card h3{margin:0 0 8px;font-size:13px;color:#94a3b8;display:flex;justify-content:space-between;align-items:center}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px}
.kpi{background:#070d19;border:1px solid #1e293b;border-radius:8px;padding:8px}
.kpi span{display:block;font-size:11px;color:#94a3b8} .kpi b{font-size:16px;font-family:Consolas,monospace}
.sensors{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:8px}
.sdot{background:#070d19;border:1px solid #1e293b;border-radius:7px;padding:5px;text-align:center;font-size:11px;font-weight:700;color:#64748b}
.sdot.ok{border-color:#15803d;color:#4ade80;background:#052e16}
button{border:none;border-radius:8px;padding:8px 12px;font-size:13px;font-weight:700;cursor:pointer;margin:3px 3px 3px 0}
.stop{background:#dc2626;color:#fff;width:100%;font-size:16px;padding:12px;margin-bottom:6px}
.arm{background:#d97706;color:#fff;width:100%;padding:10px} .arm.on{background:#16a34a} .arm:disabled{background:#334155;color:#94a3b8;cursor:not-allowed}
.mbtn{background:#1e293b;color:#cbd5e1;border:1px solid #334155;flex:1} .mbtn.on{background:#0284c7;color:#fff;border-color:#38bdf8}
.tbtn{background:#1e293b;color:#e2e8f0;border:1px solid #334155;font-size:12px;padding:6px 10px}
.tbtn:hover{border-color:#38bdf8}
.row{display:flex;gap:6px;flex-wrap:wrap}
input[type=range]{width:100%;accent-color:#f59e0b;height:26px}
canvas{width:100%;background:#050914;border-radius:8px;border:1px solid #1e293b;display:block}
.subgrid{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin-bottom:10px}
</style></head><body>
<div class="top">
  <h1>R7i 专业地面站全功能控制台 <span class="badge">550fecb 安全联锁</span></h1>
  <div class="pill" id="link">连接中...</div>
</div>
<div class="banner" id="alertBanner"></div>

<div class="main">
  <!-- Left: FPV + RF & Blackbox Tools -->
  <div>
    <div class="card">
      <h3><span>实时 FPV 图传（绿框=跟踪 · 青箭=避障）</span><span id="fpsBadge" style="color:#38bdf8;font-family:Consolas">0 fps</span></h3>
      <img id="fpvImg" src="/mjpeg" style="width:100%;border-radius:8px;border:1px solid #1e293b;background:#050914;min-height:280px;display:block">
      <div class="sensors">
        <div class="sdot" id="sImu">IMU</div>
        <div class="sdot" id="sCam">CAM</div>
        <div class="sdot" id="sFlow">FLOW</div>
        <div class="sdot" id="sTof">ToF</div>
      </div>
      <div style="margin-top:8px;font-size:11.5px;color:#94a3b8">快捷键：<b>长按 Enter (0.8s)</b> 解锁 · <b>短按 Enter</b> 一键悬停 · <b>L</b> 2秒缓降 · <b>W/S/A/D</b> 前后左右 · <b>Q/E</b> 偏航 · <b>↑/↓</b> 高度 · <b>Space</b> 急停</div>
    </div>

    <div class="card">
      <h3><span>射频无线调优 & 黑匣子诊断</span><span id="rfInfo" style="color:#22c55e;font-family:Consolas">CH- / - dBm</span></h3>
      <div class="row" style="margin-bottom:6px">
        <button class="tbtn" onclick="setPwr(34)">8.5 dBm</button>
        <button class="tbtn" onclick="setPwr(44)">11 dBm</button>
        <button class="tbtn" onclick="setPwr(56)" style="border-color:#22c55e">14 dBm (推荐)</button>
        <button class="tbtn" onclick="setPwr(68)">17 dBm</button>
        <button class="tbtn" onclick="setPwr(80)">20 dBm</button>
      </div>
      <div class="row">
        <button class="tbtn" onclick="scanCh()">📡 扫描优选信道</button>
        <button class="tbtn" onclick="resetStats()">🔄 重置耗时统计</button>
        <button class="tbtn" onclick="location.href='/api/bb'">💾 下载黑匣子 CSV</button>
      </div>
    </div>
  </div>

  <!-- Middle: HUD + 2D Trajectory + Telemetry KPIs + Exec Sparkline -->
  <div>
    <div class="card">
      <div class="subgrid">
        <div>
          <h3>人工地平仪 (Roll / Pitch)</h3>
          <canvas id="hud" width="260" height="200" style="height:200px"></canvas>
        </div>
        <div>
          <h3>2D 光流融合轨迹 (±1.0 m)</h3>
          <canvas id="traj" width="260" height="200" style="height:200px"></canvas>
        </div>
      </div>
      <div class="grid3">
        <div class="kpi"><span>电池电压 VBAT</span><b id="vb" style="color:#22c55e">-</b></div>
        <div class="kpi"><span>ToF 融合高度</span><b id="alt" style="color:#38bdf8">-</b></div>
        <div class="kpi"><span>光流位置 (X, Y)</span><b id="pos">-</b></div>
        <div class="kpi"><span>IMU / UDP 延迟</span><b id="imu" style="color:#38bdf8">-</b></div>
        <div class="kpi"><span>姿态 R / P / Y</span><b id="att">-</b></div>
        <div class="kpi"><span>视觉置信 / 避障</span><b id="vis" style="color:#a855f7">-</b></div>
      </div>
    </div>

    <div class="card">
      <h3><span>Core1 500Hz 控制环执行耗时 (预算 1116 us)</span><span id="exTxt" style="font-family:Consolas;color:#38bdf8">-</span></h3>
      <canvas id="exCv" width="520" height="110" style="height:110px"></canvas>
    </div>
  </div>

  <!-- Right: Flight Control & Safety Interlocks -->
  <div>
    <div class="card">
      <h3><span>飞行控制（安全联锁）</span><span id="seqTxt" style="font-family:Consolas;color:#64748b">seq=0</span></h3>
      <button class="stop" onclick="stopAll()">🛑 急停断桨 (Space)</button>
      <button class="arm" id="armBtn" onclick="if(st.arm) stopAll();" disabled>等待飞控上线...</button>
      <div style="height:6px;background:#1e293b;border-radius:4px;overflow:hidden;margin:4px 0 6px"><div id="holdBar" style="height:100%;width:0%;background:#22c55e;transition:width 30ms linear"></div></div>
      <button class="tbtn" id="hoverBtn" onclick="toggleHover()" style="width:100%;margin-top:2px;background:#0369a1;color:#fff;border-color:#38bdf8;padding:9px">🚁 一键悬停 (解锁后短按 Enter)</button>
      <button class="tbtn" id="landBtn" onclick="triggerSoftLand()" style="width:100%;margin-top:6px;background:#0f766e;color:#fff;border-color:#2dd4bf;padding:9px">🛬 2秒缓降 (L 键 · 纯转速2s降到0)</button>
      <div style="margin:14px 0 8px">
        <div style="display:flex;justify-content:space-between;font-size:14px;font-weight:700;color:#f59e0b">
          <span>油门 Throttle</span><span id="tv">0%</span>
        </div>
        <input id="ts" type="range" min="0" max="100" value="0" oninput="setThr(this.value)">
        <div class="row" style="margin-top:4px">
          <button class="tbtn" style="flex:1" onclick="setThr(0)">油门归零 0%</button>
          <button class="tbtn" style="flex:1" onclick="setThr(Math.max(0,thr-5))">-5%</button>
          <button class="tbtn" style="flex:1" onclick="setThr(Math.min(100,thr+5))">+5%</button>
        </div>
      </div>
    </div>

    <div class="card">
      <h3>视觉飞行模式（机端真实回显）</h3>
      <div class="row">
        <button class="mbtn on" id="m0" onclick="setMode(0)">悬停</button>
        <button class="mbtn" id="m1" onclick="setMode(1)">避障</button>
        <button class="mbtn" id="m2" onclick="setMode(2)">跟踪</button>
      </div>
      <div style="margin-top:10px;font-size:12px;color:#94a3b8;line-height:1.5">
        • <b>悬停</b>：光流定点 + ToF 定高<br>
        • <b>避障</b>：前向光流/边缘避障转向<br>
        • <b>跟踪</b>：自动追踪画面移动目标
      </div>
    </div>

    <div class="card">
      <h3>安全联锁状态</h3>
      <div style="font-size:12px;color:#cbd5e1;line-height:1.65" id="safetyBox">
        • 协议校验：<b id="pOk">-</b><br>
        • 关页断联：<b>0.5s 自动锁桨 + UDP STOP</b><br>
        • 遥测断联：<b>1.0s 自动锁桨 + 停发油门</b><br>
        • 急停确认：<b>显式 arm=0 & thr=0</b>
      </div>
    </div>
  </div>
</div>

<script>
const CID = Math.random().toString(36).slice(2, 10);
let st={arm:0,online:false,protoOk:false,roll:0,pitch:0,yaw:0,px:0,py:0}, thr=0;
const trail=[], exHist=[];
function showAlert(msg){
  const b=document.getElementById('alertBanner');
  if(!msg){b.style.display='none';b.textContent='';return;}
  b.style.display='block';b.textContent=msg;
}
async function stopAll(){
  thr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0%';
  try{
    const r=await fetch('/api/stop',{method:'POST'});
    const j=await r.json();
    if(!r.ok||!j.ok) showAlert('⚠️ 急停未收到飞控显式确认（arm=0,thr=0），请立即物理断电！');
    else showAlert('');
  }catch(e){ showAlert('⚠️ 本地地面站通信异常，请立即物理断电！'); }
}
const ENTER_HOLD_MS = 800;
let enterDownTs = 0, enterTimer = null, enterArmedThisPress = false;
function resetEnterHold(){
  enterDownTs = 0;
  if(enterTimer){ clearInterval(enterTimer); enterTimer = null; }
  const bar = document.getElementById('holdBar');
  if(bar) bar.style.width = '0%';
}
async function doArmDirect(){
  if(st.arm) return;
  if(!st.online){showAlert('⚠️ 飞控离线，禁止解锁！');return;}
  if(!st.protoOk){showAlert('⚠️ 飞控固件协议过旧（缺少 arm/thr 字段），禁止解锁！');return;}
  thr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0%';
  try{
    const r=await fetch('/api/arm?on=1&cid='+CID,{method:'POST'});
    const j=await r.json();
    if(!r.ok||!j.ok) showAlert('⚠️ 解锁失败：'+(j.err||'飞控未响应'));
    else showAlert('');
  }catch(e){ showAlert('⚠️ 解锁请求异常'); }
}
const keys={}; let hoverMode=0, altCm=45;
function sendStick(){
  if(!st.arm) return;
  const T=60, Y=400; // ~3.4 deg tilt, 0.4 rad/s yaw
  const r=(keys.d?T:0)-(keys.a?T:0);
  const p=(keys.w?T:0)-(keys.s?T:0);
  const y=(keys.e?Y:0)-(keys.q?Y:0);
  fetch(`/api/thr?v=${Math.round(thr*10)}&r=${r}&p=${p}&h=${hoverMode}&y=${y}&a=${altCm}&cid=${CID}`,{method:'POST'});
}
function setThr(v){thr=Math.max(0,Math.min(100,+v));document.getElementById('ts').value=thr;document.getElementById('tv').textContent=thr+'%';sendStick();}
function toggleHover(){
  if(!st.arm){showAlert('⚠️ 未解锁：请长按 Enter 0.8s 直接解锁电机');return;}
  hoverMode=(hoverMode===1)?0:1;
  document.getElementById('hoverBtn').textContent=(hoverMode===1)?`✅ 一键悬停中 ${altCm}cm (短按 Enter 退出)`:'🚁 一键悬停 (解锁后短按 Enter)';
  sendStick();
}
function triggerSoftLand(){
  if(!st.arm){showAlert('⚠️ 未解锁，无需缓降');return;}
  hoverMode=2;
  document.getElementById('hoverBtn').textContent='🛬 2秒缓降中... (Space 仍可随时急停)';
  sendStick();
}
async function setMode(m){
  const r=await fetch('/api/mode?m='+m,{method:'POST'});
  if(!r.ok) showAlert('⚠️ 切换模式失败：飞控未响应');
}
async function setPwr(q){
  const r=await fetch('/api/txpwr?q='+q,{method:'POST'});
  if(r.ok) showAlert(''); else showAlert('⚠️ 设置发射功率失败');
}
async function scanCh(){
  const r=await fetch('/api/scan?apply=1',{method:'POST'});
  if(r.ok) showAlert(''); else showAlert('⚠️ 信道扫描失败');
}
async function resetStats(){
  trail.length=0; exHist.length=0;
  await fetch('/api/resetstats',{method:'POST'});
}
window.addEventListener('keydown',e=>{
  if(e.code==='Space'){e.preventDefault();resetEnterHold();hoverMode=0;stopAll();return;}
  if(e.key==='Enter'){
    e.preventDefault();
    if(e.repeat) return;
    if(st.arm){ toggleHover(); return; }
    if(!st.online || !st.protoOk){ showAlert('⚠️ 飞控离线或协议未就绪，禁止解锁'); return; }
    enterArmedThisPress = false;
    enterDownTs = performance.now();
    if(enterTimer) clearInterval(enterTimer);
    enterTimer = setInterval(()=>{
      const pct = Math.min(100, ((performance.now() - enterDownTs) / ENTER_HOLD_MS) * 100);
      const bar = document.getElementById('holdBar');
      if(bar) bar.style.width = pct + '%';
      if(pct >= 100 && !enterArmedThisPress){
        enterArmedThisPress = true;
        resetEnterHold();
        doArmDirect();
      }
    }, 30);
    return;
  }
  if(!st.arm) return;
  const k=e.key.toLowerCase();
  if(k==='l'){ e.preventDefault(); triggerSoftLand(); return; }
  if(k==='w'||k==='s'||k==='a'||k==='d'||k==='q'||k==='e'){
    e.preventDefault(); if(!keys[k]){keys[k]=true; sendStick();} return;
  }
  if(e.key==='ArrowUp'){e.preventDefault();altCm=Math.min(150,altCm+5);if(hoverMode===1)document.getElementById('hoverBtn').textContent=`✅ 一键悬停中 ${altCm}cm (短按 Enter 退出)`;sendStick();return;}
  if(e.key==='ArrowDown'){e.preventDefault();altCm=Math.max(15,altCm-5);if(hoverMode===1)document.getElementById('hoverBtn').textContent=`✅ 一键悬停中 ${altCm}cm (短按 Enter 退出)`;sendStick();return;}
});
window.addEventListener('keyup',e=>{
  if(e.key==='Enter'){ resetEnterHold(); return; }
  const k=e.key.toLowerCase();
  if(k==='w'||k==='s'||k==='a'||k==='d'||k==='q'||k==='e'){
    keys[k]=false; sendStick();
  }
});
window.addEventListener('blur', ()=>{
  resetEnterHold();
  for(const k of ['w','s','a','d','q','e']) keys[k]=false;
  if(st.arm) sendStick();
});
window.addEventListener('beforeunload',()=>{ try{navigator.sendBeacon('/api/stop?unload=1&cid='+CID);}catch(e){} });
window.addEventListener('pagehide',()=>{ try{navigator.sendBeacon('/api/stop?unload=1&cid='+CID);}catch(e){} });

function drawHud(){
  const cv=document.getElementById('hud'),c=cv.getContext('2d'),w=cv.width,h=cv.height;
  c.clearRect(0,0,w,h);
  c.save(); c.translate(w/2,h/2); c.rotate(-st.roll*Math.PI/180);
  const py=st.pitch*3;
  c.fillStyle='#0c4a6e'; c.fillRect(-w,-h+py,w*2,h);
  c.fillStyle='#451a03'; c.fillRect(-w,py,w*2,h);
  c.strokeStyle='#38bdf8'; c.lineWidth=2; c.beginPath(); c.moveTo(-w,py); c.lineTo(w,py); c.stroke();
  c.restore();
  c.strokeStyle='#facc15'; c.lineWidth=3;
  c.beginPath(); c.moveTo(w/2-30,h/2); c.lineTo(w/2-8,h/2); c.moveTo(w/2+8,h/2); c.lineTo(w/2+30,h/2); c.stroke();
}
function drawTraj(){
  const cv=document.getElementById('traj'),g=cv.getContext('2d'),w=cv.width,h=cv.height;
  g.clearRect(0,0,w,h);
  g.strokeStyle='#1e293b'; g.beginPath(); g.moveTo(w/2,0); g.lineTo(w/2,h); g.moveTo(0,h/2); g.lineTo(w,h/2); g.stroke();
  g.strokeStyle='#22c55e'; g.lineWidth=2; g.beginPath();
  trail.forEach((p,i)=>{const x=w/2+p[0]*85,y=h/2-p[1]*85; if(!i)g.moveTo(x,y); else g.lineTo(x,y);}); g.stroke();
  if(trail.length){const l=trail[trail.length-1]; g.fillStyle='#f59e0b'; g.beginPath(); g.arc(w/2+l[0]*85,h/2-l[1]*85,4,0,6.28); g.fill();}
}
function drawEx(){
  const cv=document.getElementById('exCv'),c=cv.getContext('2d'),w=cv.width,h=cv.height;
  c.clearRect(0,0,w,h);
  const yBudget=h-(1116/2000)*h;
  c.strokeStyle='#22c55e66'; c.setLineDash([4,4]); c.beginPath(); c.moveTo(0,yBudget); c.lineTo(w,yBudget); c.stroke(); c.setLineDash([]);
  c.strokeStyle='#38bdf8'; c.lineWidth=2; c.beginPath();
  exHist.forEach((v,i)=>{const x=i*(w/120),y=h-Math.min(h-4,Math.max(4,(v/2000)*h)); if(!i)c.moveTo(x,y); else c.lineTo(x,y);}); c.stroke();
}
async function poll(){
  try{
    const d=await (await fetch('/api/state?cid='+CID)).json(); st=d;
    const linkEl=document.getElementById('link');
    if(!d.online){
      linkEl.textContent='🔴 飞控离线 OFFLINE';
      linkEl.style.borderColor='#ef4444';
    }else{
      linkEl.textContent=`🟢 在线 | 图传 ${d.vidFps} fps | UDP ${d.rttMs} ms | ${d.arm?'已解锁':'已上锁'}`;
      linkEl.style.borderColor='#15803d';
    }
    document.getElementById('fpsBadge').textContent=d.vidFps+' fps';
    document.getElementById('vb').textContent=(d.vb/1000).toFixed(2)+' V';
    document.getElementById('alt').textContent=(d.altEst||0)+' mm';
    document.getElementById('pos').textContent=`${(d.px||0).toFixed(2)}, ${(d.py||0).toFixed(2)} m`;
    document.getElementById('imu').textContent=d.imuHz+' Hz / '+d.rttMs+' ms';
    document.getElementById('att').textContent=`${d.roll}° / ${d.pitch}° / ${d.yaw}°`;
    document.getElementById('vis').textContent=`${d.visConf||0}% / ${d.obs}`;
    document.getElementById('rfInfo').textContent=`CH${d.apCh||'-'} / ${((d.txPwr||56)*0.25).toFixed(1)} dBm`;
    document.getElementById('exTxt').textContent=`${d.execUs||0} us (Max ${d.exMax} us)`;
    document.getElementById('seqTxt').textContent='seq='+(d.seq||0);
    document.getElementById('pOk').textContent=d.protoOk?'✅ 新协议已验证':'⚠️ 旧协议/未连接';
    document.getElementById('sImu').className='sdot'+(d.imu?' ok':'');
    document.getElementById('sCam').className='sdot'+(d.camOk?' ok':'');
    document.getElementById('sFlow').className='sdot'+(d.flowOk?' ok':'');
    document.getElementById('sTof').className='sdot'+(d.tofOk?' ok':'');
    for(let i=0;i<3;i++) document.getElementById('m'+i).className='mbtn'+(d.visMode===i?' on':'');
    const ab=document.getElementById('armBtn');
    ab.disabled=(!d.online || !d.protoOk) && !d.arm;
    ab.textContent=!d.online?'飞控离线（禁止解锁）':(!d.protoOk?'旧固件（禁止解锁）':(d.arm?'✅ 机端已解锁（点此或按 Space 上锁）':'长按 Enter (0.8s) 直接解锁'));
    ab.className='arm'+(d.arm?' on':'');
    if(!d.arm && thr>0){thr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0%';}
    if(d.online){
      trail.push([d.px||0, d.py||0]); if(trail.length>150) trail.shift();
      exHist.push(d.execUs||d.exMax||0); if(exHist.length>120) exHist.shift();
    }
    drawHud(); drawTraj(); drawEx();
  }catch(e){}
}
setInterval(poll,80); poll();
</script></body></html>"""

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args): pass
    def _send_json(self, code, obj):
        b = json.dumps(obj).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def _parse(self):
        u = urllib.parse.urlsplit(self.path)
        return u.path, urllib.parse.parse_qs(u.query)

    def do_GET(self):
        global last_ui_ts
        path, qs = self._parse()
        if path == '/':
            b = GCS_HTML.encode('utf-8')
            self.send_response(200); self.send_header('Content-Type', 'text/html; charset=utf-8'); self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
        elif path == '/api/state':
            cid = qs.get('cid', [None])[0]
            with state_lock:
                if cmd_armed and active_cid is not None and cid == active_cid:
                    last_ui_ts = time.monotonic()
                snap = dict(latest_state)
            self._send_json(200, snap)
        elif path == '/api/bb':
            try:
                with urllib.request.urlopen(f'http://{DRONE_IP}/api/bb', timeout=5) as r:
                    data = r.read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/csv; charset=utf-8')
                self.send_header('Content-Disposition', 'attachment; filename="r7i_blackbox.csv"')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except Exception:
                self._send_json(504, {'ok': 0, 'err': 'bb_fetch_failed'})
        elif path == '/mjpeg':
            self.send_response(200); self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame'); self.end_headers()
            last_seq = -1
            try:
                while True:
                    with vid_lock:
                        jpg, cur_seq = latest_jpg, vid_seq
                    if jpg and cur_seq != last_seq:
                        last_seq = cur_seq
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                    time.sleep(0.015)
            except Exception: pass
        else:
            self.send_response(404); self.end_headers()

    def do_POST(self):
        global cmd_thr, cmd_roll_mr, cmd_pitch_mr, cmd_yaw_mr, cmd_alt_cm, cmd_hover, cmd_armed, arm_set_ts, active_cid, arm_epoch, cmd_seq, last_ui_ts
        path, qs = self._parse()
        if path == '/api/stop':
            is_unload = (qs.get('unload', ['0'])[0] == '1')
            cid = qs.get('cid', [None])[0]
            if is_unload:
                with state_lock:
                    if (not cmd_armed) or (active_cid is None) or (cid != active_cid):
                        self._send_json(200, {'ok': 1, 'ignored': 'passive_observer_unload'})
                        return
            with state_lock:
                arm_epoch += 1
                cmd_seq += 1
                seq = cmd_seq
                cmd_armed = False
                cmd_thr = 0
                cmd_roll_mr = 0
                cmd_pitch_mr = 0
                cmd_yaw_mr = 0
                cmd_alt_cm = 45
                cmd_hover = 0
                active_cid = None
                latest_state['failsafe'] = ''
            udp_ok = send_udp_stop_burst(seq, 3)
            http_ok = send_http_post(f'/api/stop?seq={seq}', timeout=1.0)
            if udp_ok or http_ok:
                self._send_json(200, {'ok': 1, 'confirmed': 1, 'udp': int(udp_ok), 'http': int(http_ok)})
            else:
                self._send_json(504, {'ok': 0, 'confirmed': 0, 'err': 'drone_unreachable'})
        elif path == '/api/arm':
            want_arm = (qs.get('on', ['0'])[0] == '1')
            cid = qs.get('cid', ['default'])[0]
            with state_lock:
                if want_arm and not proto_ok:
                    self._send_json(409, {'ok': 0, 'err': 'legacy_proto_rejected'})
                    return
                my_epoch = arm_epoch
                cmd_seq += 1
                seq = cmd_seq
                cmd_thr = 0
                latest_state['failsafe'] = ''
            ok = send_http_post(f'/api/arm?on={1 if want_arm else 0}&seq={seq}', timeout=1.5)
            with state_lock:
                if want_arm and arm_epoch != my_epoch:
                    cmd_armed = False
                    cmd_thr = 0
                    active_cid = None
                    preempted = True
                elif ok:
                    cmd_armed = want_arm
                    active_cid = cid if want_arm else None
                    if want_arm:
                        now_m = time.monotonic()
                        arm_set_ts = now_m
                        last_ui_ts = now_m
                    preempted = False
                else:
                    cmd_armed = False
                    active_cid = None
                    preempted = False
            if preempted:
                with state_lock:
                    cmd_seq += 1
                    pseq = cmd_seq
                send_udp_stop_burst(pseq, 2)
                log_event('ARM_PREEMPTED')
                self._send_json(409, {'ok': 0, 'err': 'preempted_by_stop'})
            elif ok:
                log_event(f'ARM:{int(want_arm)}')
                self._send_json(200, {'ok': 1, 'arm': int(want_arm)})
            else:
                self._send_json(504, {'ok': 0, 'err': 'drone_unreachable'})
        elif path == '/api/thr':
            cid = qs.get('cid', [None])[0]
            try:
                v = max(0, min(1000, int(qs.get('v', ['0'])[0])))
                r_mr = max(-150, min(150, int(qs.get('r', ['0'])[0])))
                p_mr = max(-150, min(150, int(qs.get('p', ['0'])[0])))
                y_mr = max(-800, min(800, int(qs.get('y', ['0'])[0])))
                a_cm = max(15, min(150, int(qs.get('a', ['45'])[0])))
                hov = int(qs.get('h', ['0'])[0])
                hov = 2 if hov == 2 else (1 if hov == 1 else 0)
                with state_lock:
                    if cmd_armed and active_cid is not None and cid == active_cid:
                        last_ui_ts = time.monotonic()
                        cmd_thr = v
                        cmd_roll_mr = r_mr
                        cmd_pitch_mr = p_mr
                        cmd_yaw_mr = y_mr
                        cmd_alt_cm = a_cm
                        cmd_hover = hov
                    else:
                        cmd_thr = 0; cmd_roll_mr = 0; cmd_pitch_mr = 0; cmd_yaw_mr = 0; cmd_hover = 0
                self._send_json(200, {'ok': 1, 'thr': cmd_thr, 'r': cmd_roll_mr, 'p': cmd_pitch_mr, 'y': cmd_yaw_mr, 'a': cmd_alt_cm, 'h': cmd_hover})
            except Exception:
                self._send_json(400, {'ok': 0, 'err': 'bad_thr'})
        elif path in ('/api/mode', '/api/txpwr', '/api/resetstats'):
            ok = send_http_post(self.path, timeout=1.2)
            if ok: self._send_json(200, {'ok': 1})
            else: self._send_json(504, {'ok': 0, 'err': 'drone_unreachable'})
        elif path == '/api/scan':
            try:
                with urllib.request.urlopen(f'http://{DRONE_IP}{self.path}', timeout=5) as r:
                    self._send_json(200, json.loads(r.read().decode()))
            except Exception:
                self._send_json(504, {'ok': 0, 'err': 'scan_failed'})
        else:
            self._send_json(404, {'ok': 0, 'err': 'not_found'})

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer): daemon_threads = True

if __name__ == '__main__':
    threading.Thread(target=udp_vid_loop, daemon=True).start()
    threading.Thread(target=udp_rc_loop, daemon=True).start()
    threading.Thread(target=http_ext_state_loop, daemon=True).start()
    print(f'R7i Pro GCS running at http://127.0.0.1:{GCS_PORT}/ (drone={DRONE_IP})', flush=True)
    ThreadedHTTPServer(('127.0.0.1', GCS_PORT), Handler).serve_forever()
