import socket, threading, time, json, urllib.request, urllib.parse, os
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
import numpy as np, cv2

DRONE_IP = os.environ.get('R7I_DRONE_IP', '192.168.4.1')
GCS_PORT = int(os.environ.get('R7I_GCS_PORT', '8090'))
UI_TIMEOUT_S = 0.5
DRONE_TIMEOUT_S = 1.0

latest_state = {
    'imuHz': 0, 'exMax': 0, 'roll': 0, 'pitch': 0, 'yaw': 0, 'vb': 0,
    'obs': 0, 'tx': 0, 'ty': 0, 'arm': 0, 'thr': 0, 'vidFps': 0.0,
    'rttMs': 0.0, 'mode': 0, 'online': False, 'protoOk': False, 'failsafe': ''
}
latest_jpg = b''
vid_lock = threading.Lock()
state_lock = threading.Lock()

cmd_thr = 0
cmd_armed = False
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
    global cmd_armed, cmd_thr, active_cid, arm_epoch, cmd_seq
    with state_lock:
        arm_epoch += 1
        cmd_seq += 1
        seq = cmd_seq
        cmd_armed = False
        cmd_thr = 0
        active_cid = None
        latest_state['failsafe'] = reason
    udp_ok = send_udp_stop_burst(seq, 3)
    http_ok = send_http_post(f'/api/stop?seq={seq}', timeout=0.8)
    print(f'[FAILSAFE] {reason} -> udp_ok={udp_ok} http_ok={http_ok}', flush=True)
    return udp_ok or http_ok

def udp_vid_loop():
    global latest_jpg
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
                    with vid_lock: latest_jpg = enc.tobytes()
                f_cnt += 1
                if now - t_fps >= 1.0:
                    with state_lock:
                        latest_state['vidFps'] = round(f_cnt / (now - t_fps), 1)
                    f_cnt = 0; t_fps = now
        except Exception:
            pass

def udp_rc_loop():
    global cmd_armed, cmd_thr, active_cid, last_drone_ts, proto_ok, cmd_seq
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.1)
    while True:
        t0 = time.perf_counter()
        now_m = time.monotonic()
        ui_alive = (last_ui_ts > 0.0) and ((now_m - last_ui_ts) <= UI_TIMEOUT_S)
        drone_alive = (last_drone_ts > 0.0) and ((now_m - last_drone_ts) <= DRONE_TIMEOUT_S)

        # P0 Safety Failsafes: disarm + STOP if EITHER drone telemetry OR active controller UI is lost
        if cmd_armed and not drone_alive:
            trigger_failsafe_stop('TELEMETRY_LOST')
        elif cmd_armed and not ui_alive:
            trigger_failsafe_stop('UI_HEARTBEAT_LOST')

        try:
            with state_lock:
                armed_now = cmd_armed
                thr_now = cmd_thr
                p_ok = proto_ok
            # Only send THR= when armed, active UI alive, drone telemetry alive, AND protocol verified
            msg = f'THR={thr_now}'.encode() if (armed_now and ui_alive and drone_alive and p_ok) else b'PING'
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
                if has_proto and d['arm'] == 0 and cmd_armed:
                    cmd_armed = False
                    cmd_thr = 0
                    active_cid = None
        except Exception:
            if (time.monotonic() - last_drone_ts) > DRONE_TIMEOUT_S:
                with state_lock:
                    latest_state['online'] = False
                    latest_state['vidFps'] = 0.0
                    latest_state['arm'] = 0

        rem = 0.020 - (time.perf_counter() - t0)
        if rem > 0: time.sleep(rem)

GCS_HTML = r"""<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><title>R7i 专业地面站控制台 (UDP 18fps / 50Hz)</title>
<style>
body{margin:0;background:#0b1120;color:#e2e8f0;font-family:system-ui,"Microsoft YaHei",sans-serif;padding:14px}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:12px}
h1{margin:0;font-size:20px;color:#38bdf8} .pill{background:#131c31;border:1px solid #263450;padding:5px 12px;border-radius:8px;font-family:Consolas,monospace;font-size:13px}
.banner{display:none;background:#7f1d1d;border:1px solid #ef4444;color:#fecaca;padding:8px 12px;border-radius:8px;margin-bottom:10px;font-weight:700;font-size:13px}
.main{display:grid;grid-template-columns:490px 1fr 300px;gap:12px}
.card{background:#131c31;border:1px solid #263450;border-radius:12px;padding:12px}
.card h3{margin:0 0 8px;font-size:14px;color:#94a3b8}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.kpi{background:#0b1120;border:1px solid #1e293b;border-radius:8px;padding:8px}
.kpi span{display:block;font-size:11px;color:#94a3b8} .kpi b{font-size:18px;font-family:Consolas,monospace}
button{border:none;border-radius:8px;padding:10px 16px;font-size:14px;font-weight:700;cursor:pointer;margin:4px 4px 4px 0}
.stop{background:#dc2626;color:#fff;width:100%;font-size:16px;padding:12px}
.arm{background:#d97706;color:#fff;width:100%} .arm.on{background:#16a34a} .arm:disabled{background:#475569;cursor:not-allowed}
.mbtn{background:#1e293b;color:#cbd5e1;border:1px solid #334155} .mbtn.on{background:#0284c7;color:#fff;border-color:#38bdf8}
input[type=range]{width:100%;accent-color:#f59e0b;height:28px}
canvas{width:100%;background:#070b14;border-radius:8px;border:1px solid #263450;display:block}
</style></head><body>
<div class="top">
  <h1>R7i 专业地面站控制台（纯 UDP 18fps 图传 + 50Hz 低延迟遥控）</h1>
  <div class="pill" id="link">连接中...</div>
</div>
<div class="banner" id="alertBanner"></div>
<div class="main">
  <div class="card">
    <h3>实时 FPV 图传（绿框=目标跟踪 | 青箭头=避障转向）</h3>
    <img src="/mjpeg" style="width:100%;border-radius:8px;border:1px solid #263450;background:#070b14">
    <div style="margin-top:8px;font-size:12px;color:#94a3b8">快捷键：<b>W / S</b> 加减油门 · <b>空格 Space</b> 一键急停断桨 · 关页面/断联 0.5s 自动断桨</div>
  </div>
  <div class="card">
    <h3>人工地平仪 & 实时传感器遥测</h3>
    <canvas id="hud" width="320" height="220" style="height:220px;margin-bottom:10px"></canvas>
    <div class="grid">
      <div class="kpi"><span>电池电压 VBAT</span><b id="vb" style="color:#22c55e">-</b></div>
      <div class="kpi"><span>IMU / UDP 延迟</span><b id="imu" style="color:#38bdf8">-</b></div>
      <div class="kpi"><span>Roll / Pitch / Yaw</span><b id="att">-</b></div>
      <div class="kpi"><span>视觉目标 / 避障</span><b id="vis">-</b></div>
    </div>
  </div>
  <div class="card">
    <h3>飞行控制（安全联锁 · 真实机端状态）</h3>
    <button class="stop" onclick="stopAll()">🛑 急停断桨 (Space)</button>
    <button class="arm" id="armBtn" onclick="toggleArm()" disabled>等待飞控上线...</button>
    <div style="margin:12px 0">
      <div style="display:flex;justify-content:space-between;font-size:14px;font-weight:700;color:#f59e0b"><span>油门 Throttle</span><span id="tv">0%</span></div>
      <input id="ts" type="range" min="0" max="100" value="0" oninput="setThr(this.value)">
    </div>
    <h3>视觉飞行模式</h3>
    <div>
      <button class="mbtn on" id="m0" onclick="setMode(0)">悬停</button>
      <button class="mbtn" id="m1" onclick="setMode(1)">避障</button>
      <button class="mbtn" id="m2" onclick="setMode(2)">跟踪</button>
    </div>
  </div>
</div>
<script>
const CID = Math.random().toString(36).slice(2, 10);
let st={arm:0,online:false,protoOk:false,roll:0,pitch:0,yaw:0}, thr=0;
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
    if(!r.ok||!j.ok) showAlert('⚠️ 急停指令未收到飞控显式确认（arm=0,thr=0），请立即物理断电！');
    else showAlert('');
  }catch(e){ showAlert('⚠️ 本地地面站通信异常，请立即物理断电！'); }
}
async function toggleArm(){
  if(st.arm){await stopAll();return;}
  if(!st.online){showAlert('⚠️ 飞控离线，禁止解锁！');return;}
  if(!st.protoOk){showAlert('⚠️ 飞控固件协议过旧（缺少 arm/thr 字段），禁止解锁！');return;}
  if(confirm('确认周围安全、手远离桨叶并解锁电机？')){
    thr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0%';
    try{
      const r=await fetch('/api/arm?on=1&cid='+CID,{method:'POST'});
      const j=await r.json();
      if(!r.ok||!j.ok) showAlert('⚠️ 解锁失败：'+(j.err||'飞控未响应'));
      else showAlert('');
    }catch(e){ showAlert('⚠️ 解锁请求异常'); }
  }
}
function setThr(v){thr=Math.max(0,Math.min(100,+v));document.getElementById('ts').value=thr;document.getElementById('tv').textContent=thr+'%';fetch('/api/thr?v='+Math.round(thr*10)+'&cid='+CID,{method:'POST'});}
function setMode(m){fetch('/api/mode?m='+m,{method:'POST'});for(let i=0;i<3;i++)document.getElementById('m'+i).className='mbtn'+(i===m?' on':'');}
window.addEventListener('keydown',e=>{
  if(e.code==='Space'){e.preventDefault();stopAll();}
  if(e.key==='w'||e.key==='W')setThr(thr+2);
  if(e.key==='s'||e.key==='S')setThr(thr-2);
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
  c.beginPath(); c.moveTo(w/2-35,h/2); c.lineTo(w/2-10,h/2); c.moveTo(w/2+10,h/2); c.lineTo(w/2+35,h/2); c.stroke();
}
async function poll(){
  try{
    const d=await (await fetch('/api/state?cid='+CID)).json(); st=d;
    const linkEl=document.getElementById('link');
    if(!d.online){
      linkEl.textContent='🔴 飞控离线 OFFLINE';
      linkEl.style.borderColor='#ef4444';
    }else{
      linkEl.textContent=`图传 ${d.vidFps} fps | UDP ${d.rttMs} ms | ${d.arm?'已解锁':'已上锁'}`;
      linkEl.style.borderColor='#263450';
    }
    document.getElementById('vb').textContent=(d.vb/1000).toFixed(2)+' V';
    document.getElementById('imu').textContent=d.imuHz+' Hz / '+d.rttMs+' ms';
    document.getElementById('att').textContent=`${d.roll}° / ${d.pitch}° / ${d.yaw}°`;
    document.getElementById('vis').textContent=`(${d.tx},${d.ty}) / ${d.obs}`;
    const ab=document.getElementById('armBtn');
    ab.disabled=(!d.online || !d.protoOk) && !d.arm;
    ab.textContent=!d.online?'飞控离线（禁止解锁）':(!d.protoOk?'旧固件（禁止解锁）':(d.arm?'✅ 机端已解锁（点此上锁）':'解锁电机（二次确认）'));
    ab.className='arm'+(d.arm?' on':'');
    if(!d.arm && thr>0){thr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0%';}
    drawHud();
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
                # ONLY the active controller session can renew last_ui_ts! Passive observers cannot.
                if cmd_armed and active_cid is not None and cid == active_cid:
                    last_ui_ts = time.monotonic()
                snap = dict(latest_state)
            self._send_json(200, snap)
        elif path == '/mjpeg':
            self.send_response(200); self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame'); self.end_headers()
            try:
                while True:
                    with vid_lock: jpg = latest_jpg
                    if jpg:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                    time.sleep(0.05)
            except Exception: pass
        else:
            self.send_response(404); self.end_headers()

    def do_POST(self):
        global cmd_thr, cmd_armed, active_cid, arm_epoch, cmd_seq, last_ui_ts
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
                    # A STOP happened while ARM was in flight! Reject & ensure drone is disarmed.
                    cmd_armed = False
                    cmd_thr = 0
                    active_cid = None
                    preempted = True
                elif ok:
                    cmd_armed = want_arm
                    active_cid = cid if want_arm else None
                    if want_arm:
                        last_ui_ts = time.monotonic()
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
                self._send_json(409, {'ok': 0, 'err': 'preempted_by_stop'})
            elif ok:
                self._send_json(200, {'ok': 1, 'arm': int(want_arm)})
            else:
                self._send_json(504, {'ok': 0, 'err': 'drone_unreachable'})
        elif path == '/api/thr':
            cid = qs.get('cid', [None])[0]
            try:
                v = max(0, min(1000, int(qs.get('v', ['0'])[0])))
                with state_lock:
                    if cmd_armed and active_cid is not None and cid == active_cid:
                        last_ui_ts = time.monotonic()
                        cmd_thr = v
                    else:
                        cmd_thr = 0
                self._send_json(200, {'ok': 1, 'thr': cmd_thr})
            except Exception:
                self._send_json(400, {'ok': 0, 'err': 'bad_thr'})
        elif path == '/api/mode':
            ok = send_http_post(self.path, timeout=1.0)
            if ok: self._send_json(200, {'ok': 1})
            else: self._send_json(504, {'ok': 0, 'err': 'drone_unreachable'})
        else:
            self._send_json(404, {'ok': 0, 'err': 'not_found'})

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer): daemon_threads = True

if __name__ == '__main__':
    threading.Thread(target=udp_vid_loop, daemon=True).start()
    threading.Thread(target=udp_rc_loop, daemon=True).start()
    print(f'R7i Pro GCS running at http://127.0.0.1:{GCS_PORT}/ (drone={DRONE_IP})', flush=True)
    ThreadedHTTPServer(('127.0.0.1', GCS_PORT), Handler).serve_forever()
