import socket, threading, time, json, urllib.request
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
import numpy as np, cv2

DRONE_IP = '192.168.4.1'
latest_state = {'imuHz': 0, 'exMax': 0, 'roll': 0, 'pitch': 0, 'yaw': 0, 'vb': 0, 'obs': 0, 'tx': 0, 'ty': 0, 'arm': 0, 'thr': 0, 'vidFps': 0.0, 'rttMs': 0.0, 'mode': 0}
latest_jpg = b''
vid_lock = threading.Lock()
cmd_thr = 0
cmd_armed = False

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
                # Overlay green target crosshair & cyan obstacle arrow
                cx = int(240 + latest_state['tx'] * 240)
                cy = int(165 + latest_state['ty'] * 165)
                cv2.line(bgr, (cx-18, cy), (cx+18, cy), (34, 197, 94), 2)
                cv2.line(bgr, (cx, cy-18), (cx, cy+18), (34, 197, 94), 2)
                cv2.circle(bgr, (cx, cy), 12, (34, 197, 94), 2)
                ax1 = int(240 + latest_state['obs'] * 140)
                cv2.arrowedLine(bgr, (240, 300), (ax1, 300), (248, 189, 56), 3, tipLength=0.25)
                ok, enc = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    with vid_lock: latest_jpg = enc.tobytes()
                f_cnt += 1
                if now - t_fps >= 1.0:
                    latest_state['vidFps'] = round(f_cnt / (now - t_fps), 1)
                    f_cnt = 0; t_fps = now
        except Exception:
            pass

def udp_rc_loop():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(0.1)
    while True:
        t0 = time.perf_counter()
        try:
            msg = f'THR={cmd_thr}'.encode() if cmd_armed else b'PING'
            s.sendto(msg, (DRONE_IP, 14551))
            data, _ = s.recvfrom(512)
            latest_state['rttMs'] = round((time.perf_counter() - t0) * 1000.0, 1)
            d = json.loads(data.decode())
            latest_state.update(d)
            latest_state['arm'] = 1 if cmd_armed else 0
            latest_state['thr'] = cmd_thr
        except Exception:
            pass
        rem = 0.025 - (time.perf_counter() - t0)
        if rem > 0: time.sleep(rem)

GCS_HTML = r"""<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8"><title>R7i 专业地面站控制台 (UDP 18fps / 50Hz)</title>
<style>
body{margin:0;background:#0b1120;color:#e2e8f0;font-family:system-ui,"Microsoft YaHei",sans-serif;padding:14px}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:12px}
h1{margin:0;font-size:20px;color:#38bdf8} .pill{background:#131c31;border:1px solid #263450;padding:5px 12px;border-radius:8px;font-family:Consolas,monospace;font-size:13px}
.main{display:grid;grid-template-columns:490px 1fr 300px;gap:12px}
.card{background:#131c31;border:1px solid #263450;border-radius:12px;padding:12px}
.card h3{margin:0 0 8px;font-size:14px;color:#94a3b8}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.kpi{background:#0b1120;border:1px solid #1e293b;border-radius:8px;padding:8px}
.kpi span{display:block;font-size:11px;color:#94a3b8} .kpi b{font-size:18px;font-family:Consolas,monospace}
button{border:none;border-radius:8px;padding:10px 16px;font-size:14px;font-weight:700;cursor:pointer;margin:4px 4px 4px 0}
.stop{background:#dc2626;color:#fff;width:100%;font-size:16px;padding:12px}
.arm{background:#d97706;color:#fff;width:100%} .arm.on{background:#16a34a}
.mbtn{background:#1e293b;color:#cbd5e1;border:1px solid #334155} .mbtn.on{background:#0284c7;color:#fff;border-color:#38bdf8}
input[type=range]{width:100%;accent-color:#f59e0b;height:28px}
canvas{width:100%;background:#070b14;border-radius:8px;border:1px solid #263450;display:block}
</style></head><body>
<div class="top">
  <h1>R7i 专业地面站控制台（纯 UDP 18fps 图传 + 50Hz 低延迟遥控）</h1>
  <div class="pill" id="link">连接中...</div>
</div>
<div class="main">
  <div class="card">
    <h3>实时 FPV 图传（绿框=目标跟踪 | 青箭头=避障转向）</h3>
    <img src="/mjpeg" style="width:100%;border-radius:8px;border:1px solid #263450;background:#070b14">
    <div style="margin-top:8px;font-size:12px;color:#94a3b8">快捷键：<b>W / S</b> 加减油门 · <b>空格 Space</b> 一键急停断桨</div>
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
    <h3>飞行控制（安全联锁）</h3>
    <button class="stop" onclick="stopAll()">🛑 急停断桨 (Space)</button>
    <button class="arm" id="armBtn" onclick="toggleArm()">解锁电机（二次确认）</button>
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
let st={arm:0,roll:0,pitch:0,yaw:0}, thr=0;
function stopAll(){thr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0%';fetch('/api/stop',{method:'POST'});}
function toggleArm(){if(st.arm){stopAll();return;}if(confirm('确认周围安全、手远离桨叶并解锁电机？')){thr=0;document.getElementById('ts').value=0;document.getElementById('tv').textContent='0%';fetch('/api/arm?on=1',{method:'POST'});}}
function setThr(v){thr=Math.max(0,Math.min(100,+v));document.getElementById('ts').value=thr;document.getElementById('tv').textContent=thr+'%';fetch('/api/thr?v='+Math.round(thr*10),{method:'POST'});}
function setMode(m){fetch('/api/mode?m='+m,{method:'POST'});for(let i=0;i<3;i++)document.getElementById('m'+i).className='mbtn'+(i===m?' on':'');}
window.addEventListener('keydown',e=>{
  if(e.code==='Space'){e.preventDefault();stopAll();}
  if(e.key==='w'||e.key==='W')setThr(thr+2);
  if(e.key==='s'||e.key==='S')setThr(thr-2);
});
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
    const d=await (await fetch('/api/state')).json(); st=d;
    document.getElementById('link').textContent=`图传 ${d.vidFps} fps | UDP ${d.rttMs} ms | ${d.arm?'已解锁':'已上锁'}`;
    document.getElementById('vb').textContent=(d.vb/1000).toFixed(2)+' V';
    document.getElementById('imu').textContent=d.imuHz+' Hz / '+d.rttMs+' ms';
    document.getElementById('att').textContent=`${d.roll}° / ${d.pitch}° / ${d.yaw}°`;
    document.getElementById('vis').textContent=`(${d.tx},${d.ty}) / ${d.obs}`;
    const ab=document.getElementById('armBtn'); ab.textContent=d.arm?'✅ 已解锁（点此上锁）':'解锁电机（二次确认）'; ab.className='arm'+(d.arm?' on':'');
    drawHud();
  }catch(e){}
}
setInterval(poll,80); poll();
</script></body></html>"""

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args): pass
    def do_GET(self):
        if self.path == '/':
            b = GCS_HTML.encode('utf-8')
            self.send_response(200); self.send_header('Content-Type', 'text/html; charset=utf-8'); self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
        elif self.path == '/api/state':
            b = json.dumps(latest_state).encode('utf-8')
            self.send_response(200); self.send_header('Content-Type', 'application/json'); self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
        elif self.path == '/mjpeg':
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
        global cmd_thr, cmd_armed
        if self.path.startswith('/api/stop'):
            cmd_armed = False; cmd_thr = 0
            try: urllib.request.urlopen(urllib.request.Request(f'http://{DRONE_IP}/api/stop', data=b'', method='POST'), timeout=1)
            except Exception: pass
        elif self.path.startswith('/api/arm'):
            cmd_thr = 0; cmd_armed = ('on=1' in self.path)
            try: urllib.request.urlopen(urllib.request.Request(f'http://{DRONE_IP}/api/arm?on=' + ('1' if cmd_armed else '0'), data=b'', method='POST'), timeout=1)
            except Exception: pass
        elif self.path.startswith('/api/thr'):
            try: cmd_thr = int(self.path.split('v=')[1])
            except Exception: pass
        elif self.path.startswith('/api/mode'):
            try: urllib.request.urlopen(urllib.request.Request(f'http://{DRONE_IP}{self.path}', data=b'', method='POST'), timeout=1)
            except Exception: pass
        self.send_response(200); self.send_header('Content-Type', 'application/json'); self.end_headers(); self.wfile.write(b'{"ok":1}')

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer): daemon_threads = True

if __name__ == '__main__':
    threading.Thread(target=udp_vid_loop, daemon=True).start()
    threading.Thread(target=udp_rc_loop, daemon=True).start()
    print('R7i Pro GCS running at http://127.0.0.1:8090/')
    ThreadedHTTPServer(('127.0.0.1', 8090), Handler).serve_forever()
