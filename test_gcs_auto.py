"""Automated backend regression for gcs_server.py (mocked drone, zero real-drone impact)."""
import json, socket, threading, time, urllib.request, urllib.error, http.server
import gcs_server

# Mock drone state
mock = {
    'arm': 0, 'thr': 0, 'roll_mr': 0, 'pitch_mr': 0, 'yaw_mr': 0, 'alt_cm': 45, 'hover': 0,
    'seq': 0, 'stale_packets_left': 0, 'drop_udp': False,
    'stop_count': 0, 'thr_packets': 0
}

class MockDroneHTTP(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def do_GET(self):
        if self.path.startswith('/api/state'):
            b = json.dumps({'altEst': 12, 'px': 0.0, 'py': 0.0, 'flowHz': 100.0, 'tofHz': 50.0,
                            'visConf': 95.0, 'apCh': 3, 'txPwr': 56, 'imu': 1, 'camOk': 1,
                            'flowOk': 1, 'tofOk': 1, 'visMode': 0, 'execUs': 750}).encode()
            self.send_response(200); self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
        else:
            self.send_response(404); self.end_headers()
    def do_POST(self):
        if self.path.startswith('/api/arm'):
            want = 'on=1' in self.path
            mock['arm'] = 1 if want else 0
            mock['thr'] = 0
            mock['seq'] += 1
            if want:
                # Inject 3 stale arm=0 UDP packets to simulate in-flight pre-arm race!
                mock['stale_packets_left'] = 3
            b = b'{"ok":1}'
            self.send_response(200); self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
        elif self.path.startswith('/api/stop'):
            mock['arm'] = 0; mock['thr'] = 0; mock['hover'] = 0; mock['stop_count'] += 1; mock['seq'] += 1
            b = b'{"ok":1}'
            self.send_response(200); self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)
        else:
            self.send_response(200); self.end_headers(); self.wfile.write(b'{"ok":1}')

def mock_udp_loop(udp_sock):
    while True:
        try:
            data, addr = udp_sock.recvfrom(512)
        except Exception:
            continue
        if mock['drop_udp']:
            continue
        txt = data.decode(errors='ignore')
        if txt.startswith('STOP'):
            mock['arm'] = 0; mock['thr'] = 0; mock['hover'] = 0; mock['stop_count'] += 1; mock['seq'] += 1
        elif txt.startswith('THR='):
            mock['thr_packets'] += 1
            parts = txt[4:].split(',')
            mock['thr'] = int(parts[0]) if mock['arm'] else 0
            if len(parts) >= 4 and mock['arm']:
                mock['roll_mr'] = int(parts[1]); mock['pitch_mr'] = int(parts[2]); mock['hover'] = int(parts[3])
            if len(parts) >= 6 and mock['arm']:
                mock['yaw_mr'] = int(parts[4]); mock['alt_cm'] = int(parts[5])
        rep_arm = mock['arm']
        if mock['stale_packets_left'] > 0:
            mock['stale_packets_left'] -= 1
            rep_arm = 0  # Simulate stale pre-arm UDP response!
        resp = json.dumps({
            'imuHz': 895.0, 'exMax': 900, 'roll': 0.1, 'pitch': -0.1, 'yaw': 0.0,
            'vb': 3800, 'obs': 0.0, 'tx': 0.0, 'ty': 0.0,
            'arm': rep_arm, 'thr': mock['thr'], 'seq': mock['seq']
        }).encode()
        udp_sock.sendto(resp, addr)

def main():
    # Start mock HTTP drone on ephemeral port and mock UDP on 14551? No, monkeypatch port in gcs_server!
    http_srv = http.server.ThreadingHTTPServer(('127.0.0.1', 0), MockDroneHTTP)
    mock_http_port = http_srv.server_address[1]
    threading.Thread(target=http_srv.serve_forever, daemon=True).start()

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.bind(('127.0.0.1', 0))
    mock_udp_port = udp_sock.getsockname()[1]
    threading.Thread(target=mock_udp_loop, args=(udp_sock,), daemon=True).start()

    # Patch gcs_server to talk to mock drone
    gcs_server.DRONE_IP = f'127.0.0.1:{mock_http_port}'
    orig_send_udp = gcs_server.send_udp_stop_burst
    def patched_udp_stop(seq=0, n=3):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(0.25)
        confirmed = False
        payload = f'STOP={seq}'.encode() if seq > 0 else b'STOP'
        for _ in range(n):
            try:
                s.sendto(payload, ('127.0.0.1', mock_udp_port))
                d = json.loads(s.recvfrom(512)[0].decode())
                if d.get('arm') == 0 and d.get('thr') == 0: confirmed = True
            except Exception: pass
        s.close(); return confirmed
    gcs_server.send_udp_stop_burst = patched_udp_stop

    # Run a local patched udp_rc_loop using mock_udp_port
    def patched_rc_loop():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(0.1)
        while True:
            t0 = time.perf_counter(); now_m = time.monotonic()
            ui_alive = (gcs_server.last_ui_ts > 0.0) and ((now_m - gcs_server.last_ui_ts) <= gcs_server.UI_TIMEOUT_S)
            drone_alive = (gcs_server.last_drone_ts > 0.0) and ((now_m - gcs_server.last_drone_ts) <= gcs_server.DRONE_TIMEOUT_S)
            if gcs_server.cmd_armed and not drone_alive:
                gcs_server.trigger_failsafe_stop('TELEMETRY_LOST')
            elif gcs_server.cmd_armed and not ui_alive:
                gcs_server.trigger_failsafe_stop('UI_HEARTBEAT_LOST')
            try:
                with gcs_server.state_lock:
                    armed_now, thr_now = gcs_server.cmd_armed, gcs_server.cmd_thr
                    r_now, p_now, y_now, a_now, h_now, p_ok = (
                        gcs_server.cmd_roll_mr, gcs_server.cmd_pitch_mr, gcs_server.cmd_yaw_mr,
                        gcs_server.cmd_alt_cm, gcs_server.cmd_hover, gcs_server.proto_ok
                    )
                msg = (f'THR={thr_now},{r_now},{p_now},{h_now},{y_now},{a_now}'.encode()
                       if (r_now or p_now or h_now or y_now or a_now != 45) else f'THR={thr_now}'.encode()) if (armed_now and ui_alive and drone_alive and p_ok) else b'PING'
                s.sendto(msg, ('127.0.0.1', mock_udp_port))
                d = json.loads(s.recvfrom(512)[0].decode())
                has_proto = ('arm' in d) and ('thr' in d)
                gcs_server.last_drone_ts = time.monotonic()
                with gcs_server.state_lock:
                    gcs_server.proto_ok = has_proto
                    gcs_server.latest_state.update(d); gcs_server.latest_state['online'] = True; gcs_server.latest_state['protoOk'] = has_proto
                    if has_proto and d['arm'] == 0 and gcs_server.cmd_armed and (time.monotonic() - gcs_server.arm_set_ts) > 0.35:
                        gcs_server.cmd_armed = False; gcs_server.cmd_thr = 0; gcs_server.cmd_hover = 0; gcs_server.active_cid = None
            except Exception:
                if (time.monotonic() - gcs_server.last_drone_ts) > gcs_server.DRONE_TIMEOUT_S:
                    with gcs_server.state_lock: gcs_server.latest_state['online'] = False; gcs_server.latest_state['arm'] = 0
            rem = 0.02 - (time.perf_counter() - t0)
            if rem > 0: time.sleep(rem)

    threading.Thread(target=patched_rc_loop, daemon=True).start()
    gcs_srv = gcs_server.ThreadedHTTPServer(('127.0.0.1', 0), gcs_server.Handler)
    gcs_port = gcs_srv.server_address[1]
    threading.Thread(target=gcs_srv.serve_forever, daemon=True).start()
    base = f'http://127.0.0.1:{gcs_port}'

    def get(p): return json.loads(urllib.request.urlopen(base + p, timeout=2).read().decode())
    def post(p):
        req = urllib.request.Request(base + p, data=b'', method='POST')
        with urllib.request.urlopen(req, timeout=2) as r: return r.status, json.loads(r.read().decode())

    time.sleep(0.2)
    # 1. Default safe state + arm=0 motion block + HTML WASD/QE/Arrows/Enter check
    html = urllib.request.urlopen(base + '/', timeout=2).read().decode('utf-8')
    assert 'ENTER_HOLD_MS = 800' in html and 'confirm(' not in html and 'if(!st.arm) return;' in html and 'ArrowUp' in html
    s0 = get('/api/state?cid=c1')
    assert s0['online'] and s0['protoOk'] and s0['arm'] == 0 and s0['thr'] == 0
    _, j_blk = post('/api/thr?v=0&r=60&p=60&y=400&a=65&h=1&cid=c1')
    assert j_blk['r'] == 0 and j_blk['p'] == 0 and j_blk['y'] == 0 and j_blk['h'] == 0 and mock['hover'] == 0
    print('[PASS 1] Default arm=0/thr=0, motion blocked while disarmed, Enter+WASD/QE/Arrows HTML verified')

    # 2. Arm + survive 3 stale UDP arm=0 packets (0.35s grace window) + sustain 1.2s with UI heartbeat
    code, j = post('/api/arm?on=1&cid=c1')
    assert code == 200 and j['ok'] == 1 and j['arm'] == 1
    for _ in range(15):
        time.sleep(0.08)
        st = get('/api/state?cid=c1')
    assert st['arm'] == 1 and gcs_server.cmd_armed is True and mock['thr_packets'] > 10
    print(f"[PASS 2] Arm survived 3 stale arm=0 UDP packets & sustained 1.2s (thr_packets={mock['thr_packets']})")

    # 3. One-key hover (thr=0, hover=1) + WASD/QE/Arrows + key-release neutral return
    code, j = post('/api/thr?v=0&r=60&p=-60&y=400&a=65&h=1&cid=c1')
    time.sleep(0.1)
    assert code == 200 and mock['thr'] == 0 and mock['hover'] == 1 and mock['roll_mr'] == 60 and mock['pitch_mr'] == -60 and mock['yaw_mr'] == 400 and mock['alt_cm'] == 65
    post('/api/thr?v=0&r=0&p=0&y=0&a=65&h=1&cid=c1')
    time.sleep(0.1)
    assert mock['roll_mr'] == 0 and mock['pitch_mr'] == 0 and mock['yaw_mr'] == 0 and mock['hover'] == 1
    print('[PASS 3] One-key hover (zero manual throttle) + WASD/QE/Arrows + key-release neutral return verified')

    # 4. Space E-stop idempotency
    code1, j1 = post('/api/stop')
    code2, j2 = post('/api/stop')
    assert code1 == 200 and j1['confirmed'] == 1 and code2 == 200 and j2['confirmed'] == 1 and mock['arm'] == 0 and mock['thr'] == 0
    print('[PASS 4] Space STOP idempotent, explicit arm=0 & thr=0 confirmed')

    # 5. Unload failsafe (passive observer ignored, active controller triggers stop)
    post('/api/arm?on=1&cid=c1')
    time.sleep(0.1)
    _, jp = post('/api/stop?unload=1&cid=other')
    assert jp.get('ignored') == 'passive_observer_unload' and mock['arm'] == 1
    _, ja = post('/api/stop?unload=1&cid=c1')
    assert ja.get('confirmed') == 1 and mock['arm'] == 0
    print('[PASS 5] Passive unload ignored; active controller unload triggers STOP')

    # 6. UI heartbeat loss (0.5s) auto-disarm
    post('/api/arm?on=1&cid=c1')
    time.sleep(0.75)
    assert gcs_server.cmd_armed is False and mock['arm'] == 0
    print('[PASS 6] UI heartbeat loss (>0.5s) auto-disarms')

    print('ALL 6 AUTOMATED BACKEND TESTS PASSED!')

if __name__ == '__main__':
    main()
