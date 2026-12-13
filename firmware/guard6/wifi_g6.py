"""Read-only antenna bench. No scan, association change, or flight controls."""
import ctypes as c
from ctypes import wintypes as w
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import datetime, json, secrets, socket, threading, time
from radio_g6 import HOST,SSID,BSSID,PACKET,Network
from build_g6 import keys

ROOT=Path(__file__).resolve().parent
LOCAL='127.0.0.1:8792'

def rssi(net):
    size,ptr=w.DWORD(),c.c_void_p()
    if net.api.WlanQueryInterface(net.handle,net.guid,0x10000102,None,c.byref(size),c.byref(ptr),None):
        return None
    try:
        if size.value!=4:return None
        value=c.cast(ptr,c.POINTER(w.LONG)).contents.value
        return value if -125<=value<0 else None
    finally:net.api.WlanFreeMemory(ptr)

class Antenna:
    def __init__(self):
        self.net=Network()
        self.key=keys()[0].encode()
        self.buf=deque(maxlen=252)
        self.lock=threading.Lock()
        self.until=0
    def sample(self):
        row=dict(t=round(time.time()*1000),q=None,db=None,ms=None,status='offline')
        try:
            st=self.net.status()
            if st['ssid']!=SSID or st['bssid']!=BSSID or not st['secure']:
                row['status']='other'
                return row
            row.update(q=st['signal'],db=rssi(self.net),status='route')
            ip=self.net.verify()
            nonce=secrets.randbits(32) or 1
            msg=PACKET.pack(b'G6Q0',self.key,nonce,*([0]*8))
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
                sock.bind((ip,0))
                sock.connect((HOST,4210))
                sock.settimeout(.20)
                row['status']='timeout'
                start=time.perf_counter()
                sock.send(msg)
                raw=sock.recv(1400)
                delta=(time.perf_counter()-start)*1000
                s=json.loads(raw[4:])
                if raw[:4]!=msg[36:40] or s.get('guard')!=6 or not s.get('boot'):
                    return row
                row.update(status='ok',ms=round(delta,1),arm=s['arm'],quiet=s['quiet'],
                           tlm=s['tlm'],boot=s['boot'],tick=s['tick'],vb=s['vb'],block=s['block'])
        except (OSError,ValueError,KeyError,TypeError):
            pass
        return row
    def collect(self):
        folder=ROOT/'logs'/'wifi'
        folder.mkdir(exist_ok=True,parents=True)
        name=datetime.datetime.now().strftime('antenna-%Y%m%d-%H%M%S.jsonl')
        with (folder/name).open('a',encoding='utf8',buffering=1) as out:
            while True:
                now=time.monotonic()
                if self.until<now:
                    time.sleep(.15)
                    continue
                s=self.sample()
                with self.lock:self.buf.append(s)
                out.write(json.dumps(s,ensure_ascii=False)+'\n')
                time.sleep(max(.01,(1 if s.get('arm') else .25)-(time.monotonic()-now)))

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.headers.get('Host')!=LOCAL or self.headers.get('Sec-Fetch-Site') not in (None,'none','same-origin'):
            return self.send_error(403)
        if self.path in ('/','/wifi'):
            data=(ROOT/'wifi.html').read_bytes()
            mime='text/html'
        elif self.path=='/baseline':
            base=ROOT/'evidence/antenna-A.json'
            data=base.read_bytes() if base.exists() else b'[]'
            mime='application/json'
        elif self.path=='/samples':
            app=self.server.app
            app.until=time.monotonic()+3
            with app.lock:data=json.dumps(list(app.buf),ensure_ascii=False).encode()
            mime='application/json'
        else:return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type',mime+'; charset=utf-8')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Content-Security-Policy',"default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        self.end_headers()
        try:self.wfile.write(data)
        except OSError:pass
    def log_message(self,*args):pass

if __name__=='__main__':
    srv=ThreadingHTTPServer(('127.0.0.1',8792),Handler)
    srv.app=Antenna()
    threading.Thread(target=srv.app.collect,daemon=True).start()
    print('Read-only antenna monitor http://'+LOCAL+'/',flush=True)
    srv.serve_forever()
