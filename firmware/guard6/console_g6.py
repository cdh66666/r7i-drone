"""Local pilot console. The aircraft key and the Wi-Fi password never enter HTML."""
import datetime, json, time, threading, secrets, struct, http.client, math
from collections import deque
from pathlib import Path
from http.server import ThreadingHTTPServer,BaseHTTPRequestHandler
from urllib.parse import parse_qsl
from radio_g6 import Radio
from review_bb import review

ROOT=Path(__file__).resolve().parent
HOST='127.0.0.1:8791'
FIELDS={'arm':{'on','tick','challenge'},'stick':{'lease','seq','tick','thr','r','p','y'},
        'stop':set(),'zero':set(),'quiet':set(),'wake':set()}
def stopped(s):
    return bool(s and not any((s['arm'],s['mode'],s['thr'],s['sp'],*s['d'],*s['rpm'])))

class Console:
    def __init__(self,radio,session):
        self.radio=radio
        self.path=session
        self.path.mkdir(exist_ok=True,parents=True)
        self.log=(session/'telemetry.jsonl').open('a',encoding='utf8',buffering=1)
        self.nonce=secrets.token_hex(24)
        self.lock=threading.RLock()
        self.wire=threading.Lock()
        self.last=None
        self.count=0
        self.params={}
        self.job=None
        self.next_save=0
        self.saved=None
        self.bb='等待测试'
        self.last_request=0
        self.last_state=0
        self.generation=0
        self.lease=0
        self.ready_since=0
        self.history=deque(maxlen=60)
        self.cooldown=0
        self.esc_seen=[None]*4
    def event(self,**fields):
        with self.lock:
            self.log.write(json.dumps(dict(t=time.time(),**fields),ensure_ascii=False)+'\n')
    def snapshot(self):
        with self.lock:
            return dict(s=self.last if time.monotonic()-self.last_state<1.25 else None,
                        n=self.count,params=self.params,bb=self.bb,session=self.path.name)
    def ingest(self,s,elapsed):
        if (s.get('guard')!=6 or not s.get('boot') or len(s['rpm'])!=4 or len(s['d'])!=4 or
            len(s['tlm'])!=4 or not all(type(v) is int and 0<=v<2**32 for v in s['tlm']) or
            not all(math.isfinite(s[k]) for k in ('roll','pitch','gy','hz','vb'))):raise ValueError('telemetry')
        now=time.monotonic()
        with self.lock:
            if not self.last or s['boot']!=self.last['boot']:
                self.lease=0
                self.history.clear()
                self.job=None
                self.params={}
                self.bb='等待测试'
            elif not 0<(s['tick']-self.last['tick'])%2**32<2**31:raise ValueError('old telemetry')
            if now-self.last_state>.75:self.history.clear()
            # A zero RPM placeholder is not a measurement. Require a counter
            # advance on this boot, after wake, and after any gap in the link.
            prev=self.last
            if (not prev or prev['boot']!=s['boot'] or now-self.last_state>.75 or
                prev.get('quiet') or s.get('quiet') or prev.get('waking') or s.get('waking')):
                self.esc_seen=[None]*4
            else:
                for i,(a,b) in enumerate(zip(prev['tlm'],s['tlm'])):
                    delta=(b-a)%2**32
                    if 0<delta<2**31:self.esc_seen[i]=s['tick']
                    elif delta:self.esc_seen[i]=None
            valid=[v is not None and (s['tick']-v)%2**32<250 for v in self.esc_seen]
            self.history.append(elapsed)
            if elapsed>.19:self.cooldown=now+4
            if not s['arm']:self.lease=0
            index=(s['boot'],s['bb'])
            if s['arm']:self.bb='记录中'
            elif s['bb'] and s['frames'] and self.saved!=index and not self.job:
                self.job=(*index,s['frames'])
                self.next_save=now+.4
                self.bb='等待停转后保存'
            self.count+=1
            self.last_state=now
            self.params['yp']=s['yp']
            s=dict(s,paired=1,esc_valid=valid,saving=int(bool(self.job)),saved=int(index==self.saved),
                   radio_ms=round(elapsed*1000,1))
            if not s['arm'] and not s['block'] and self.cooldown>now:s['block']='通信波动，等待恢复'
            self.last=dict(t=time.time(),**s)
            self.event(**{k:v for k,v in s.items() if k!='challenge'})
            return s
    def send_stop(self):
        with self.lock:
            self.generation+=1
            self.lease=0
            self.cooldown=time.monotonic()+1
            self.esc_seen=[None]*4
            if self.last:
                self.last=dict(self.last,esc_valid=[False]*4)
            self.event(event='stop_requested')
        return self.radio.stop()
    def reset_link(self):
        with self.lock:
            self.history.clear()
            self.cooldown=time.monotonic()+4
    def interact(self,op,body=None,background=False):
        if op=='stop':return self.send_stop()
        if not background:self.last_request=time.monotonic()
        epoch=self.generation
        if not self.wire.acquire(timeout=.045 if op=='stick' else .18):raise TimeoutError('busy')
        try:
            start=time.monotonic()
            if op=='state':
                # A second browser tab never competes with the owner's stick stream.
                if self.lease and self.last and self.last['arm'] and start-self.last_state<.12:
                    return self.last
                return self.ingest(self.radio.query(),time.monotonic()-start)
            if epoch!=self.generation: raise ValueError('expired')
            s=self.last
            if not s or start-self.last_state>.38:raise ValueError('stale')
            if op=='stick':
                if not self.lease or int(body['lease'])!=self.lease:raise ValueError('no lease')
                ack=self.radio.query(body,s['boot'])
                if (epoch!=self.generation or ack['boot']!=s['boot'] or not ack['arm'] or
                    ack['ack']!=int(body['seq']) or ack['thr']!=int(body['thr'])):raise ValueError('ack')
                return self.ingest(ack,time.monotonic()-start)
            if not stopped(s) or s['cal'] or self.lease or self.job:raise ValueError('busy')
            if op in ('zero','quiet','wake'):
                if op=='wake' and not s.get('quiet'):raise ValueError('already awake')
                if op!='wake' and (s.get('quiet') or s.get('waking') or not all(s['esc_valid'])):raise ValueError('RPM pending')
                self.history.clear()
                return self.radio.http(op,{},.31)
            if op!='arm' or body['on']!='1' or int(body['challenge'])!=s['challenge']:raise ValueError('challenge')
            if (s['block'] or not all(s['esc_valid']) or not s['imu'] or not s['still'] or s['yp']<=0 or self.cooldown>start
                or len(self.history)<6 or max(list(self.history)[-6:])>.145):
                return dict(ok=0,why='等待静置与通信稳定')
            res=self.radio.http('arm',body,.235)
            with self.lock:
                if epoch!=self.generation:raise ValueError('cancelled')
                if res.get('ok') and res.get('lease'):
                    self.lease=res['lease']
                    self.last_state=time.monotonic()
                    self.event(event='armed',boot=s['boot'])
            return res
        except Exception:
            self.reset_link()
            if op in ('arm','stick') and (op=='arm' or self.lease):
                try:self.send_stop()
                except Exception:pass
            raise
        finally:self.wire.release()
    def save(self,job):
        boot,seq,n=job
        raw=self.radio.http('bb',timeout=8)
        report=review(raw)
        if (report['seq'],report['frames'])!=(seq,n):raise ValueError('blackbox mismatch')
        with self.lock:
            if self.job!=job:raise ValueError('reboot')
            stem=self.path/f'{boot}-{seq}'
            stem.with_suffix('.part').write_bytes(raw)
            stem.with_suffix('.part').replace(stem.with_suffix('.csv'))
            stem.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),'utf8')
            self.bb=f'{stem.name}.csv · {n} 帧'
            self.saved=(boot,seq)
            self.job=None
            self.event(event='saved',file=stem.name,frames=n)
    def collect(self):
        while True:
            now=time.monotonic()
            try:
                if now-max(self.last_request,self.last_state)>.28:
                    self.interact('state',background=True)
                s=self.last
                if self.job and stopped(s) and now>=self.next_save and now-self.last_state<.8:
                    try:self.save(self.job)
                    except Exception as e:
                        self.next_save=time.monotonic()+2
                        self.bb='黑匣子保存失败，正在重试'
                        self.event(error=type(e).__name__,source='blackbox')
                elif s and not self.params.get('rp') and not self.job and stopped(s) and now-self.last_state<.6:
                    self.params=self.radio.http('params')
                    self.event(params=self.params)
                time.sleep(.075)
            except Exception as e:
                self.event(error=type(e).__name__,source='background')
                time.sleep(.8)

class Handler(BaseHTTPRequestHandler):
    protocol_version='HTTP/1.1'
    def respond(self,obj,status=200):
        is_html=isinstance(obj,bytes)
        raw=obj if is_html else json.dumps(obj,ensure_ascii=False,allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type',('text/html' if is_html else 'application/json')+'; charset=utf-8')
        self.send_header('Content-Length',str(len(raw)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        self.end_headers()
        self.wfile.write(raw)
    def dispatch(self):
        app=self.server.app
        if self.headers.get('Host')!=HOST or self.headers.get('Sec-Fetch-Site') not in (None,'none','same-origin'):
            self.close_connection=True
            return self.respond({},403)
        if self.command=='GET':
            if self.path=='/':return self.respond((ROOT/'live.html').read_bytes())
            if self.path=='/pilot':
                return self.respond((ROOT/'plan1/pilot.html').read_bytes().replace(b'__LOCAL_NONCE__',app.nonce.encode()))
            if self.path=='/live':return self.respond(app.snapshot())
            if self.path=='/favicon.ico':return self.respond(b'',204)
        op=self.path.removeprefix('/api/')
        if (not self.path.startswith('/api/') or not secrets.compare_digest(self.headers.get('X-Console',''),app.nonce) or
            self.headers.get('Transfer-Encoding') or self.command=='POST' and self.headers.get('Origin')!='http://'+HOST):
            self.close_connection=True
            return self.respond({},403)
        body=None
        if self.command=='POST' and op in FIELDS:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<=size<=300:raise ValueError('size')
            pairs=parse_qsl(self.rfile.read(size).decode('ascii'),strict_parsing=True,max_num_fields=8)
            body=dict(pairs)
            if len(pairs)!=len(body) or set(body)!=FIELDS[op]:raise ValueError('fields')
            for k,v in pairs:
                if not v.isascii() or len(v)>10 or not (v.isdigit() or k in ('r','p','y') and v=='-1'):
                    raise ValueError('input')
        elif self.command!='GET' or op!='state':return self.respond({},404)
        self.respond(app.interact(op,body))
    def do_GET(self):
        try:self.dispatch()
        except (ConnectionAbortedError,BrokenPipeError,ConnectionResetError):self.close_connection=True
        except Exception as e:
            self.close_connection=True
            self.server.app.event(error=type(e).__name__,source=self.path.split('?')[0][:32])
            try:self.respond(dict(ok=0),503)
            except OSError:pass
    do_POST=do_GET
    def log_message(self,*args):pass

def serve(app):
    srv=ThreadingHTTPServer(('127.0.0.1',8791),Handler)
    srv.app=app
    threading.Thread(target=app.collect,daemon=True).start()
    srv.serve_forever()

if __name__=='__main__':
    serve(Console(Radio(),ROOT/'logs'/datetime.datetime.now().strftime('g6-%Y%m%d-%H%M%S')))
