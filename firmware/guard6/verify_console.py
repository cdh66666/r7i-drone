"""Browser and real proxy, isolated from all hardware by a fake radio and a loopback-only router."""
import http.client,json,threading,time,tempfile,hashlib
from urllib.parse import urlsplit
from pathlib import Path
from playwright.sync_api import sync_playwright
from console_g6 import ROOT,HOST,Handler,Console,ThreadingHTTPServer

DEST=ROOT/'logs/g6-validation'
DEST.mkdir(parents=True,exist_ok=True)
class FakeRadio:
    def __init__(self):
        self.s=dict(vb=3801,arm=0,mode=0,sp=0,thr=0,roll=.2,pitch=-.2,gy=.1,hz=500,boot=991,guard=6,ack=0,
                    zeroAt=3103,still=1,imu=1,block='',yp=.8,tick=1000,challenge=7111,rpm=[0]*4,d=[0]*4,tlm=[0]*4,
                    frames=0,bb=0,sat=0,cal=0,fn=1,fx=0,fy=0,fq=62,tof=90,f=0,quiet=0,waking=0)
        self.calls=[]
        self.bad=''
        self.missing=set()
    def query(self,cmd=None,boot=0):
        self.s['tick']+=50
        if not self.s['quiet'] and not self.s['waking']:
            self.s['tlm']=[(v+(i not in self.missing)*6)%2**32 for i,v in enumerate(self.s['tlm'])]
        if cmd is not None:
            self.calls.append(('stick',cmd))
            if self.bad=='timeout':raise TimeoutError()
            self.s.update(thr=int(cmd['thr']),ack=int(cmd['seq'])-int(self.bad=='ack'))
            if self.bad=='reboot':self.s['boot']+=1
        return self.s.copy()
    def http(self,name,data=None,timeout=None):
        self.calls.append((name,data))
        if name=='arm':
            self.s.update(mode=1,arm=1,ack=0,tick=self.s['tick']+1)
            return dict(ok=1,lease=345,tick=self.s['tick'])
        if name=='zero':self.s.update(cal=1,imu=0,still=0);return {'ok':1}
        if name=='quiet':self.s.update(quiet=1,block='静默');return {'ok':1}
        if name=='wake':self.s.update(quiet=0,waking=1,block='唤醒');return {'ok':1}
        if name=='params':return {'yp':.8,'rp':.5}
        if name=='bb':return (DEST/'simulated-only.csv').read_bytes()
        raise ValueError(name)
    def stop(self):
        self.calls.append(('stop',{}))
        self.s.update(thr=0,arm=0,mode=0,challenge=self.s['challenge']+1)
        return dict(ok=1)
    def count(self,name):return sum(k==name for k,_ in self.calls)

def run():
    radio=FakeRadio()
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp,sync_playwright() as pw:
        app=Console(radio,Path(tmp))
        srv=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        srv.app=app
        threading.Thread(target=srv.serve_forever,daemon=True).start()
        def request(path,verb='GET',body=None,headers=None):
            c=http.client.HTTPConnection('127.0.0.1',srv.server_port,timeout=2)
            try:
                h={'Host':HOST,**(headers or {})}
                c.request(verb,path,body,h)
                r=c.getresponse()
                return r.status,dict(r.getheaders()),r.read()
            finally:c.close()
        assert request('/pilot',headers={'Host':'test.invalid'})[0]==403
        assert request('/api/state')[0]==403
        assert request('/api/arm','POST','',{'X-Console':app.nonce,'Origin':'http://wrong.invalid'})[0]==403
        assert request('/api/stick','POST','seq=1&seq=2',{'X-Console':app.nonce,'Origin':'http://'+HOST})[0]==503
        assert not radio.calls
        browser=pw.chromium.launch(channel='msedge',headless=True)
        context=browser.new_context(viewport={'width':1366,'height':850},service_workers='block')
        issues=[]
        def route(r):
            req=r.request
            u=urlsplit(req.url)
            assert u.netloc in (HOST,'monitor.invalid')
            if u.netloc=='monitor.invalid':
                if u.path=='/':return r.fulfill(body=(ROOT/'plan1/pilot.html').read_bytes(),content_type='text/html; charset=utf-8')
                return r.fulfill(json=radio.query())
            headers={k:v for k,v in req.headers.items() if k in ('origin','x-console','content-type','sec-fetch-site')}
            status,hs,raw=request(u.path,req.method,req.post_data_buffer,headers)
            if u.path=='/api/state' and radio.bad=='pair':
                raw=json.dumps(dict(json.loads(raw),paired=0)).encode()
            return r.fulfill(status=status,headers={k:v for k,v in hs.items() if k not in ('Content-Length','Date','Server')},body=raw)
        context.route('**/*',route)
        p=context.new_page()
        p.set_default_timeout(3500)
        p.on('pageerror',lambda e:issues.append(str(e)))
        p.goto('http://monitor.invalid/')
        p.locator('#headline').filter(has_text='只读').wait_for()
        assert p.is_disabled('#arm')
        radio.bad='pair'
        p.goto('http://'+HOST+'/pilot')
        p.locator('#headline').filter(has_text='只读').wait_for()
        assert p.is_disabled('#arm')
        radio.s.update(still=0,block='请静置')
        radio.bad=''
        p.wait_for_timeout(1100)
        assert p.is_disabled('#arm')
        p.click('#practice')
        p.keyboard.down('ArrowUp');p.wait_for_timeout(260);p.keyboard.up('ArrowUp')
        assert float(p.inner_text('#throttle'))>0
        p.keyboard.press('Space');p.wait_for_timeout(100)
        assert not radio.calls and float(p.inner_text('#throttle'))==0
        p.click('#zero');p.wait_for_timeout(1100)
        assert p.is_disabled('#arm') and radio.count('zero')==1
        radio.s.update(zeroAt=4991,still=1,cal=0,imu=1,block='')
        def ready():
            p.locator('#arm:enabled').wait_for(timeout=7600)
        ready()
        p.click('#sleep');p.locator('#headline').filter(has_text='静默待机').wait_for()
        assert p.is_disabled('#arm') and p.inner_text('#m0')=='—' and radio.count('quiet')==1
        p.click('#sleep');p.locator('#headline').filter(has_text='正在唤醒').wait_for()
        assert p.is_disabled('#arm') and not radio.count('arm') and radio.count('wake')==1
        radio.s.update(waking=0,block='')
        ready()
        radio.missing={0}
        p.locator('#headline').filter(has_text='M1 转速回传缺失').wait_for()
        assert p.inner_text('#m0')=='—' and p.inner_text('#m1')=='0'
        assert all(p.is_disabled('#'+name) for name in ('arm','sleep','zero'))
        assert not any(radio.count(name) for name in ('arm','stick','stop'))
        radio.missing.clear()
        ready()
        assert p.evaluate('document.documentElement.scrollWidth<=innerWidth')
        p.screenshot(path=str(DEST/'desktop-simulated.png'),full_page=True)
        p.set_viewport_size(dict(width=390,height=844))
        assert p.evaluate('document.documentElement.scrollWidth<=innerWidth')
        p.screenshot(path=str(DEST/'mobile-simulated.png'),full_page=True)
        p.set_viewport_size(dict(width=1366,height=850))
        p.click('#arm',delay=250);p.wait_for_timeout(350);assert not radio.count('arm')
        def arm():
            ready();p.click('#arm',delay=1130)
            p.locator('[data-key=ArrowUp]:enabled').wait_for()
            assert radio.s['arm'] and not radio.s['thr']
        arm()
        p.keyboard.down('ArrowUp');p.keyboard.down('w');p.wait_for_timeout(270)
        p.keyboard.up('w');p.keyboard.up('ArrowUp');p.wait_for_timeout(180)
        packets=[d for n,d in radio.calls if n=='stick']
        assert all(packets[0][k]=='0' for k in ('thr','r','p','y'))
        assert [int(v['seq']) for v in packets]==list(range(1,len(packets)+1))
        assert any(v['p']=='-1' for v in packets) and packets[-1]['p']=='0' and int(packets[-1]['thr'])>0
        radio.missing={0}
        p.keyboard.down('Space');p.keyboard.down('Space');p.keyboard.up('Space');p.wait_for_timeout(450)
        assert radio.count('stop')==1 and not radio.s['arm'] and not radio.s['thr']
        assert '等待停转' in p.inner_text('#headline') and p.inner_text('#m0')=='—'
        assert p.is_disabled('#arm') and p.is_disabled('#sleep')
        radio.missing.clear()
        p.locator('#info').filter(has_text='四路输出及转速归零').wait_for()
        ready()
        print('PASS origin, nonce, read-only, still, pairing, zero, practice, layout, hold, sticks, space',flush=True)
        for cause in ('blur','ack','timeout','reboot'):
            arm()
            arms=radio.count('arm')
            if cause=='blur':p.evaluate("window.dispatchEvent(new Event('blur'))")
            else:radio.bad=cause
            p.wait_for_timeout(650)
            radio.bad=''
            assert not radio.s['arm'] and p.is_disabled('[data-key=ArrowUp]'),cause
            ready()
            assert radio.count('arm')==arms
            print('PASS',cause,'stopped and stayed locked',flush=True)
        # The number of simulation cases changes the recorded sequence number.
        # Read the fixture header, and keep the real proxy's mismatch check active.
        with (DEST/'simulated-only.csv').open('r',encoding='utf-8-sig') as fixture:
            meta=dict(item.split('=',1) for item in fixture.readline().split()[1:])
        seq=int(meta['seq'])
        assert seq>0 and int(meta['n'])==10000 and meta['frozen']=='1'
        radio.s.update(bb=seq,frames=10000)
        p.wait_for_timeout(470)
        assert app.job and p.is_disabled('#arm')
        app.save(app.job)
        assert app.saved==(radio.s['boot'],seq) and len(list(Path(tmp).glob('*.csv')))==1
        ready()
        assert not issues,issues
        browser.close();srv.shutdown();srv.server_close();app.log.close()
        print('PASS full black box 10000 frames')
        report=dict(mock=True,network='loopback only',passed=True,checks=['origin','nonce','readonly','missing_pair','still',
                    'practice','zero','desktop','mobile','hold','first_zero','sequence','release','space','blur',
                    'wrong_ack','timeout','reboot','no_rearm','blackbox','quiet','wake','missing_rpm','stop_unknown','rpm_recovery'],hashes={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
                    for f in ('plan1/pilot.html','console_g6.py','verify_console.py')})
        (DEST/'console.json').write_text(json.dumps(report,indent=2),'utf8')
if __name__=='__main__':run()
