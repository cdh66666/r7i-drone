"""Use only the configured adapter and paired access point."""
import ctypes as c
from ctypes import wintypes as w
import os, uuid, socket, struct, time, json, http.client, secrets
from urllib.parse import urlencode
from build_g6 import keys

HOST='192.168.4.1'
SSID='R7i-G6-6988'
BSSID=os.environ.get('R7I_BSSID','').lower()
GUID=os.environ.get('R7I_WLAN_GUID','')
PACKET=struct.Struct('<4s32sIIIIIHbbb')
assert PACKET.size==61

class Network:
    def __init__(self):
        if not GUID or not BSSID:
            raise ValueError('Set R7I_WLAN_GUID and R7I_BSSID for the paired aircraft')
        self.api=c.WinDLL('wlanapi')
        self.handle=w.HANDLE()
        self.guid=(c.c_ubyte*16).from_buffer_copy(uuid.UUID(GUID).bytes_le)
        self.check(self.api.WlanOpenHandle(2,None,c.byref(w.DWORD()),c.byref(self.handle)))
    @staticmethod
    def check(code):
        if code: raise OSError('WLAN error '+str(code))
    def status(self):
        size=w.DWORD()
        ptr=c.c_void_p()
        self.check(self.api.WlanQueryInterface(self.handle,self.guid,7,None,c.byref(size),c.byref(ptr),None))
        try:
            raw=c.string_at(ptr,size.value)
            if len(raw)<604 or struct.unpack_from('<I',raw)[0]!=1: raise OSError('WLAN disconnected')
            n=struct.unpack_from('<I',raw,520)[0]
            return dict(ssid=raw[524:524+n].decode('utf8'),bssid=raw[560:566].hex(':'),
                        signal=struct.unpack_from('<I',raw,576)[0],secure=bool(struct.unpack_from('<I',raw,588)[0]))
        finally:self.api.WlanFreeMemory(ptr)
    def verify(self,old=False):
        status=self.status()
        if status['ssid']!=('DroneBench' if old else SSID) or status['bssid']!=BSSID or not old and not status['secure']:
            raise OSError('wrong radio')
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
            s.connect((HOST,4210))
            ip=s.getsockname()[0]
        if not ip.startswith('192.168.4.'):raise OSError('no drone route')
        return ip
    def install(self):
        xml=f'''<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">
<name>{SSID}</name><SSIDConfig><SSID><name>{SSID}</name></SSID></SSIDConfig>
<connectionType>ESS</connectionType><connectionMode>auto</connectionMode>
<MSM><security><authEncryption><authentication>WPA2PSK</authentication>
<encryption>AES</encryption><useOneX>false</useOneX></authEncryption>
<sharedKey><keyType>passPhrase</keyType><protected>false</protected>
<keyMaterial>{keys()[1]}</keyMaterial></sharedKey></security></MSM></WLANProfile>'''
        reason=w.DWORD()
        self.check(self.api.WlanSetProfile(self.handle,self.guid,2,c.c_wchar_p(xml),None,True,None,c.byref(reason)))
    def connect(self):
        class Params(c.Structure):
            _fields_=[('mode',w.DWORD),('profile',w.LPCWSTR),('ssid',c.c_void_p),
                      ('list',c.c_void_p),('type',w.DWORD),('flags',w.DWORD)]
        params=Params(0,SSID,None,None,1,0)
        self.check(self.api.WlanConnect(self.handle,self.guid,c.byref(params),None))
    def scan(self):
        self.check(self.api.WlanScan(self.handle,self.guid,None,None,None))

class Radio:
    def __init__(self):
        self.network=Network()
        self.key=keys()[0]
    def http(self,endpoint,data=None,timeout=.75,old=False):
        ip=self.network.verify(old)
        conn=http.client.HTTPConnection(HOST,timeout=timeout,source_address=(ip,0))
        headers={'Connection':'close'}
        if not old and data is not None:headers['X-Pilot']=self.key
        body=None
        if data is not None:
            headers['Content-Type']='application/x-www-form-urlencoded'
            body=urlencode(data)
        try:
            conn.request('GET' if data is None else 'POST','/api/'+endpoint,body,headers)
            res=conn.getresponse()
            if res.status!=200: raise OSError('controller HTTP '+str(res.status))
            raw=res.read(4000000)
            return raw if endpoint=='bb' else json.loads(raw)
        finally:conn.close()
    def query(self,cmd=None,boot=0):
        ip=self.network.verify()
        nonce=secrets.randbits(32) or 1
        args=[0]*8 if cmd is None else [boot]+[int(cmd[k]) for k in ('lease','seq','tick','thr','r','p','y')]
        msg=PACKET.pack(b'G6Q0' if cmd is None else b'G6C1',self.key.encode(),nonce,*args)
        start=time.monotonic()
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as udp:
            udp.bind((ip,0))
            udp.connect((HOST,4210))
            for end in (.047,.105,.175,.231):
                if time.monotonic()-start>=end:continue
                udp.send(msg)
                udp.settimeout(max(.001,end-(time.monotonic()-start)))
                try:raw=udp.recv(1400)
                except socket.timeout:continue
                if raw[:4]!=msg[36:40]:continue
                state=json.loads(raw[4:])
                if state.get('guard')!=6 or not state.get('boot'):raise ValueError('guard')
                return state
        raise TimeoutError('radio timeout')
    def stop(self):
        try:
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as udp:
                udp.bind((self.network.verify(),0))
                for _ in range(3):udp.sendto(b'X',(HOST,4210))
        finally:return self.http('stop',{},timeout=.35)

if __name__=='__main__':
    network=Network()
    print(network.status())
