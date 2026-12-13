"""Offline build. Local keys must never be copied to the public firmware directory."""
from pathlib import Path
import hashlib, subprocess, os, secrets, re, json
ROOT=Path(__file__).resolve().parent
SKETCH=ROOT/'firmware/r7i_flight_cam'
KEY=SKETCH/'pilot_local.h'
BUILD=ROOT/'fb2-guard6'
FQBN='esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi,PartitionScheme=min_spiffs,USBMode=hwcdc'
def keys():
    s=KEY.read_text('ascii')
    p,w=[re.search(r'#define '+name+r' "([a-f0-9]{32})"',s)[1] for name in ('PILOT_KEY','AP_KEY')]
    if p==w: raise ValueError('separate keys required')
    return p,w
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
if __name__=='__main__':
    if not KEY.exists():
        with KEY.open('x',encoding='ascii') as f:
            for name in ('PILOT_KEY','AP_KEY'):
                print(f'#define {name} "{secrets.token_hex(16)}"',file=f)
    keys()
    src=SKETCH/'r7i_flight_cam.ino'
    sha=digest(src)
    subprocess.run([os.environ.get('ARDUINO_CLI', 'arduino-cli'),'compile','--fqbn',FQBN,'--output-dir',str(BUILD),
        '--build-path',str(ROOT/'cache-g6'),'--jobs','6',str(SKETCH)],cwd=ROOT,check=True)
    binary=BUILD/'r7i_flight_cam.ino.bin'
    if digest(src)!=sha or not all(k.encode() in binary.read_bytes() for k in keys()):
        raise RuntimeError('image source or local pairing mismatch')
    meta=dict(sha256=digest(binary),source=sha,size=binary.stat().st_size,fqbn=FQBN)
    (BUILD/'version.json').write_text(json.dumps(meta,indent=2),'utf8')
    print(meta)
