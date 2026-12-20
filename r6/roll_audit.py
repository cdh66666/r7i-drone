"""Run with Windows Python in r6. Use only contiguous released-stick telemetry."""
import json
from pathlib import Path
import numpy as np
from scipy.signal import butter, sosfiltfilt, periodogram

source = Path('../docs/validation/v12.39-r-blackbox-verified.csv')
data = np.genfromtxt(source, names=True, skip_header=1, delimiter=',')
quiet = (data['thr'] > 450) & (data['altEst'] > 200)
for k in ('stR','stP','stY','chirpR','chirpP'):
    quiet &= data[k] == 0
edges = np.flatnonzero(np.diff(np.r_[0,quiet,0])).reshape(-1,2)
left,right = max(edges,key=lambda ij:data['ms'][ij[1]-1]-data['ms'][ij[0]])
d = data[left:right]
assert np.all(np.diff(d['logTick']) == 1)
assert np.max(np.diff(d['ms'])) <= 6 and np.all(np.diff(d['ms']) > 0)
t = np.arange(d['ms'][0], d['ms'][-1], 2)
def v(k):
    return np.interp(t,d['ms'],d[k])

signals = {'roll_deg':v('roll'), 'target_proxy_deg':v('roll')+v('spR')/5.5,
           'gyro_dps':v('gr'), 'out_diff':(v('o1')-v('o2')+v('o3')-v('o4'))/4,
           'rpm_diff':(v('rpm1')-v('rpm2')+v('rpm3')-v('rpm4'))/4}
def describe(x):
    freq,power = periodogram(x, fs=500, window='hann')
    def band(lo,hi):
        return float(sosfiltfilt(butter(2,[lo,hi],fs=500,btype='bandpass',output='sos'),x).std())
    return dict(peak_hz=float(freq[power.argmax()]), slow_sd=band(.3,3),
                mid_sd=band(3,10), fast_sd=band(10,60))
frames = np.flatnonzero(np.diff(d['flowSeq']) == 1)+1
report = dict(first_ms=int(t[0]),last_ms=int(d['ms'][-1]),rows=len(d),
              max_gap_ms=int(np.diff(d['ms']).max()), min_fq=int(d['fq'].min()),
              frame_ms_p05_50_95=np.percentile(np.diff(d['ms'][frames]),[5,50,95]).tolist(),
              signals={k:describe(x) for k,x in signals.items()})
Path('logs/roll_audit.json').write_text(json.dumps(report,indent=2)+'\n')
print(report)
