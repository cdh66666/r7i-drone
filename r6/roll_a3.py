import numpy as np
from scipy.signal import butter,sosfiltfilt
rows=np.loadtxt('logs/a3_hold.csv',skiprows=1,delimiter=',')
x=np.memmap('logs/roll_a3.bin',dtype='<f8',mode='r',shape=(len(rows),7501))
assert np.array_equal(rows[:576,1:4],rows[576:,1:4])
assert np.all(np.max(abs(x),axis=1)<=rows[:,8]+1e-5)
band=butter(2,[.3,3],fs=500,btype='bandpass',output='sos')
result=[]
for a in np.split(x,32):
    slow=sosfiltfilt(band,a,axis=1)
    result.extend(zip(slow.std(1),abs(a).max(1),np.mean(abs(a)<1,axis=1)))
data=np.array(result).reshape(2,576,3)
print('medians',np.median(data,axis=1),'wins',(data[1]<data[0]).sum(0))
np.savetxt('logs/a3_roll.csv',np.column_stack([rows[:,:4],result]),delimiter=',',fmt='%.9g',
           header='version,seed,model,case,roll_band_sd,peak_abs_roll,fraction_within_one_degree',comments='')
