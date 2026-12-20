from test_level import *
import test_level
target=list(level(41,1.1,14,4,4.3,.86,.09,.03,.36,.50,.053,.72,.975))
target[0]|=65536
def stress():
    with open('logs/a3_stress.csv','w',newline='') as f:
        w=csv.writer(f)
        w.writerow('version,lag,delay,path,peak,tilt,clips,hp_rate,rollAC'.split(','))
        for i,v in enumerate((new,target)):
            tasks=[(s,m,v,(*nom[:2],lag/50,d),None) for lag in (35,50,65) for d in (3,7,10) for s in (428,827) for m in (0,1)]
            for (_,_,_,c,_),rows in zip(tasks,pool.map(run,tasks)):
                for a in rows:w.writerow([i,c[2]*50,c[3]*2,*[a[k] for k in (0,3,4,5,9,13)]])
if __name__=='__main__':
    if '--roll' in sys.argv:
        import shutil
        os.environ.pop('A_SNAP',None)
        with tempfile.TemporaryDirectory() as directory,open('logs/roll_a3.bin','wb') as out:
            path=Path(directory)/'roll'
            os.environ['R6_RECORD_ROLL']=str(path)
            for v in (new,target):
                for seed in range(14200,14216):
                    for m in (0,1):
                        run((seed,m,v,nom,None))
                        assert path.stat().st_size==18*7501*8
                        with path.open('rb') as src:shutil.copyfileobj(src,out)
        sys.exit()
    stress()
    for i in range(3):
        test_level.paired(i,variants=(new,target),prefix='logs/a3_',first=14200)
