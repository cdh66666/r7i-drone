from plan_a import *
os.environ['A_ROUTE']='1'
for i,v in enumerate([cfg(p,1817),candidate(.82,.03,8,.12,.65)]):
    run((1115,1,v,nom,'logs/routeA%d.csv'%i))
