import sys,os,json,glob,math,tempfile,numpy as np; sys.path.insert(0,os.getcwd()); sys.path.insert(0,'tools'); import tests, zone_eval as Z
run,case,seed=sys.argv[1],sys.argv[2],int(sys.argv[3]); T=Z.make_run(Z.parse_case(case),seed,tempfile.mkdtemp())['T']; print('craters',[c['r'] for c in [f for f in T.features if f['type']=='crater']])
P=[]
for l in open(glob.glob('logs/eval/%s/zeval*/logs/*.jsonl'%run)[0],encoding='utf-8'):
    try:s=json.loads(l).get('sample')
    except Exception: continue
    if s and s.get('truth'): P.append((s['t'],*s['truth']))
P=np.array(P); L,W=.47,.51
for c in [f for f in T.features if f['type']=='crater']:
    dx,dy=c['x']-P[:,1],c['y']-P[:,2]; u=np.cos(P[:,3])*dx+np.sin(P[:,3])*dy; v=-np.sin(P[:,3])*dx+np.cos(P[:,3])*dy
    gap=np.hypot(np.maximum(np.abs(u)-L/2,0),np.maximum(np.abs(v)-W/2,0))-c['r']; cen=np.hypot(dx,dy)-c['r']; k=int(np.argmin(gap)); wheel=min(float((np.hypot(u-a,v-b)-c['r']).min()) for a in(-.17,.17) for b in(-.22,.22))
    print('crater %.2f %.2f r %.2f: smallest body gap %.2f m at t=%.0f | centre gap %.2f | nearest WHEEL gap %.2f'%(c['x'],c['y'],c['r'],gap[k],P[k,0],cen.min(),wheel))
gx,gy=np.array([T.height(P[:,1]+.1,P[:,2]),T.height(P[:,1],P[:,2]+.1)])-np.asarray(T.height(P[:,1],P[:,2])); sl=np.degrees(np.arctan(np.hypot(gx,gy)/.1)); print('steepest ground under the centre',sl.max().round(1),'deg; time above 22 deg: %.0f s'%((sl>22).sum()*.26))
layers=Z.make_run(Z.parse_case(case),seed,tempfile.mkdtemp()).get('layers') if 'layers' in Z.make_run(Z.parse_case(case),seed,tempfile.mkdtemp()) else None
hits=[]
if layers is not None:
    for t,x,y,a in P:
        F=Z.footprint(x,y,a,L,W); h=np.asarray(Z.lookup(layers,F[:,0],F[:,1])).astype(bool)
        if h.any(): hits.append((x,y,*F[h].mean(0)))
    H=np.array(hits); print('samples touching lethal cells',len(H))
    for nm,x0,x1,y0,y1 in (('step ledge',2.4,3.8,.2,2.1),('craters',5.0,6.5,.5,2.0),('hills',3.7,8.5,2.0,5.0)): print(nm,int(((H[:,2]>x0)&(H[:,2]<x1)&(H[:,3]>y0)&(H[:,3]<y1)).sum()))
