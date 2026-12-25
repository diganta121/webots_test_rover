import json,glob,math,sys
r,a,b,st=sys.argv[1],*map(float,sys.argv[2:5]); f=glob.glob('logs/eval/%s/zeval*/logs/*.jsonl'%r)[0]; last=-99; first=True; p0=None
for l in open(f,encoding='utf-8'):
    try: j=json.loads(l)
    except Exception: continue
    s=j.get('sample')
    if s:
        t=s['t']
        if not a<=t<=b: continue
        if first: print(sorted(s)); print({k:(v if len(str(v))<300 else str(v)[:300]) for k,v in s.items() if k in('odo','odometry','fuse','vo','motion','slip','rates','odom')}); first=False
        if t-last<st: continue
        last=t; x,y,w=s['truth'][:3]; px,py=s['pose']['x'],s['pose']['y']; e=(px-x,py-y); c,q=math.cos(w),math.sin(w)
        o=s.get('odom') or s.get('odo') or s.get('odometry') or {}
        print('%.1f tru %.2f %.2f %4.0f | err fwd %+.2f left %+.2f | v %.2f w %+.2f %s | %s'%(t,x,y,math.degrees(w),c*e[0]+q*e[1],-q*e[0]+c*e[1],s['cmd']['v'],s['cmd'].get('w',0),s.get('nav'),str(o)[:330]))
    elif a<=j.get('t',0)<=b and j.get('msg'): print('      ',round(j['t'],1),str(j['msg'])[:200])
