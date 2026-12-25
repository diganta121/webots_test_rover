import json,glob,math,sys,collections
for r in sys.argv[1:]:
    f=glob.glob('logs/eval/%s/zeval*/logs/*.jsonl'%r)[0]; past=[]; T=0; L=collections.Counter(); pt=None; pp=None; B=collections.Counter(); first=None
    for l in open(f,encoding='utf-8'):
        try: s=json.loads(l).get('sample')
        except Exception: continue
        if not s: continue
        if first is None: first=1; ni=s.get('nav_info')
        t=s['t']; x,y=s['truth'][:2]; dt=min(1,t-pt) if pt else 0; d=math.dist((x,y),pp) if pp else 0; pt,pp=t,(x,y)
        if s.get('nav')=='MAP':
            c=s.get('chain') or {}; n,sa,ra=c.get('nav') or {},c.get('safety') or {},c.get('ramps') or {}
            on=any(abs(a-x)<.18 and abs(b-y)<.18 and t-q>40 for a,b,q in past)
            if on:
                T+=dt; nv,sv,rv=abs(n.get('v') or 0),abs(sa.get('v') or 0),abs(ra.get('v') or 0)
                L['nav asks less than 0.3 (metres lost)']+=(0.3-nv)*dt; L['safety/ground: '+str(sa.get('limit'))[:28]]+=(nv-sv)*dt; L['ramps']+=(sv-rv)*dt; L['slip (command - real)']+=rv*dt-d
                w=abs(n.get('w') or 0); B['nav v<0.05' if nv<.05 else 'nav v .05-.15' if nv<.15 else 'nav v .15-.25' if nv<.25 else 'nav v >.25']+=dt
                if nv<.25: B['   of these |w|>0.3' if w>.3 else '   of these |w|<=0.3']+=dt
        past.append((x,y,t))
    print('==',r,'%.0f s on old path'%T); print('  ',{k:round(v,1) for k,v in L.most_common(9)}); print('  ',{k:round(v) for k,v in B.items()})
print(str(ni)[:500])
