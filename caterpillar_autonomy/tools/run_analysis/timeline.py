import json,glob,math,sys
r_,t0,st=sys.argv[1],float(sys.argv[2]),float(sys.argv[3]); f=glob.glob('logs/eval/%s/zeval*/logs/*.jsonl'%r_); last=t0-st; K=('gave up','zone cycle','mission step','obstacle ahead','blocked','bank','position re')
for l in open(f[0],encoding='utf-8'):
    try: q=json.loads(l)
    except Exception: continue
    s=q.get('sample')
    if s:
        te=s.get('terrain') or {}; r=te.get('route') or {}
        if s['t']-last>=st: last=s['t']; print('%.0f tru %.2f %.2f err %.2f v%.2f %s leth %s %s %s'%(s['t'],*s['truth'][:2],math.dist(s['truth'][:2],(s['pose']['x'],s['pose']['y'])),s['cmd']['v'],s.get('nav'),te.get('lethal'),r.get('ok'),r.get('why')))
    elif q.get('t',0)>t0 and any(k in str(q.get('msg')) for k in K) and 'Mission step' not in str(q.get('msg')): print('    ',round(q['t']),str(q.get('msg'))[:180])
