import sys,json,glob,math
sys.path.insert(0,".")
from autonomy.ladder import StandWatch
right=wrong=mid=0; out=[]
for lab in ('lane_','all2_','all_','nohid_','hid_','new_','mrg_','cac_'):
  for f in glob.glob('logs/eval/%s*/zeval*/logs/*.jsonl'%lab):
    w=StandWatch(dict(enabled=True)); pt=None; tr=[]
    for l in open(f,encoding='utf-8'):
        if '"sample"' not in l: continue
        try: s=json.loads(l)['sample']
        except Exception: continue
        if not s.get('truth'): continue
        t=s['t']; dt=t-pt if pt else 0.; pt=t; fr=((s.get('odom_fuse') or {}).get('sources') or {}).get('front') or {}
        v=s['cmd']['v'] if s.get('nav')=='MAP' else 0.; tr=[q for q in tr if t-q[0]<=5]+[(t,*s['truth'][:2],v)]
        if w.add(t,dt,v,fr.get('speed') if fr.get('ok') else None):
            m=math.dist(tr[0][1:3],tr[-1][1:3]); c=sum(q[3] for q in tr)/len(tr)*(tr[-1][0]-tr[0][0]); w.reset()
            q=m/c; right+=q<.25; mid+=.25<=q<=.5; wrong+=q>.5; out.append((f.replace(chr(92),'/').split('/')[2][:30],round(t),round(q,2)))
print('right',right,'between',mid,'wrong',wrong); print(out)
