"""python3 check.py /path/to/Swarm-Autobots (requires numpy). Reads archived missions only."""
import json,sys,math
from pathlib import Path
from collections import defaultdict
import numpy as np
root=Path(sys.argv[1])/'access_revision'/'results'
def corr(x,y):
    def ranks(v):
        a=np.array(v)
        return [(a<i).sum()+.5*(a==i).sum() for i in a]
    return np.corrcoef(ranks(x),ranks(y))[0,1]
for name in ['e2','e3']:
    cells=defaultdict(list)
    for file in sorted((root/name).glob('*.json')):
        r=json.loads(file.read_text()); j=r['job']
        if j['twist']!='commanded' or j['method'] not in ('lpsi_zoh','lpsi_pred'): continue
        cells[j.get('setting'),j['bias_deg'],j['p_loss'],j['burst'],j.get('scale',.5),j.get('n_obs')].append(r)
    rows=[]; split=[]; simple=[]
    for (s,b,p,L,scale,n),runs in cells.items():
        z,c=([r for r in runs if r['job']['method']==m] for m in ('lpsi_zoh','lpsi_pred'))
        assert len(z)==len(c) and all(len(r['metrics']['rmse_gt'])==100 for r in runs)
        err=lambda a:np.mean([np.median(r['metrics']['rmse_gt']) for r in a])
        def ratio(a,idx=slice(None)):
            avg=lambda k:np.mean([r['inst'][k][idx] for r in a])
            q=np.mean([r['qbar'] for r in a])
            v=a[0]['job'].get('v_cruise') or .2
            return (v+q*avg('w_rms'))*avg('mean_age')/(math.sqrt(2)*math.radians(b)*(avg('path_len')/2+q)) if b else math.inf
        # Two complementary splits. Use the same index sets across both formations.
        v=runs[0]['job'].get('v_cruise') or .2
        age=np.mean([r['inst']['mean_age'] for r in runs])
        length=np.mean([r['inst']['path_len'] for r in runs])
        simple.append(v*age/(math.radians(b)*length) if b else math.inf)
        pair=[]
        for train,test in [(slice(0,50),slice(50,100)),(slice(50,100),slice(0,50))]:
            score=lambda a:np.mean([np.median(r['metrics']['rmse_gt'][test]) for r in a])
            pair.extend([ratio(z,train),1-score(c)/score(z)])
        split.append(pair)
        rows.append([1-err(c)/err(z),ratio(runs),ratio(z),min(p,L/(L+1)),b,p,L,err(z),err(c),len(z)])
    g,r,z,p,b,nom,L,base,pred,nforms=np.array(rows).T
    print(name,'simplified ratio',corr(g,simple))
    u,v,w,t=np.array(split).T
    print(name,"disjoint halves",corr(u,v),corr(w,t))
    print(name,len(g),'pooled, ZOH only, corrected loss, nominal loss, finite only',corr(g,r),corr(g,z),corr(g,p),corr(g,nom),corr(g[b>0],r[b>0]))
    for lo,hi in [(0,.3),(.3,1),(1,np.inf)]:
        a=100*g[(r>=lo)&(r<hi)]
        print(lo,len(a),np.percentile(a,[0,50,100]))
    if name=='e3': print('within pairs',sorted(corr(g[m],r[m]) for m in [(b==i)&(p==j) for i in set(b) for j in set(p)]))
    else: print('S1 0.25, p=.6',[(float(x),float(y)) for x,y,i,j,l,nf in zip(base,pred,b,p,L,nforms) if i==.25 and j==.6 and l==4 and nf==2])
for name in ['e1','e1b']:
    d=json.loads((root/(name+'_summary.json')).read_text())
    print(name,d['primary'])
    for k,v in d['table'].items(): print(k,v['mean'])
# Recompute E1b from individual held-out mission results.
groups={}; outcomes=defaultdict(list)
for f in (root/'e1b_test').glob('*.json'):
    d=json.loads(f.read_text()); j=d['job']; m=d['metrics']
    assert j['seed']==3027 and len(m['success'])==200
    held=(np.array(m['reached'])>0)&(np.array(m['final_gt'])<.5)&(np.array(m['collisions'])==0)
    assert np.array_equal(held,m['success'])
    reached=np.array(m['reached'])>0
    free=np.array(m['collisions'])==0
    joint=reached & free
    err=np.array(m['final_gt'])
    outcomes[j['method']].append([sum(~reached),sum(reached & ~free),sum(joint & ~held),sum(held)]+[sum(joint & (err<limit)) for limit in (.2,.3,.4,.5,.6,.7,1.)])
    groups[j['form'],j['n_unknown'],j['method']]=held.astype(float)
rng=np.random.default_rng(3202)
a,b=[np.array([groups[f,n,t] for f in ('triangle','Y') for n in (1,2,3)]) for t in ('pred_apf_recovery','lpsi_pred')]
draws=[np.mean([row[rng.integers(0,200,200)].mean() for row in a-b]) for _ in range(4000)]
print('E1b counts, paired difference (points), 95% CI',a.sum(),b.sum(),100*(a-b).mean(),100*np.percentile(draws,[2.5,97.5]))

for method,x in outcomes.items():
    counts=np.sum(x,axis=0)
    assert sum(counts[:4])==1200
    print(method,'no goal, goal with contact, clean arrival outside tolerance, held; held at 0.2/0.3/0.4/0.5/0.6/0.7/1 m',counts)
print("APF only, filter only, both, neither",*(int(np.sum((a==i)&(b==j))) for i,j in [(1,0),(0,1),(1,1),(0,0)]))

# The archival election experiment is separate from the E3 prediction study.
election=json.loads((root.parent.parent/'sim/results/e3_election.json').read_text())
for loss in (0.,.2,.4,.6):
    times=np.array([t for row in election if row['election'] and row['p']==loss for t in row['recover_t']],float)
    print('leader loss study', loss, np.isfinite(times).sum(), '/',len(times), 'conditional median',np.nanmedian(times))
