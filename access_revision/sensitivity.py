"""Exploratory comparisons using the frozen E2, transfer and E1b records."""
import numpy as np
from evaluate_extension import records, cells, rank
from collections import defaultdict

train=np.array(list(cells('e2')))
test=np.array(sorted(cells('transfer')))
for n in [3,5,7]:
    # Inverse bias is column six. Age is column seven.
    def error(x,y):
        g=[np.median(train[np.argsort(abs(np.log(x/v)),kind='stable')[:n],3]) for v in y]
        return np.mean(abs(test[:,3]-g))
    print(n,'full reduced age/bias MAE',*[round(error(train[:,k],test[:,k]),4) for k in (4,5)],
          round(error(train[:,6]*train[:,7],test[:,6]*test[:,7]),4))

groups=defaultdict(lambda:defaultdict(list))
for j,r in records('e2'):
    if j['twist']=='commanded' and j['method'] in ('lpsi_zoh','lpsi_pred'):
        groups[j['bias_deg'],j['p_loss'],j['burst'],j.get('scale',.5),j.get('n_obs')][j['method']].append(r)
pairs=[]
for (b,p,L,scale,num),m in groups.items():
    if p>L/(1+L):
        continue
    z,c=m['lpsi_zoh'],m['lpsi_pred']
    err=lambda rows:np.mean([np.median(r['metrics']['rmse_gt']) for r in rows])
    avg=lambda k:np.mean([r['inst'][k] for r in z+c])
    q=np.mean([r['qbar'] for r in z+c])
    rho=(.2+q*avg('w_rms'))*avg('mean_age')/(np.sqrt(2)*np.radians(b)*(avg('path_len')/2+q)) if b else np.inf
    pairs.append([rho,1-err(c)/err(z)])
assert len(pairs)==41
print('valid channels',len(pairs),np.corrcoef(*map(rank,np.array(pairs).T))[0,1])
d={(j['method'],j['form'],j['n_unknown']):r['metrics'] for j,r in records('e1b_test')}
idx=np.random.default_rng(42).integers(0,200,(10000,200))
for key in ('success','collisions'):
    def outcomes(method):
        a=np.array([d[method,f,n][key] for f in ['Y','triangle'] for n in (1,2,3)])
        return a if key=='success' else 1.*(a==0)
    delta=outcomes('pred_apf_recovery')-outcomes('lpsi_pred')
    print(key if key=='success' else 'free',np.percentile(delta.mean(0)[idx].mean(1)*100,[2.5,97.5]))
