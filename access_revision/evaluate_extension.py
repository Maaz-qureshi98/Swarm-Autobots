"""Read archived records, no simulation needed. Python 3 and NumPy."""
from collections import defaultdict
from pathlib import Path
import json
import numpy as np

ROOT = Path(__file__).resolve().parent / 'results'

def records(name):
    for file in sorted((ROOT/name).glob('*.json')):
        r = json.loads(file.read_text())
        yield r['job'], r

def obstacle():
    counts = defaultdict(lambda: np.zeros(3, int))
    paths = {}
    for j,r in records('robustness'):
        key = j['seed'], j['form']
        assert paths.setdefault(key,r['inst']['path_len']) == r['inst']['path_len']
        m = r['metrics']
        free = np.array(m['collisions']) == 0
        reach = np.array(m['reached']) > 0
        held = free & reach & (np.array(m['final_gt']) < .5)
        assert len(held)==40 and np.array_equal(held,m['success'])
        counts[j['method'],j['seed']] += [held.sum(),free.sum(),reach.sum()]
    assert len(paths)==6 and len(counts)==9
    for method in sorted(set(m for m,s in counts)):
        a = np.array([counts[method,s] for s in (5101,5102,5103)])
        print(method,'held/free/reach by seed',a.tolist(),'total',a.sum(0).tolist())

def cells(name):
    groups = defaultdict(lambda: defaultdict(dict))
    for j,r in records(name):
        if j['twist']!='commanded' or not j['bias_deg'] or j['method'] not in ('lpsi_zoh','lpsi_pred'):
            continue
        key = j['seed'],j['bias_deg'],j['p_loss'],j['burst'],j.get('scale',.5),j.get('n_obs')
        groups[key][j['method']][j['form']] = r
    for key,pair in groups.items():
        z,c = pair['lpsi_zoh'],pair['lpsi_pred']
        assert z.keys()==c.keys()
        for f in z:
            assert z[f]['inst']['path_len']==c[f]['inst']['path_len']
        err = lambda a: np.mean([np.median(r['metrics']['rmse_gt']) for r in a.values()])
        avg = lambda k: np.mean([r['inst'][k] for r in z.values()])
        q = np.mean([r['qbar'] for r in z.values()])
        v = next(iter(z.values()))['job'].get('v_cruise') or .2
        age,w,d = map(avg,['mean_age','w_rms','path_len'])
        b = np.radians(key[1])
        yield [*key[:3],100*(1-err(c)/err(z)),(v+q*w)*age/(np.sqrt(2)*b*(d/2+q)),v*age/(b*d),1/b,age]

def rank(a):
    return [np.sum(a<x)+.5*np.sum(a==x) for x in a]

def transfer():
    train = np.array(list(cells('e2')))
    test = np.array(sorted(cells('transfer')))
    assert len(train)==38 and len(test)==18
    def forecast(row,k,n=5):
        dist = abs(np.log(train[:,k]/row[k]))
        return np.median(train[np.argsort(dist,kind='stable')[:n],3])
    pred = np.array([[forecast(r,4),forecast(r,5),np.median(train[:,3])] for r in test])
    print('seed bias loss gain(%) full reduced inverse_bias age forecasts(full reduced constant)')
    for row in np.column_stack((test,pred)):
        print(' '.join('%.6g'%x for x in row))
    for seed in np.unique(test[:,0]):
        t = test[test[:,0]==seed]
        print(seed,'rank full/reduced/inverse bias/age',np.round([np.corrcoef(rank(t[:,3]),rank(x))[0,1] for x in t[:,4:].T],4).tolist())
    print('MAE in points',np.round(np.mean(abs(pred-test[:,3,None]),0),4).tolist())

    for n in (3,7):
        errors = [[abs(forecast(r,k,n)-r[3]) for k in (4,5)] for r in test]
        print(n,'neighbors MAE full/reduced',np.round(np.mean(errors,0),4).tolist())

if __name__=='__main__':
    obstacle()
    transfer()
