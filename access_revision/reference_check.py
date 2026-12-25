"""Offline geometric check on CT trajectories. No control decisions use true poses."""
from evaluate_extension import records
from multiprocessing import get_context
import numpy as np
import harness

def replay(record):
    job,old=record
    counts=np.zeros(6)
    def step(sim,method):
        age=sim.t[:,None]-sim.last_rx
        m=(sim.alive & ~sim.is_leader & ~sim.done[:,None] & (sim.t[:,None]>3)
           & (age>0) & (age<=1))
        i,j=np.where(m)
        L=sim.bel_leader[i,j]
        x,y,h,v,w=sim.pkt[m].T
        qx,qy=sim.slot_offsets()[m].T
        def slot(x,y,h):
            return x+1j*y+(qx+1j*qy)*np.exp(1j*h)
        truth=slot(*sim.pos[i,L].T,sim.th[i,L])
        hold=slot(x,y,h)
        t=age[m]
        arc=v*t*np.sinc(w*t/(2*np.pi))*np.exp(1j*(h+w*t/2))
        pred=slot(x,y,h+w*t)+arc
        d=abs(pred-hold)
        chord=t*abs(np.sinc(w*t/(2*np.pi)))*np.hypot(v-w*qy,w*qx)
        assert np.allclose(d,chord,atol=1e-10,rtol=0)
        e=abs(pred-truth)
        better=e<abs(hold-truth)
        possible=d>2*e
        assert np.all(~possible | better)
        counts[:]+=[len(i),better.sum(),possible.sum(),(d>1e-9).sum(),np.sum(e**2),np.sum(abs(hold-truth)**2)]
        return harness.instrumented_control_step(sim,method)
    harness.runner.control_step=step
    result=harness.run_condition(job)
    assert np.allclose(old['metrics']['rmse_gt'],result['metrics']['rmse_gt'],atol=1e-9,rtol=0)
    return job['bias_deg'],counts

if __name__=='__main__':
    runs=[(j,r) for j,r in records('transfer') if j['method']=='lpsi_pred']
    assert len(runs)==36
    with get_context('spawn').Pool(6,maxtasksperchild=1) as pool:
        results=pool.map(replay,runs,chunksize=1)
    print('bias_deg samples closer possible closer_pct possible_pct moving_refs hold_rms_m pred_rms_m')
    for b in (.25,.75,2.):
        n,a,c,u,pe,he=np.sum([v for bias,v in results if bias==b],axis=0)
        print(b,n,a,c,round(100*a/n,3),round(100*c/n,3),int(u),round(np.sqrt(he/n),6),round(np.sqrt(pe/n),6))
