"""New joint operating point. Evaluate all cells including weak or negative gains."""
from pathlib import Path
from harness import run_jobs

OUT = Path(__file__).resolve().parent / 'results' / 'transfer'
if __name__ == '__main__':
    jobs = [dict(seed=s,form=f,n_unknown=0,E=40,tag='transfer',radius=.142,
                 slip_lo=.99,twist='commanded',burst=3.,p_loss=p,bias_deg=b,
                 v_cruise=.25,comm_every=3,method=m)
            for s in (5201,5202,5203) for b in (.25,.75,2.)
            for p in (.2,.55) for f in ('triangle','Y') for m in ('lpsi_zoh','lpsi_pred')]
    run_jobs(jobs,OUT,procs=6)
