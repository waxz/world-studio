"""Why do random poses promise more than the job? Independent check of tools/report_job.py: the load with robotnode/drive_arch.py's function and tools/extension_estimates.py's coupling (the
report has its own), on the run's joint angles, and on random joint angles filtered to the same places and tool directions, then limited to the shoulder and elbow angles that the job run uses.
PYTHONPATH=robotnode/src:linkmsg/src python tools/report_posture.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from concurrent.futures import ProcessPoolExecutor
import contact_design as cd, design_direct as dd, design_optimize as do, extension_estimates as ee, elbow_range as er
from robotnode import drive_arch as da
from robotnode.design_tests import add_mass, even_poses
import exprec
D=str(exprec.ROOT)+'/research/experiments/20261223-134224_report-job-tasks/raw/'
def arm(b,loss):
    d=dd.REBOT|(dict(elbow_at='shoulder') if b else {}); k=cd.model(d); v=do.drives(d)
    if loss: add_mass(k,1,.3,[-.118,0,-.03])
    c=lambda n: np.array([x[n] for x in v],float)
    return (ee.AtMotors(k) if b else k), c('jref'), c('peak')*(np.array([1,1,.9,1,1,1]) if loss else 1)
A=[arm(0,0),arm(1,0),arm(1,1)]
up=np.array([0,0,1.])
def P(q): return [da.dyn_payload(k,q,j,up,2.0,p*f) for k,j,p in A for f in (1,.85)]
def ran(s):
    k=A[0][0]; rng=np.random.default_rng(s); lo,hi=np.maximum(k.lower,-np.pi),np.minimum(k.upper,np.pi); O=[]
    for _ in range(12000):
        q=rng.uniform(lo,hi); t=k.tip_pose(q)[0]; r=np.hypot(t[0],t[1])
        if not(.55<=r<=.65 and 0<=t[2]<=.7): continue
        a=er.SG*k.jacobian(q)[3:,5]; e=np.array([t[0],t[1],0])/r; side=np.array([-e[1],e[0],0])
        el=np.degrees(np.arctan2(-a[2],a@e)); 
        if abs(np.degrees(np.arcsin(np.clip(a@side,-1,1))))>15 or not(-15<=el<=105): continue
        O.append([*q,el,t[2],np.linalg.svd(k.jacobian(q),compute_uv=False)[-1],*P(q)])
    return O
def f(q): return P(q)
if __name__=='__main__':
    with exprec.run("report-posture",question="Why do random poses promise a larger load gain of the base-side motor than the job tasks?",inputs=[do.BASE],settings=dict(seeds=48,draws_per_seed=12000,reach_m=[.55,.65],height_m=[0,.7],accel=2.0,job_run="20261223-134224_report-job-tasks",limits="1st to 99th percentile of the job run's shoulder and elbow angle")) as x:
        d=np.load(D+'drawn.npz'); m=(d['reached']==1)&(d['r_m']>=.55); Q=np.c_[np.array([d[f'q{i}_rad'] for i in range(1,6)]).T,np.zeros(len(m))][m]
        with ProcessPoolExecutor(8) as ex:
            J=np.array(list(ex.map(f,Q,chunksize=20))); R=np.array(sum(ex.map(ran,range(48)),[]))
        a=np.percentile(Q[:,1:3],[1,99],axis=0); c=((R[:,1:3]>=a[0])&(R[:,1:3]<=a[1])).all(1)
        k0=A[0][0]; T=np.array([k0.tip_pose(q)[0] for q in R[:,:6]]); turn=np.sign(k0.jacobian(np.zeros(6))[5,0])*R[:,0]-np.arctan2(T[:,1],T[:,0]); back=np.cos(turn)<0   # the arm bends away from where its base looks
        S={"job tasks":(Q,J),"random, same places and directions":(R[:,:6],R[:,9:]),"of these, job-like shoulder and elbow":(R[c,:6],R[c,9:]),"other angles, arm over its back":(R[~c&back,:6],R[~c&back,9:]),"other angles, arm forward":(R[~c&~back,:6],R[~c&~back,9:])}
        print("arm forward, other angles: smallest singular value, median %.3f (job-like: %.3f)"%(np.median(R[~c&~back,8]),np.median(R[c,8])))
        x.table("loads",dict(set=np.repeat(list(S),[len(q) for q,_ in S.values()]),shoulder_rad=np.concatenate([q[:,1] for q,_ in S.values()]),elbow_rad=np.concatenate([q[:,2] for q,_ in S.values()]),**{k:np.concatenate([p[:,i] for _,p in S.values()]) for i,k in enumerate(("base_100_kg","base_85_kg","b_100_kg","b_85_kg","b_loss_100_kg","b_loss_85_kg"))}),units=dict(shoulder_rad="rad",elbow_rad="rad",**{k:"kg" for k in ("base_100_kg","base_85_kg","b_100_kg","b_85_kg","b_loss_100_kg","b_loss_85_kg")}),about=dict(set="how the poses were chosen",base_85_kg="load of the reBot at 85 % torque",b_loss_85_kg="load of the base-side arm with losses at 85 % torque"))
        for k,l in (("base_85_kg","reBot, 85 % torque"),("b_loss_85_kg","Base side with losses, 85 % torque"),("base_100_kg","reBot, 100 % torque"),("b_loss_100_kg","Base side with losses, 100 % torque")): x.metric(k[:-3],"loads",k,"p10",by="set",unit="kg",label=l,better="higher")
        for n,(q,p) in S.items(): print("%-40s n %4d "%(n,len(p)),"100 %%: %.2f kg %+.0f %%   85 %%: %.2f kg %+.0f %%"%sum(((np.percentile(p[:,i],10),100*(np.percentile(p[:,i+4],10)/np.percentile(p[:,i],10)-1)) for i in (0,1)),()))
        x.chart("bars",metric="b_loss_85",title="Load of the base-side arm, 85 % torque"); x.finding("The gain is large where the reBot is weak: poses with other shoulder and elbow angles than the job uses.")
