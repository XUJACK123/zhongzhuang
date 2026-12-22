from pathlib import Path
import sys,os
R=Path(__file__).resolve().parent
sys.path.insert(0,str(R.parent/'run73'))
from core import *
import body
from evaluation.student_regression import decode,rescore
from evaluation.ablation_eval import paired_reset
seed=27569251
refs=np.stack([real(b)[0] for b in range(2)])
def grid():
 a=np.load(D/'error2.npz')['P'][109]
 z=np.load(D/'env73.npz')
 u=np.r_[1.,0.,0.,a];v=np.r_[z['ip'][0],z['p'][0]]
 grids={}
 for key,cols in zip('ABCDEFGHIJKL',[[],[1],[2],[0],[4,6],[3,5],[8,9,10,11],[1,2,4,6],range(12),[1,2],[4,6],[8,9,10,11]]):
  x,y=(v.copy(),u) if key in 'JKL' else (u.copy(),v)
  x[list(cols)]=y[list(cols)];grids[key]=x
 for dx in np.arange(-20,11,2.5):
  x=u.copy();x[1]=dx/1000;grids[str(dx)]=x
 return grids
def launch75(run,n,r,pars,mass,seed=27575110,extra=None):
 def hook(d,t):
  sys.path.insert(0,str(D.parent/'run72'))
  from training.ppo import student
  materialize();install75();student.run=run
  base=d.measured_starts
  def start(V,rows,work):
   a=base(V,rows,work);ref=refs[np.arange(len(a))%2]
   return ref+(a-ref)*np.random.default_rng(seed).uniform(0,.12,(len(a),1))
  d.measured_starts=start
  prep=d.prepare;idle=d.settle.idle;pair=d.settle.pair_rest
  def prepare(sim,ep,V,work,rows,key,m):
   def before(env,path):
    e=env.e;setup(e,sim,np.zeros(len(e.drive),int))
    plant(e,sim,pars[:,3:]);mass75(e,pars,mass,path)
    if extra:extra(e,sim)
    idle(env,path)
   d.settle.idle=before
   return prep(sim,ep,V,work,rows,key,m)
  def paired(e,m,work):
   keep={k:getattr(e,k) for k in ['spring_force_scale','motor_effectiveness','v2_mu']}
   try:
    for k,a in keep.items():setattr(e,k,a[::m].repeat_interleave(m,0))
    pair(e,m,work)
   finally:
    for k,a in keep.items():setattr(e,k,a)
  d.prepare=prepare;d.settle.pair_rest=paired
 os.environ.update(V3_PPO='1',V3_PPO_STUDENT='retain55',V3_REPLICAS=str(r),V3_TRAIN_GRID=str(seed))
 launch(hook,n,True)



fields=['body_mass','body_inertia','body_ipos','body_subtreemass','body_invweight0','dof_invweight0']
def install75():
 import v2_runtime,warp as wp
 orig=v2_runtime.install
 def init(e,*args,**kw):
  for name in fields:
   f=getattr(e.wmodel,name);a=wp.to_torch(f)
   print(name,a.shape)
   if len(a)==1:setattr(e.wmodel,name,wp.from_torch(a.repeat(len(e.drive),*([1]*(a.ndim-1))),dtype=f.dtype))
  orig(e,*args,**kw)
 v2_runtime.install=init
def mass75(e,pars,mass,path):
 import copy,mujoco as mj,warp as wp
 m=copy.copy(e.mj);d=mj.MjData(m)
 assert m.nbody==8 and m.nu==0,(m.nbody,m.nu)
 vals,idx=np.unique(np.c_[mass,pars[:,:3]],axis=0,return_inverse=True)
 data={k:[] for k in fields}
 for v in vals:
  m.body_mass[1:]=e.mj.body_mass[1:]*v[:7]
  m.body_inertia[1:]=e.mj.body_inertia[1:]*v[:7,None]
  m.body_inertia[1]*=v[7]
  if v[0]>1 and abs(v[7]*v[0]-1)<1e-9:
   shift=v[8]*v[0]/(v[0]-1)
   m.body_inertia[1,1:]+=e.mj.body_mass[1]*(v[0]-1)/v[0]*shift**2
  m.body_ipos[1]=e.mj.body_ipos[1]+[v[8],0,v[9]]
  assert np.all(2*m.body_inertia[1:].max(1)<=m.body_inertia[1:].sum(1)+1e-7)
  mj.mj_setConst(m,d)
  for k in fields:data[k].append(getattr(m,k).copy())
 for k in fields:
  a=wp.to_torch(getattr(e.wmodel,k));x=np.asarray(data[k])[idx.ravel()]
  a.copy_(a.new_tensor(x).reshape_as(a))
 np.testing.assert_allclose(wp.to_torch(e.wmodel.body_subtreemass)[:,1].cpu().numpy(),mass@e.mj.body_mass[1:],rtol=1e-5)
 np.savez(path/'mass75.npz',mass=mass,pars=pars)

