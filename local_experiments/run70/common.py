from pathlib import Path
import sys,os,json,numpy as np
out=Path(__file__).resolve().parent
here=out.parent
root=here/'candidate63'
sys.path.insert(0,str(root))
p=here/'field63/trial_1214_01'
control=json.loads((p/'control63.json').read_text())['samples']
q=np.array(control[0]['q'])
g=control[0]['gravity']
pose=np.r_[np.arctan2(-g[1],-g[2]),np.arcsin(g[0]),q[[0,1,3,4]]]
truth=np.array([r['q'] for r in control[5:]])
cmd=np.array([r['torque'] for r in control[5:80]])[:,[4,3,0,1,5,2]]
def launch(fn,n,train=False):
 sys.argv=['reproduce.py','development']
 os.environ.update(V3_COUNT=str(n),V3_ENV='N')
 if not train:os.environ['V3_TEST52']='offline70'
 code=(root/'reproduce.py').read_text().replace('from evaluation.development import run_development','from evaluation import development,test52\n            fn(development,test52)\n            from evaluation.development import run_development')
 env={'__file__':str(root/'reproduce.py'),'__name__':'__main__','fn':fn}
 exec(compile(code,env['__file__'],'exec'),env)
def moves(q):
 sign=np.array([1.,-1.])
 back=q[...,[0,3]]*sign
 b=q[...,[1,4]]*sign+np.pi/2
 front=back+2*np.arctan2(np.sin(b),.84+np.cos(b))
 r=np.stack([-front[...,0],-back[...,0],-front[...,1],-back[...,1],-q[...,1],q[...,4]],-1)
 return (r-r[...,0:1,:])*1000
def metrics(x,y):
 d=moves(x);r=moves(y)
 a=np.abs(d[...,1:4:2])>1.5
 b=a[:,:-2]&a[:,1:-1]&a[:,2:]
 starts=np.where(b.any(1),b.argmax(1)*2,152)
 return np.c_[np.mean((d[:,:,:4]-r[...,:4])**2,(1,2))**.5,d[:,-1],starts]
# Multipliers relative to N for hip and knee friction, preload in Nm, belly, motor gain, spring.
N=[1,1,1,1,0,1,1,1]
def apply(e,sim,pars):
 import warp as wp,torch
 a=e.drive.new_tensor(np.array(pars))
 f=wp.to_torch(e.wmodel.dof_frictionloss)
 f[:,[6,9]]*=a[:,:2]
 e.v2_mu.mul_(a[:,2:4])
 b=e.plant.contact
 e.plant.contact_threshold=e.plant.contact_threshold-a[:,4:5]/(b['normal_stiffness_n_m']*b['normal_arm_m']**2)
 wp.to_torch(e.wmodel.geom_friction)[:,list(sim.ctx.belly),0]*=a[:,5:6]
 e.v2_response.gain[:,:4]*=a[:,6:7]
 e.spring_force_scale.mul_(a[:,7].reshape(-1,*([1]*(e.spring_force_scale.ndim-1))))
def forced(ep,sim,rows,V,work,initial,tape):
 import torch
 from evaluation.ablation_eval import MAPPING
 from training.ppo.world import World
 e=ep.env.e
 orig=e._reported_positions
 x0=orig(e.qpos[:,7:]).clone()
 correction=x0.new_tensor(initial)-x0
 correction[:,2::3]=0
 e._reported_positions=lambda x:orig(x)+correction
 e.observer.last_q.copy_(x0+correction)
 w=World(ep,sim,rows,V,MAPPING,steps=16)
 u=e.drive.new_tensor(tape)
 ticks=[]
 def drive(cmd,rate):
  j=w.j;w.j+=1
  ticks.append(torch.cat([w.dev.q,e.rollout_omega,e.qpos[:,7:]],1))
  v=u[:,min(j,74)]
  return w.base(v,rate)
 w.drive.step=drive
 for _ in range(16): w.advance(e.drive.new_zeros(e.drive.shape))
 return torch.stack(ticks,1)[:,:76].cpu().numpy()

def stiction(e,settings):
 import torch,warp as wp
 loss=wp.to_torch(e.wmodel.dof_frictionloss)
 base=loss[:,[6,9]].clone()
 a=e.drive.new_tensor(settings)
 extra=a[:,:2];speed=a[:,2:3]
 orig=e.plant.effort
 def effort(x,v,*args,**kwargs):
  loss[:,[6,9]]=base+extra*torch.exp(-(v[:,[0,3]]/speed).square())
  return orig(x,v,*args,**kwargs)
 e.plant.effort=effort
def check(e):
 import torch
 from simulation.controller.async_feedback import shafts
 from coordination_target_control import motor_to_joint
 from shared_drive import source_axis_speed
 from simulation.controller.observer import joints
 port=e.wheel_plant.hero_port()
 X=e.qpos[:,7:].clone()
 X[:,1::3]=torch.linspace(2.55,4.23,len(X),device=X.device)[:,None]*X.new_tensor([-1,1])
 v=torch.randn_like(X)
 u=torch.randn_like(X)*.1
 y=port.convert_out(u,X)
 joint=motor_to_joint(y,e.plant.linkage(X),e.plant.sign)
 dl,da,dh=port.terms(X)
 rates=source_axis_speed(v,dl,da,port.hs,dh)
 back=port.convert_in(y,X)
 powerr=((joint*v).sum(1)-(u*rates).sum(1)).abs()
 xt=joints(shafts(X),v)[0]
 print('energy,reverse,positions',powerr.max().item(),abs(back-u).amax(0),port.caps,dl.abs().min(),abs(xt-X).max().item())
 print('cfg',e.mj.dof_solref[6:],e.mj.dof_solimp[6:],e.plant.contact_threshold[0],port.hs,port.ks)

def rigid(e):
 import warp as wp
 sr=wp.to_torch(e.wmodel.dof_solref)
 si=wp.to_torch(e.wmodel.dof_solimp)
 print('shape',sr.shape,si.shape)
 sr[:,[6,9],0]=.002
 si[:,[6,9],:2]=.995

def materialize():
 import v2_runtime,warp as wp
 orig=v2_runtime.install
 def before(e,*args,**kwargs):
  for name in ('dof_solref','dof_solimp'):
   field=getattr(e.wmodel,name)
   a=wp.to_torch(field)
   if len(a)==1:setattr(e.wmodel,name,wp.from_torch(a.repeat(len(e.drive),1,1),dtype=field.dtype))
  orig(e,*args,**kwargs)
 v2_runtime.install=before
def dynamic(e,sim,defs):
 import torch,warp as wp
 pars,law,enc=map(list,zip(*defs))
 apply(e,sim,pars)
 e.encoder_deflection_scale.mul_(e.drive.new_tensor(np.asarray(enc)))
 x=e.drive.new_tensor(np.asarray(law))
 mask=(x[:,0]>0).nonzero().flatten()
 sr=wp.to_torch(e.wmodel.dof_solref)
 si=wp.to_torch(e.wmodel.dof_solimp)
 assert len(sr)==len(si)==len(law)
 for j in [6,9]:
  sr[mask,j,0]=.002
  si[mask,j,:2]=.995
 loss=wp.to_torch(e.wmodel.dof_frictionloss)
 base=loss[:,[6,9]].clone()
 extra=x[:,:1];speed=x[:,1:2];threshold=x[:,2:];distance=.005
 orig=e.plant.effort
 adhesion=torch.ones_like(base)
 def effort(q,v,*args,**kwargs):
  vabs=v[:,[0,3]].abs()
  drive=e.v2_response.endpoint[:,[3,1]].abs()
  yield_rate=((drive/threshold-1).clamp(0,3)*600)
  sliding=vabs/distance+yield_rate
  relax=1.5*torch.exp(-(vabs/.015).square())
  coeff=(relax+sliding).clamp_min(1e-9)
  adhesion.lerp_(relax/coeff,-torch.expm1(-.002*coeff))
  loss[:,[6,9]]=base+extra*adhesion*torch.exp(-(vabs/speed).square())
  return orig(q,v,*args,**kwargs)
 e.plant.effort=effort

