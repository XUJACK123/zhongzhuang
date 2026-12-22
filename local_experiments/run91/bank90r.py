import torch as T,numpy as np,os
from actor81 import hist,sha
class Preserve:
 def __init__(self,p,dev,state):
  self.p=p
  self.digest=sha('bank90r.npz')
  with np.load('bank90r.npz') as b:
   self.pool={k:T.tensor(b[k],device=dev,dtype=T.float32) for k in b.files}
  self.opt=T.optim.Adam(p.parameters(),lr=1.5e-7,eps=1e-6)
  self.n=0
  if state:
   assert state['hash']==self.digest
   self.opt.load_state_dict(state['opt']);self.n=state['n']
  self.mode=os.getenv('LESSON90','hold')
 def state(self):return {'hash':self.digest,'opt':self.opt.state_dict(),'n':self.n,'lesson':self.mode}
 @T.enable_grad()
 def step(self,count):
  losses=[]
  for j in range(count):
   v=self.pool['stable']
   z=v[T.randint(len(v),(16,),device=v.device)]
   start=int(T.randint(500 if j%2==0 else 0,928 if j%2==0 else 350,(1,)))
   x=hist(z[:,:,6:])
   with T.no_grad():mem=self.p(x[:,:start])[1] if start else None
   y=self.p(x[:,start:start+70],mem)[0].tanh()
   loss=(y-z[:,start:start+70,:6]).square().mean()
   def early(key,a,b):
    w=self.pool[key];u=w[T.randint(len(w),(12,),device=v.device)]
    return (self.p(hist(u[:,:b,6:]))[0][:,a:b].tanh()-u[:,a:b,:6]).square().mean()
   keep=early('control',0,70)
   use=self.mode in ('teach','joint') and len(self.pool['rescued'])>=12
   hard=early('rescued',12,36) if use else loss*0
   obj=loss*.55+keep*.45+hard*(.10 if self.mode=='teach' else .04)
   self.opt.zero_grad(set_to_none=True)
   (obj*100000).backward()
   norm=T.nn.utils.clip_grad_norm_(self.p.parameters(),.5,error_if_nonfinite=True)
   self.opt.step();self.n+=1
   losses.append(T.stack([loss.detach(),keep.detach(),hard.detach(),norm]))
  self.opt.zero_grad(set_to_none=True)
  return dict(mode=self.mode,used_teacher=use,updates=count,total=self.n,stable_control_hard_grad=T.stack(losses).mean(0).tolist())
