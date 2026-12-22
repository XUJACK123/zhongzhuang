from net86 import *
import os
class Teacher(Policy81):
 def __init__(self):
  super().__init__()
  self.priv=nn.Sequential(nn.Linear(41,128),nn.SiLU(),nn.Linear(128,128))
  nn.init.zeros_(self.priv[-1].weight);nn.init.zeros_(self.priv[-1].bias)
 def forward(self,h,m=None,z=None):
  u,mem,f=super().forward(h,m)
  if z is None:return u,mem,f
  return self.actor(f+self.priv(z)),mem,f
 def privileged_step(self,x,s,z):
  h,m=(x[:,None].expand(-1,5,-1),None) if s is None else (T.cat([s[0][:,1:],x[:,None]],1),s[1])
  u,m,f=self(h.flatten(1)[:,None],m,z[:,None])
  return u[:,0],(h,m),f[:,0]
def load85(f,device,force=False):
 a=T.load(f,map_location='cpu',weights_only=True)['policy81']
 if force or 'priv.0.weight' in a:
  p=Teacher()
  d=p.load_state_dict(a,strict=False)
  assert all(k.startswith('priv.') for k in d.missing_keys) and not d.unexpected_keys
  return p.to(device).eval()
 return load81(f,device)
class Null:
 ids=[]
 def state(self):return {}
 def restore(self,a):pass
 def test(self,a):return {}

