import torch as t,numpy as np,os,time,json
from torch import nn
from pathlib import Path as P
from actor81 import read,write,sha
def body(v,q):
 u=q[...,1:];c=2*t.linalg.cross(u,v)
 return v-q[...,:1]*c+t.linalg.cross(u,c)
def net(*dims):
 layers=[]
 for a,b in zip(dims,dims[1:]):layers.extend([nn.Linear(a,b),nn.ELU()])
 return nn.Sequential(*layers[:-1])
class Student(nn.Module):
 def __init__(self):
  super().__init__()
  self.register_buffer('avg',t.zeros(25));self.register_buffer('std',t.ones(25))
  self.speed=net(125,128,64,3)
  self.actor=net(28,128,64,32,6)
 def features(self,x):
  return ((x[...,:25]-self.avg)/self.std).clamp(-8,8)
 def forward(self,h,truth=None,zero=False):
  v=self.speed(h.flatten(-2))
  a=self.actor(t.cat([h[...,-1,:],(v.detach() if truth is None else truth)*(0 if zero else 1)],-1))
  return a,v
 def step(self,x,s=None,truth=None,zero=False):
  f=self.features(x)
  h=f[:,None].expand(-1,5,-1) if s is None else t.cat([s[0][:,1:],f[:,None]],1)
  a,v=self(h,truth,zero)
  return a,(h,v),v
def model(f,device):
 from actor85 import load85
 ck=t.load(f,map_location='cpu',weights_only=True)
 if 'v91' not in ck:return load85(f,device)
 p=Student();p.load_state_dict(ck['v91']);return p.to(device).eval()
def atomic(d,path):
 temp=P(str(path)+'.partial');t.save(d,temp);temp.replace(path)
def event(**kw):
 with open('events91.jsonl','a') as fp:print(json.dumps(dict(time=time.time(),**kw)),file=fp)
def first(ticks,delta):
 x=np.max(abs(delta)/[31,31,2]*1,axis=1) if delta.shape[1]==3 else np.max(abs(delta)/[31,31,2,31,31,2],axis=1)
 bins=np.unique(ticks//10)
 good={int(i) for i in bins if (x[ticks//10==i]>.005).mean()>=.5}
 return next((10*i for i in sorted(good) if {i+1,i+2}<=good),None)
@t.no_grad()
def replay(f):
 import real81 as r
 p=model(f,'cpu');base=model('research_best.pt','cpu')
 out={};P('real91').mkdir(exist_ok=True)
 for k in r.keys:
  x,tt,tm,q,a,b,ix=r.record(k)
  def pred(m):
   st=None;Y=[];V=[]
   for u in x[0]:
    z,st,v=m.step(u[None],st);Y.append(z[0].tanh());V.append(v[0])
   return t.stack(Y).numpy(),t.stack(V).numpy()
  y,v=pred(p);old,_=pred(base)
  orig=r.send(a,q,tm);req=r.send(y[ix],q,tm);ref=r.send(old[ix],q,tm)
  d=req-ref;den=np.array([31,31,2,31,31,2])
  assert np.isfinite(req).all() and np.max(abs(orig-b))<.01
  diff=np.abs(x[0,1:,19:25].numpy()-a[np.searchsorted(tm,tt[:-1],side='right')-1])
  z=dict(n=len(tt),ticks=len(tm),max_recalc_error=float(np.max(abs(orig-b))),last_action_error=float(diff.max()),first_vs_v87=first(tm,d),first_vs_record=first(tm,req-b),sat=(abs(req)>=den*.999).mean(0).tolist(),windows={})
  for lo,hi in zip([0,100,250,400,550],[100,250,400,550,800]):
   j=(tm>=lo)&(tm<hi)
   z['windows'][lo]=dict(mean=d[j].mean(0).tolist(),rms=np.sqrt((d[j]**2).mean(0)).tolist(),peak=abs(d[j]).max(0).tolist(),percent=(100*abs(d[j]).mean(0)/den).tolist())
  np.savez('real91/'+P(f).stem+'_'+k,tm=tm,tt=tt,action=y,estimated=v,request=req,v87=ref,actual=b,can_reconstructed=r.pack(req))
  out[k]=z
 assert sum(d['n'] for d in out.values())==211
 write('real91/'+P(f).stem,dict(hash=sha(f),records=out,direction='requires paired physical evidence'))
if __name__=='__main__':
 import sys
 replay(sys.argv[1])
