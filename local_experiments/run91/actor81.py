import torch as T,numpy as np, json,hashlib
from torch import nn
from pathlib import Path as P
def read(k):return json.loads(P(k+'.json').read_text())
def write(k,v):
 p=P(k+'.json');tmp=p.with_suffix('.tmp')
 tmp.write_text(json.dumps(v,ensure_ascii=False,indent=2,allow_nan=False));tmp.replace(p)
def sha(f):return hashlib.sha256(P(f).read_bytes()).hexdigest()
def hist(x):
 return T.cat([x[:,:1].expand(-1,4,-1),x],1).unfold(1,5,1).transpose(-1,-2).flatten(2)
class Policy81(nn.Module):
 def __init__(self):
  super().__init__()
  self.register_buffer('mean',T.zeros(46));self.register_buffer('std',T.ones(46))
  self.encoder=nn.Sequential(nn.Linear(230,128),nn.SiLU(),nn.Linear(128,64),nn.SiLU())
  self.frame=nn.Sequential(nn.Linear(46,64),nn.SiLU())
  self.gru=nn.GRU(64,64,batch_first=True)
  self.actor=nn.Sequential(nn.Linear(128,128),nn.SiLU(),nn.Linear(128,64),nn.SiLU(),nn.Linear(64,6))
 def normalize(self,x):return ((x-self.mean)/self.std).clamp(-8,8)
 def forward(self,h,m=None):
  h=self.normalize(h.unflatten(-1,(5,46)))
  z,state=self.gru(self.frame(h[:,:,-1]),m)
  f=T.cat((self.encoder(h.flatten(-2)),z),-1)
  return self.actor(f),state,f
 def step(self,x,s=None):
  h,m=(x[:,None].expand(-1,5,-1),None) if s is None else (T.cat([s[0][:,1:],x[:,None]],1),s[1])
  u,m,f=self(h.flatten(1)[:,None],m)
  return u[:,0],(h,m),f[:,0]
def load81(f,device='cpu'):
 p=Policy81();p.load_state_dict(T.load(f,map_location='cpu',weights_only=True)['policy81'])
 return p.to(device).eval()
def save81(f,p,**kw):
 tmp=P(f).with_suffix('.tmp')
 T.save(dict(policy81=p.state_dict(),**kw),tmp);tmp.replace(f)
if __name__=='__main__':
 T.manual_seed(10);p=Policy81();x=T.randn(3,99,46);y=p(hist(x))[0];s=None
 for i in range(x.size(1)):
  u,s,_=p.step(x[:,i],s)
  T.testing.assert_close(u,y[:,i],atol=1e-6,rtol=1e-5)
 y.square().mean().backward()
 assert all(v.grad.norm()>0 for v in p.parameters())
 write('architecture',dict(parameters=sum(a.numel() for a in p.parameters()),net=str(p),actor_input='46 board values; first frame repeated 5 times; zero GRU reset',output='6 tanh, no old policy',sequence_parity=True,gradient=True))

