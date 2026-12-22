from actor81 import *
class Grouped(Policy81):
 # Component encoders all consume the causal five-frame input, the GRU sees the fused embedding.
 def __init__(self):
  super().__init__()
  self.cols=[[0,1,2,3,4,5,27,28,29,30],list(range(9,19))+[25,26],list(range(6,9))+list(range(19,25))+list(range(31,46))]
  assert sorted(sum(self.cols,[]))==list(range(46))
  self.encoder=nn.ModuleList(nn.Sequential(nn.Linear(5*len(c),n),nn.SiLU()) for c,n in zip(self.cols,[32,64,32]))
  self.frame=nn.Sequential(nn.Linear(128,128),nn.SiLU())
  self.gru=nn.GRU(128,64,batch_first=True)
 def forward(self,h,m=None):
  x=self.normalize(h.unflatten(-1,(5,46)))
  f=self.frame(T.cat([e(x[...,c].flatten(-2)) for e,c in zip(self.encoder,self.cols)],-1))
  z,state=self.gru(f,m)
  u=T.cat([f[:,:,:64],z],-1)
  return self.actor(u),state,u
def load81(f,device='cpu'):
 a=T.load(f,map_location='cpu',weights_only=True)['policy81']
 p=Grouped() if 'encoder.0.0.weight' in a else Policy81()
 p.load_state_dict(a)
 return p.to(device).eval()

