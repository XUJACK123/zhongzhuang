import torch as T,os,numpy as np
legs=[37,38,40,41]
def eval86(a,v,i):
 if v in ('p2','n2','p1','n1','p5','n5'):a[:,legs]*=1+(.01 if v[0]=='p' else -.01)*float(v[1:])
 if v in ('rollp','rolln','pitchp','pitchn') and 29<=i<60:
  a[:,int(v.startswith('pitch'))]+=(.03 if v[-1]=='p' else -.03)/4
 if v=='age86' and i%7==0:a[:,43:46]=(a[:,43:46]+.2).clamp_max(.4)
 if v=='left':a[:,[40,41]]*=.98
 if v=='all86':
  a[:,legs]*=1.02
  if 29<=i<60:a[:,0]-=.005
  if i%9==0:a[:,43:46]=.4
class Sensor:
 def __init__(self,raw,lab,active,rng,task):
  self.task=task;self.last=None
  n=len(lab);x=raw.new_tensor
  amp=float(os.getenv('AMP86','.02'))
  shape=rng.integers(0,8,n)
  m=rng.choice([-1,1],n)*rng.choice([.5,1.,1.,1.],n)*amp
  g=np.repeat(m[:,None],4,1);g[shape==2,:2]=0;g[shape==3,2:]=0
  g[shape==4]=rng.uniform(-amp,amp,((shape==4).sum(),4))
  g[shape==5,::2]=0
  lanes=np.arange(n)%4
  if task=='electric':
   g[lanes==0]=0;shape[lanes!=3]=0
   g[lanes==1]=amp;g[lanes==2]=-amp
  if task=='pair':
   g[lanes%2==0]=0
   g[lanes%2==1]=-amp
  if task in ('imu','fusion'):g*=.3
  self.mask=active[:,None] & x(lanes[:,None]!=0).bool() if task!='pair' else active[:,None]
  self.g=x(g)*self.mask;self.shape=x(shape[:,None])
  self.imu=x(rng.choice([-1,1],(n,2))*rng.uniform(.005,.03,(n,2))/4)*self.mask
  self.hold=x(rng.integers(0,17,(n,1)))
  self.noise=x(rng.uniform(-.002,.002,(n,4)))*self.mask
  self.keep=x(rng.random((n,1))<.33).bool()
 def inject(self,raw,i):
  a=raw.clone()
  if self.task not in ('electric','imu','fusion','pair','unified','balance','robust'):return a
  g=self.g
  if self.task!='pair':
   g=T.where(self.shape==6,g*min(1.,i/55),g)
   g=T.where(self.shape==7,g*float(5<=i<38),g)
  a[:,legs]*=1+g
  if self.task not in ('electric','pair'):
   a[:,:2]+=self.imu*((29<=i<60)|self.keep)
   if self.last is not None:
    a[:,:2]=T.where((self.hold==i%17)&self.mask,self.last[:,:2],a[:,:2])
   if self.task!='imu':
    a[:,9:13]+=self.noise
    a[:,43:46]=T.where((self.hold==i%17)&self.mask,(a[:,43:46]+.2).clamp_max(.4),a[:,43:46])
  self.last=raw.clone()
  return a

