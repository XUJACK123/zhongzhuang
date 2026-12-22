import torch as T,json
def pos(v):return v.clamp(0,1)
def strict(s):
 return (s[:,1]>0)&(s[:,2]==0)&(s[:,3]>=80)&(s[:,4:6]==0).all(1)&(s[:,14]>0)&(s[:,6:8]<=8).all(1)&(s[:,8:10]>=.12).all(1)&(s[:,8:10].sum(1)>=.55)&(s[:,10:12].abs().amax(1)<=.13962634)&(s[:,12:14].abs().amax(1)<=.5)
class Reward:
 def __init__(self,s,l,x,tau=100):
  self.ranges=s.new_tensor(json.load(open('bands.json'))[str(tau)])
  self.dist=None;self.support=0
  self.ref=l;self.init=s[:,3];self.old=l;self.tau=tau
  self.best=s.new_zeros(len(s),4);self.spent=s.new_zeros(len(s),6)
  self.cap=s.new_tensor([.15,.25,.35,.35,.25,.15])
  self.nok=x*0;self.speed=x*0;self.previous_radius=x*0;self.stopped=x*0;self.was_free=x*0;self.moved=x*0
  self.x=x;self.v=x*0;self.err=x.abs();self.prev=s;self.age=x*0;self.stall=x*0;self.skid=x*0;self.lost=x*0;self.rad=x*0;self.recover=x*0
 def step(self,s,l,x,slip,radius,a,fail,xy=None):
  h=s[:,3];low=s[:,8:10].amin(1);load=s[:,8:10].sum(1)
  free=(s[:,4:6]==0).all(1)
  self.v=.7*self.v+.3*(x-self.x)
  blend=pos(load/.55)*pos(low/.12)*(.25+.75*free)
  err=(x+self.v*(self.tau/10)).abs()
  moving=(self.old-l).amin(1)>.00025
  rise=h-self.prev[:,3]>.2
  self.stall=(self.stall+1)*(~moving&~rise&(h<65))
  self.skid=(self.skid+1)*((slip>.7)&(s[:,8:10]>.06)).any(1)
  self.lost=(self.lost+1)*((low<.08)&free)
  prog=(self.ref-l).amin(1)
  vals=T.stack([pos(prog/.025),pos(prog/.17),pos(low/.32)*pos(load/.8)*free,pos((h-self.init)/100)*blend],1)
  delta=(vals-self.best).clamp_min(0);self.best=T.maximum(self.best,vals)
  self.support=(self.support+1)*((self.skid==0)&(low>.1)&(moving|rise|free))
  rec=(self.support>=10)&((self.recover>0)&(moving|rise)&(self.skid==0)&(low>.1))
  self.recover=T.where(rec,0.,T.where((self.stall>5)|(self.skid>3)|(self.lost>2),20.,(self.recover-1).clamp_min(0)))
  ok=strict(s)&~fail
  vel=(radius-self.previous_radius).abs()*100 if xy is None else (xy-getattr(self,'lastxy',xy)).norm(dim=1)*100
  self.lastxy=xy;self.previous_radius=radius
  sm=.85*self.speed+.15*vel
  brake=pos((self.speed-sm)/.035)*pos((self.speed-.15)/.2)
  angular=pos((self.prev[:,12:14].norm(dim=1)-s[:,12:14].norm(dim=1))/.2)
  self.speed=sm
  self.nok=(self.nok+1)*ok
  self.moved=T.maximum(self.moved,prog)
  unload=free&(self.was_free==0)&(low>.09)
  self.was_free=T.maximum(self.was_free,free.float())
  bands=self.ranges[(h>20).long()+(h>45).long()+(h>75).long()]
  dist=((T.stack([err,sm,s[:,13].abs()],1)/bands-1).clamp(0,4)).mean(1)
  cd=dist*0 if self.dist is None else (self.dist-dist).clamp(-1,1)
  self.dist=dist
  scale=pos(load/.55)*(.35+.65*free)*pos((h+15)/45)
  gains=T.stack([.003*pos(delta[:,0]*40),.004*pos(delta[:,1]*100),.005*pos(delta[:,2]*40)+.004*unload,.005*pos(delta[:,3]*80)*blend,(.004*pos(cd)*scale+.004*brake*(h>35)*blend+.004*angular*(h>70)*blend)*(~ok),.003*rec.float()],1)
  gains=T.minimum(gains,self.cap-self.spent);self.spent+=gains
  wrong=(l[:,0]-l[:,1]).abs()
  pen=T.stack([.003*pos((self.stall-5)/10),.004*pos((self.skid-3)/9),.005*pos(self.lost/6),.004*pos(-cd)*scale,.004*pos((s[:,13].abs()-self.prev[:,13].abs())/.25)*free*pos((s[:,11].abs()-.14)/.4),.003*pos((wrong-.025)/.07),.004*pos((radius-self.rad)/.004)*pos((sm-.25)/.55)*pos((radius-.06)/.15)*(h>65),.003*(a.abs().amax(1)>.96)*pos((self.stall-3)/8)],1)
  # Penalize sustained outward drift before reaching the travel limit. No new positive budget.
  outward=((radius-self.rad)*100).clamp(0,1)
  self.out90=.94*getattr(self,'out90',outward*0)+.06*outward
  self.cost90=.0035*pos((self.out90-.012)/.085)*pos((radius-.055)/.15)*free*(h>75)*pos(low/.12)
  self.x=x;self.err=err;self.old=l;self.rad=radius;self.prev=s
  stage=T.where(prog<.012,0,1);stage=T.where(free,2,stage);stage=T.where(free&(low>.1),3,stage);stage=T.where(free&(h>45),4,stage);stage=T.where(free&(h>=80),5,stage);stage=T.where(ok,6,stage)
  self.legacy=stage
  phase=T.where(self.moved<.004,0,1)
  phase=T.where((free|(load>.35))&(self.moved>.012),2,phase)
  phase=T.where((free&(h>35))|((h-self.init>12)&rise&(load>.2)),3,phase)
  phase=T.where((h>=75)&free,4,phase)
  phase=T.where(self.nok>=30,5,phase)
  phase=T.where((~ok)&((self.skid>6)|(self.lost>=3)|(self.stall>=11)|rec|fail),6,phase)
  self.phase=phase
  return .01*ok+gains.sum(1)-pen.sum(1)-.25*fail-self.cost90,stage
