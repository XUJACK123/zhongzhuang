from student91 import *
from reward90r import strict
from actor85 import Teacher
is_teacher=False
load85=model
class Reward:
 def __init__(self,s,l,x,tau):
  self.best=s.new_zeros(len(s),4);self.spent=self.best[:,:3].clone();self.h=s[:,3];self.prev=s;self.rad=x*0;self.lost=x*0;self.skid=x*0;self.cost=x*0;self.origin=l
 def step(self,s,l,x,slip,radius,a,fail,xy):
  free=(s[:,4:6]==0).all(1);low=s[:,8:10].amin(1);loaded=low>.1
  ok=strict(s)&~fail
  vel=(xy-getattr(self,'xy',xy)).norm(dim=1)*100;self.xy=xy
  h=s[:,3];self.skid=(self.skid+1)*((slip>.7)&(s[:,8:10]>.06)).any(1)
  self.lost=(self.lost+1)*(free&~loaded)
  progress=t.stack([(h-self.h)/100,1-s[:,10:12].norm(dim=1),low/.30,free.float()*loaded*(h-self.h)/100],1).clamp(0,1)
  delta=((progress-self.best)*40).clamp(0,1);self.best=t.maximum(progress,self.best)
  speed=vel+s[:,12:14].norm(dim=1)*.2
  benefit=(self.cost-speed).clamp(0,.2)*5*free*loaded;self.cost=speed
  r=t.stack([.003*delta[:,:2].sum(1),.004*delta[:,2:].sum(1),.004*benefit],1)
  r=t.minimum(r,.5-self.spent);self.spent+=r
  penalty=.004*((self.skid>4).float()+(self.lost>4)+((radius>self.rad+.002)&(h>60)&(radius>.10)))
  penalty+=.002*((a-getattr(self,'prev_a',a)).square().mean(1)*5+.5*(a.abs().amax(1)>.98)*(vel<.01)).clamp(0,1)
  self.prev_a=a;self.rad=radius
  self.nok=(getattr(self,'nok',0)+1)*ok
  phase=((self.origin-l).amin(1)>.005).long()
  for k,condition in enumerate([free,free&(h>35),free&(h>=75),self.nok>=30,(self.skid>4)|(self.lost>4)|fail],2):phase=t.where(condition,k,phase)
  self.phase=phase
  return .01*ok+r.sum(1)-penalty-.25*fail,phase
class Trainer:
 @t.inference_mode(False)
 def __init__(self,dev,work,f):
  self.p=model(f,dev);self.work=work;self.parent=f;self.start=time.monotonic()
  self.sd=float(os.getenv('SD91','.006'));self.factor=t.eye(6,device=dev)
  self.buf=[];self.priv=[];self.log={'eligible':0};self.stats=[]
  self.ck=t.load(f,map_location=dev,weights_only=True)
  self.total=self.ck.get('updates',0);self.elapsed0=self.ck.get('elapsed',0.)
  self.last=self.total;self.next=300
 def elapsed(self):return time.monotonic()-self.start
 @t.inference_mode(False)
 @t.enable_grad()
 def update(self,nx,lab,focus):
  H,U,M,R,D,A,PH,S,V=[t.stack(k).clone() for k in zip(*self.buf)]
  Z=t.stack(self.priv).clone();self.buf.clear();self.priv.clear()
  if not A.any():return
  N=H.shape[1];idx=A.flatten().nonzero().flatten()
  C=t.cat([H[:,:,-1],Z,V],2)
  if not hasattr(self,'crit'):
   self.crit=net(C.size(-1),128,64,1).to(H.device)
   self.opt=t.optim.Adam([{'params':self.p.actor.parameters(),'lr':1e-5},{'params':self.crit.parameters(),'lr':.0003}],eps=1e-5)
   self.vo=t.optim.Adam(self.p.speed.parameters(),lr=1e-5)
   if 'critic' in self.ck:
    self.crit.load_state_dict(self.ck['critic']);self.opt.load_state_dict(self.ck['opt']);self.vo.load_state_dict(self.ck['vo'])
  with t.no_grad():
   value=self.crit(C).squeeze(-1)
   nxt=t.zeros_like(value[-1]) if nx is None else self.crit(nx.clone()).flatten()
   adv=t.zeros_like(R);g=0.
   for i in reversed(range(len(R))):
    keep=.997*(~D[i]);g=(R[i]-value[i]+keep*(nxt+.95*g))*A[i];adv[i]=g;nxt=value[i]
   ret=(adv+value).flatten();adv=adv.flatten();adv=(adv-adv[idx].mean())/adv[idx].std(unbiased=False).clamp_min(.001)
   ph=PH.flatten();counts=t.bincount(ph[idx],minlength=7);wt=t.ones_like(adv)
   wt[ph==5]=min(1,float((len(idx)-counts[5])*.25/counts[5].clamp_min(1)))
   wt=wt/wt[idx].mean().clamp_min(.01)
   wt=wt.clamp_max(4)
  H,U,M,S,C,V=[x.flatten(0,1) for x in (H,U,M,S,C,V)]
  maxkl=0;gn=0
  for ep in range(4):
   for ix in idx[t.randperm(len(idx),device=idx.device)].split(16384):
    mu,_=self.p(H[ix]);sig=S[ix];delta=(mu-M[ix])/sig
    kl=delta.square().sum(1).mean()*.5
    maxkl=max(maxkl,float(kl.detach()))
    if kl.detach()>.015:break
    ratio=((delta*((U[ix]-M[ix])/sig)-.5*delta.square()).sum(1)).clamp(-10,10).exp()
    pg=-t.minimum(ratio*adv[ix],ratio.clamp(.85,1.15)*adv[ix])
    vl=(self.crit(C[ix]).flatten()-ret[ix]).square()
    loss=((pg+.5*vl)*wt[ix]).mean()
    self.opt.zero_grad(set_to_none=True);loss.backward()
    gn=float(nn.utils.clip_grad_norm_(self.p.actor.parameters(),.5,error_if_nonfinite=True))
    nn.utils.clip_grad_norm_(self.crit.parameters(),.5,error_if_nonfinite=True)
    self.opt.step();self.total+=1
   if maxkl>.015:break
  j=idx[::max(1,len(idx)//8192)]
  sl=nn.functional.smooth_l1_loss(self.p.speed(H[j].flatten(1)),V[j])
  self.vo.zero_grad();sl.backward();nn.utils.clip_grad_norm_(self.p.speed.parameters(),.5,error_if_nonfinite=True);self.vo.step()
  if maxkl>.015:self.opt.param_groups[0]['lr']=max(1e-7,self.opt.param_groups[0]['lr']*.7)
  self.log['eligible']+=len(idx)
  self.stats.append(dict(n=len(idx),counts=counts.tolist(),weighted=t.bincount(ph[idx],weights=wt[idx],minlength=7).tolist(),kl=maxkl,grad=gn,steps=self.total,vl=float(vl.detach().mean()),speed=float(sl.detach()),lr=self.opt.param_groups[0]['lr'],tasks={k:int(A[:,lab==k].sum()) for k in np.unique(lab)}))
  if self.elapsed()>=self.next:self.save(False);self.next+=300
 def save(self,final):
  if self.last==self.total:return
  self.last=self.total
  path=self.work+'_'+str(self.total)+'.pt'
  atomic(dict(v91=self.p.state_dict(),critic=self.crit.state_dict(),opt=self.opt.state_dict(),vo=self.vo.state_dict(),updates=self.total,elapsed=self.elapsed0+self.elapsed(),parent=self.parent,rng=t.get_rng_state(),gpu=t.cuda.get_rng_state()),path)
  replay(path);write(self.work+'_stats',dict(file=path,stats=self.stats));event(stage=self.work,file=path,updates=self.total,seconds=self.elapsed())
