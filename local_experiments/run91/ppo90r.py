from actor85 import *
is_teacher=bool(os.getenv('TEACH85'))
import os,sys,time,subprocess
if not is_teacher and os.getenv('TRAIN81') and os.getenv('RATIO84')!='0':from tutor86 import Tutor
from reward90r import Reward
from bank90r import Preserve
from collections import Counter

def weights(ph,use,special,high):
 # iterative proportional fitting on the joint distribution, trim globally without replication
 task=os.getenv('TASK81')
 target=np.array([20,25,15,10,10,10,10] if task in ('sides','weak','fold','combined') else [5,10,20,20,15,20,10] if task in ('support','lift','brake','stand','chain','unload') else [10,15,20,20,15,10,10])/100.
 cell=ph*2+special[:,None].long()
 num=T.bincount(cell[use],minlength=14).reshape(7,2).cpu().numpy()
 a=num.astype(float)
 for _ in range(40):
  a*=target[:,None]/a.sum(1,keepdims=True).clip(1e-10)
  a*=(np.array([.18,.82]) if is_teacher else np.array([.55,.45]))/a.sum(0,keepdims=True).clip(1e-10)
 den=a/num.clip(1)
 w=ph.new_tensor(den.ravel()*min(4/den.max(),use.sum().item()),dtype=T.float32)[cell]*use
 assert w.max()<=4.00001 and w.sum()>0
 return w
class Trainer:
 @T.inference_mode(False)
 @T.enable_grad()
 def __init__(self,dev,tag,file):
  self.work=P(tag);self.work.mkdir(exist_ok=True)
  self.p=load85(file,dev,is_teacher).train()
  self.anchor=load81('student10.pt',dev).requires_grad_(False)
  self.c=nn.Sequential(nn.Linear(151,96),nn.SiLU(),nn.Linear(96,64),nn.SiLU(),nn.Linear(64,1)).to(dev)
  self.sd=float(os.getenv('SD82','.006'));self.lr=float(os.getenv('LR82','2e-6'))
  self.opt=T.optim.Adam([dict(params=m.parameters(),lr=l) for m,l in [(self.p.actor,self.lr),(self.p.encoder,self.lr*.5),(self.p.frame,self.lr*.5),(self.p.gru,self.lr*1.5),(self.c,2e-4)]+([(self.p.priv,self.lr*5)] if is_teacher else [])],eps=1e-5)
  self.motion=nn.Linear(128,56).to(dev)
  if not is_teacher:self.opt.add_param_group(dict(params=self.motion.parameters(),lr=.0002))
  self.elapsed0=0.;self.saved=0;self.jobs=[];self.buf=[];self.ref=[]
  self.tutor=Null() if is_teacher or os.getenv('RATIO84')=='0' else Tutor(self.p,dev)
  self.parent=file
  self.data_version=getattr(self.tutor,'version','none')
  self.inherited=0.;self.total_steps=0;self.total_frames=0;self.mult=1.
  self.priv=[]
  a=T.load(file,map_location=dev,weights_only=True)
  if a.get('version')==89:self.inherited=a['student_seconds']
  if a.get('version')==86:
   self.tutor.restore(a['tutor85']);self.inherited=a['student_seconds']
   if 'critic85' in a:
    if not is_teacher:self.motion.load_state_dict(a['motion'])
    self.c.load_state_dict(a['critic85']);self.opt.load_state_dict(a['opt'])
    self.total_steps=a['updates'];self.total_frames=a['frames'];self.mult=a['mult']
    T.set_rng_state(a['cpu_rng'].cpu());T.cuda.set_rng_state(a['gpu_rng'].cpu())
    if a['stage']==tag:
     self.elapsed0=a['elapsed'];self.inherited-=self.elapsed0;self.saved=a['saved']
  if a.get('version')==86 and 'critic85' not in a:
   self.total_steps=a.get('updates',0)
  self.lr*=min(1.,self.mult)
  if os.getenv('REC90'):self.lr=min(self.lr,2.5e-7)
  for g,v in zip(self.opt.param_groups,[1.,.5,.5,1.6]):g['lr']=self.lr*v
  if is_teacher:self.opt.param_groups[-1]['lr']=self.lr*5
  self.c_before=[p.detach().clone() for p in self.c.parameters()]
  self.preserve=Preserve(self.p,dev,a.get('preserve90'))
  self.orig={n:a.detach().clone() for n,a in self.p.named_parameters()}
  self.start=time.monotonic()
  self.factor=T.tensor(np.load('cov.npy') if os.getenv('JOINT83')=='1' else np.eye(6),device=dev,dtype=T.float32)
  self.inv=T.linalg.inv(self.factor)
  self.prior=[json.loads(x) for x in (self.work/'epochs.jsonl').read_text().splitlines()] if (self.work/'epochs.jsonl').exists() else []
  self.config={k:v for k,v in os.environ.items() if k.endswith(('79','81','82','83','84','85','86'))}
 def stamp(self):
  return dict(version=86,preserve90=self.preserve.state(),motion=self.motion.state_dict(),critic85=self.c.state_dict(),tutor85=self.tutor.state(),parent=self.parent,bank86=self.data_version,student_seconds=self.inherited+self.elapsed(),mult=self.mult,stage=str(self.work),opt=self.opt.state_dict(),cpu_rng=T.get_rng_state(),gpu_rng=T.cuda.get_rng_state(),config=self.config,cov=self.factor,updates=self.total_steps+self.log['steps'],frames=self.total_frames+self.log['raw'],saved=self.saved,elapsed=self.elapsed())
 def elapsed(self):return self.elapsed0+time.monotonic()-self.start
 def checkpoint(self):
  t=self.elapsed()
  if t>=300*(self.saved+1) and self.saved<int(os.getenv('SAVES84','18')) and not os.getenv('PILOT83'):
   self.saved+=1;f=str(self.work/('m%02d.pt'%(self.saved*5)))
   assert not P(f).exists()
   save81(f,self.p,**self.stamp())
   if not is_teacher:self.jobs.append(subprocess.Popen([sys.executable,'report83.py',f]))
 def save(self,last):
  if max(self.log['kl'])<=.06:self.checkpoint()
  el=self.elapsed()
  save81(self.work/'resume.pt',self.p,**self.stamp())
  self.log.update(critic_delta=sum(float((p.detach()-o).norm()) for o,p in zip(self.c_before,self.c.parameters())),elapsed=el,saved=self.saved,parameter_l2={n:float((v-self.orig[n]).norm()) for n,v in self.p.named_parameters()})
  with open(self.work/'epochs.jsonl','a') as f:f.write(json.dumps(self.log,allow_nan=False)+'\n')
  write(str(self.work/'status'),dict(elapsed=el,saved=self.saved))
  for job in self.jobs:assert job.wait()==0
 @T.inference_mode(False)
 @T.enable_grad()
 def update(self,nextx,lab,special):
  with T.no_grad():
   from policy.observations import REST
   rest86=np.array(REST)[[1,3]].tolist()
   obs,mem,u,mu,rew,terminal,use,legacy,ph,scale=map(lambda z:T.stack(z,1),zip(*self.buf))
   self.buf.clear()
   teacher=T.stack(self.ref,1);self.ref=[]
   N,B=ph.shape;dev=obs.device
   # Recorded controller inputs incl pre-switch and inactive history
   priv=T.stack(self.priv,1);self.priv.clear()
   x=T.cat([self.p.normalize(obs),mem,priv],2)
   assert x.shape[-1]==151 and T.isfinite(x).all()
   v=T.cat([self.c(z).squeeze(-1) for z in x.split(96)])
   boot=self.c(nextx.clone()).squeeze(-1) if nextx is not None else T.zeros_like(v[:,0])
   ends=(T.arange(B,device=dev)[None]+1>=self.horizon[:,None])
   physical=terminal
   terminal=physical|ends
   adv=T.zeros_like(v);a=0.
   for j in reversed(range(B)):
    cont=(~terminal[:,j]).float()
    a=rew[:,j]+.997*cont*boot-v[:,j]+.997*.95*cont*a
    a=a*use[:,j];adv[:,j]=a;boot=v[:,j]
   ret=adv+v
   # also flag final 50 ms preceding physical failures
   for k in range(1,6):ph[:,:-k].masked_fill_(physical[:,k:]&use[:,k:]&(ph[:,:-k]!=5),6)
   w=weights(ph,use,special,os.getenv('TASK81')=='stand')
   # CVaR-like trajectory weighting. Retention samples and matched lanes have separate mass.
   if os.getenv('RISK86') and not is_teacher:
    width=int(os.getenv('PAIR86','4'))
    rr=(rew*use).sum(1).reshape(-1,width)
    worst=rr.argsort(1).argsort(1).flatten()<max(1,round(width*.2))
    keep=~special
    factor=.5+.3*worst.float()/worst.float().mean()+.2*keep.float()/keep.float().mean().clamp_min(.01)
    w*=factor[:,None]
    w*=min(1.,4./float(w.max()))
   if is_teacher:
    full=T.tensor([k.endswith('_100') or k in ('R85','F85') for k in lab],device=dev)
    if full.any() and (w[full].sum()>0):
     # explicit full-condition mass, no false claim if envelope is sparse
     frac=float(w[full].sum()/w.sum())
     w[full]*=min(5.,max(1.,(.35/.65)*(1-frac)/frac))
     w*=min(1.,4./float(w.max()))
   counts=lambda r:T.bincount(r[use],minlength=7).tolist()
   total=w.sum()
   av=(adv*w).sum()/total
   adv=(adv-av)/(((adv-av).square()*w).sum()/total+1e-8).sqrt()
   norm=total.item()
   ids,idx=np.unique(lab,return_inverse=True)
   tasks=[];shares=T.bincount(ph.flatten(),weights=w.flatten(),minlength=7)/total
   for key in ids:
    ix=T.tensor(lab==key,device=dev)
    tasks.append((str(key),dict(n=int(ix.sum()),active=int(use[ix].sum()),weight=float(w[ix].sum()/total),phase=counts_local(ph[ix],use[ix]))))
   focus=float(w[special].sum()/total)
   gate=bool(shares[5]<=.2001 and shares[2:5].sum()>=(.45 if os.getenv('TASK81') in ('lift','stand') else .24) and focus>=.26 and all(d['active']>0 for k,d in tasks))
   self.log=dict(timeouts=int((use&ends).sum()),truncated=int((use[:,-1]&~terminal[:,-1]).sum()),terminal_count=int((physical&use).sum()),phase_episodes=[int(((ph==i)&use).any(1).sum()) for i in range(7)],sampled_sd=u[use].tanh().std(0).tolist(),deterministic_sd=mu[use].tanh().std(0).tolist(),noise=(u[use]-mu[use]).std(0).tolist(),adam=[],raw=N*B,eligible=int(use.sum()),legacy=counts(legacy),new=counts(ph),shares=shares.tolist(),focus=focus,gate=gate,tasks=dict(tasks),max_weight=float(w.max()),ess=float(total**2/w.square().sum()),reward=float((rew*use).sum()/N),lr=self.lr,sd=self.sd,grad=[],steps=0)
   print('sample audit',shares,focus,gate,flush=True)
   if not gate:raise ValueError('sampling failed '+str(tasks))
   seg=T.nonzero(T.nn.functional.pad(use,(0,(-B)%64)).reshape(N,-1,64).any(2))
   # keep full sequences; skip stable-only segments by unbiased episodic weighting through global normalization
   pad=T.cat([obs[:,:1].expand(-1,4,-1),obs],1)
   normal=T.tensor(np.isin(lab,['A','I','friction','mass','heavy','L95','F95']),device=dev)
   # preserve on successful normal rollouts only
   cs=T.nn.functional.pad((legacy.eq(6)&use).long().cumsum(1),(1,0))
   normal&=((cs[:,501:]-cs[:,:-501])>=501).any(1)&~(physical&use).any(1)&(use.sum(1)==self.horizon)
   self.log['retained_trajectories']=int(normal.sum())
   self.log['by_task_s5_no_fault']={str(k):int((T.tensor(lab==k,device=dev)&((cs[:,501:]-cs[:,:-501])>=501).any(1)&~(physical&use).any(1)&(use.sum(1)==self.horizon)).sum()) for k in ids}
  # offline verified supervision kept separate from on-policy advantages
  labels_ok=False
  self.log['teacher_rows']=len(self.tutor.ids)
  group=192;traces=[];kl=[];pres=0
  params=list(self.p.parameters())
  optim_start=time.monotonic()
  for epoch in range(4):
   parts=seg[T.randperm(len(seg),device=dev)].split(group)
   kl=[];tot=0
   self.opt.zero_grad(set_to_none=True)
   for it,pair in enumerate(parts):
    ix=pair[:,0];at=pair[:,1]*64
    grid=at[:,None]+T.arange(64,device=dev)
    msk=grid<B;grid=grid.clamp(max=B-1)
    ii=ix[:,None],grid
    ww=w[ii]*msk
    pres+=int((ww>0).sum())
    def histat(t):return pad[ix[:,None,None],t[:,:,None]+T.arange(5,device=dev)].flatten(2)
    with T.no_grad():
     pre=(at-16).clamp(min=0)
     start=mem[ix,pre][None].contiguous()
     h=self.p(histat(pre[:,None]+T.arange(16,device=dev)),start)[1]
     init=T.where((at>0)[None,:,None],h,start).contiguous()
    mean,_,enc=self.p(histat(grid),init,priv[ii]) if is_teacher else self.p(histat(grid),init)
    ratio=((.5*(((u[ii]-mu[ii])/scale[ii])@self.inv.T).square()-.5*(((u[ii]-mean)/scale[ii])@self.inv.T).square()).sum(2)).clamp(-15,15).exp()
    # global scaling ensures actual per-stage weight matches the audit
    z=ww/norm*len(parts)
    if epoch==0 and it==0:self.log['ratio0']=float((ratio.detach()-1).abs()[ww>0].max())
    pg=-(T.minimum(ratio*adv[ii],ratio.clamp(.85,1.15)*adv[ii])*z).sum()
    vl=(self.c(x[ii]).squeeze(-1)-ret[ii]).square()
    reg=(((mean.tanh()-teacher[ii])/.012).square().mean(2)*normal[ix,None]*z).sum()*(.04 if is_teacher else float(os.getenv("KEEP86","1.0")))
    vf=.5*(vl*z).sum()
    teach=pg*0
    if not is_teacher:
     # Consistency is evaluated on an identical physical input sequence with a second readout.
     h2=histat(grid).clone().unflatten(-1,(5,46))
     dev86=T.rand((len(ix),1,1,1),device=dev)*2-1
     h2[:,:,:,[37,38,40,41]]*=1+dev86*.025
     if os.getenv('TASK81')!='electric':
      h2[:,:,:,:2]+=(T.rand((len(ix),1,1,2),device=dev)-.5)*.012
     alt=self.p(h2.flatten(-2),init)[0]
     pair=(((alt.tanh()-mean.tanh())/.008).square().mean(2)*z).sum()
     teach=pair*float(os.getenv('CONS86','.5'))
     if os.getenv('MOTION86'):
      forecast=self.motion(enc).reshape(*enc.shape[:2],4,14)
      loss=0
      for j,h in enumerate([1,3,5,10]):
       tnext=(grid+h).clamp_max(B-1)
       valid=(grid+h<B)&use[ix[:,None],tnext]
       future=obs[ix[:,None],tnext];now=obs[ii]
       # angles, speeds, wheels, gyro and virtual leg lengths derived from signed knees
       def movement(r):
        q=r[:,:,[10,12]]+r.new_tensor(rest86)
        length=(.21**2+.25**2+.105*(q*r.new_tensor([1.,-1.])+np.pi/2).cos()).sqrt()
        return T.cat((r[:,:,9:19],r[:,:,:2],length*5),-1)
       target=(movement(future)-movement(now)).clamp(-3,3)
       loss+=((forecast[:,:,j]-target).square().mean(-1)*z*valid).sum()/4
      teach=teach+.1*loss
    
    if it in [0,len(parts)//2]:
     def grad(y,ps=params):return T.cat([a.flatten() for a in T.autograd.grad(y,ps,retain_graph=True)])
     gp=grad(pg);gr=grad(reg)
     hard=grad(-(T.minimum(ratio*adv[ii],ratio.clamp(.85,1.15)*adv[ii])*z*special[ix,None]).sum())
     other=gp-hard
     self.log['grad'].append(dict(epoch=epoch,hard=float(hard.norm()),other=float(other.norm()),alignment=float(T.nn.functional.cosine_similarity(hard,other,dim=0)),ppo=float(gp.norm()),keep=float(gr.norm()),cos=float(T.nn.functional.cosine_similarity(gp,gr,dim=0)),teaching=float(grad(teach).norm()),critic=float(grad(vf,list(self.c.parameters())).norm()),phase=[float(grad(-(T.minimum(ratio*adv[ii],ratio.clamp(.85,1.15)*adv[ii])*z*(ph[ii]==j)).sum()).norm()) for j in range(7)]))
    ((pg+reg+vf+teach)/4).backward()
    if it%4==3 or it+1==len(parts):
     snap=[T.cat([x.detach().flatten() for x in g['params']]) for g in self.opt.param_groups]
     preclip=T.nn.utils.clip_grad_norm_(params,.5,error_if_nonfinite=True);T.nn.utils.clip_grad_norm_(self.c.parameters(),.5,error_if_nonfinite=True)
     if not is_teacher:T.nn.utils.clip_grad_norm_(self.motion.parameters(),.5,error_if_nonfinite=True)
     self.opt.step()
     self.log['adam'].append([float(preclip),min(.5,float(preclip))]+[float((T.cat([x.detach().flatten() for x in g['params']])-s).norm()) for g,s in zip(self.opt.param_groups,snap)])
     self.opt.zero_grad(set_to_none=True);self.log['steps']+=1
    kl.append((((ratio.detach()-1)-ratio.detach().log())*z).sum())
   traces.append(float(T.stack(kl).mean()))
   if traces[-1]>.06:self.log['kl_guard']=True

   if traces[-1]>(.02 if is_teacher else .01):break
  ratio=0 if is_teacher or not self.tutor.ids else int(os.getenv('RATIO84','4'))
  n=self.log['steps']//ratio if ratio else 0
  if max(traces)<=.06:
   self.log['external90']=self.preserve.step(max(4,self.log['steps']//4))
  flat=lambda:T.cat([a.detach().flatten() for a in params])
  pp=flat()
  pdelta=pp-T.cat([v.flatten() for v in self.orig.values()])
  losses=[self.tutor.teach(float(os.getenv('BC84','.2'))) for j in range(n)]
  tdelta=flat()-pp
  self.log['updates_alignment']=[float(pdelta.norm()),float(tdelta.norm()),float(T.nn.functional.cosine_similarity(pdelta,tdelta,0))]
  if max(traces)>.06:self.mult=max(.10,self.mult*.65)
  elif traces[-1]<.004:self.mult=min(1.4,self.mult*1.05)
  assert np.isfinite(traces).all()
  self.log.update(optimizer_s=time.monotonic()-optim_start,epochs=epoch+1,kl=traces,presentations=pres,teacher_steps=n,independent_loss=T.stack(losses).mean(0).tolist() if losses else None,mult=self.mult,inherited=self.inherited,student_seconds=self.inherited+self.elapsed(),teacher_test=self.tutor.test(self.anchor))
def counts_local(ph,mask):return T.bincount(ph[mask],minlength=7).tolist()
