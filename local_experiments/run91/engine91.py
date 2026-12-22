import inspect,os,json,sys
from pathlib import Path
from sweep79 import read79
ROOT=Path(__file__).resolve().parent
import common,base75,driver79,evalprepare
from base75 import grid,decode,rescore,torch,np
from actor81 import load81,write
from sensor86 import Sensor,eval86
from ppo91 import Trainer,Reward,is_teacher,Teacher,load85,Student,body
import time
from guard79 import rx79
from devpost import stages
train=os.getenv('TRAIN81')
long=int(os.getenv('SECONDS81','10'))
steps=long*100-1
simsteps=int(os.getenv('STEPS81',steps))
cem=os.getenv('CEM81')
activity=os.getenv('TASK81','eval')
files=sys.argv[1:]
variants=[f.split('@')[-1] if '@' in f else 'normal' for f in files]
M=len(files);seed=int(os.getenv('VAL79',27909000))
tag=os.getenv('EVAL79','e_base')
groups=os.getenv('GROUP79','A I field L R LR motor short friction mass heavy light r150 r500 r600 46_20 46_40 46_60 46_80 46_100 2_100 3_100').split()
n=int(os.getenv('COUNT79','21'));m=len(groups)*M
rng=np.random.default_rng(seed)
keys=['72','72b','78']
starts=np.stack([read79(k)[0] for k in keys])
def redirect():
 (ROOT/'runs').mkdir(exist_ok=True)
 env=dict(vars(common),ROOT=ROOT)
 src=inspect.getsource(common.launch).replace(".read_text().replace('from evaluation", """.read_text().replace("work=V/'runs'", "work=Path("+repr(str(ROOT)) +")/'runs'").replace('from evaluation""")
 exec(src,env);base75.launch=env['launch']
def actions(k):
 d=json.load(open(ROOT/'frozen'/('trial'+k+'.json')))
 return np.array([f['action'] for f in d['frames'] if f['elapsed']>=10 and f['elapsed']%10==0 and f['mode']==3])

def ramp79(pose,grid,seed):
 z=np.load(ROOT.parent/'run79/near2.npz')
 keys=np.array([int(k.split('_')[0]) for k in pose])
 amt=np.array([float(k.split('_')[1]) for k in pose])[:,None]/100
 p=grid['I']+(z['p'][keys]-grid['I'])*amt
 coeff=z['coef'][keys]*amt[:,0]
 g=1+(z['g79'][keys]-1)*amt
 geom=z['contact'][keys].copy()
 geom[:,:2]=[.00125,0.]+(geom[:,:2]-[.00125,0.])*amt
 geom[amt[:,0]==0,2:]=0.
 return p,coeff,g,geom
def shifted(e,groups,starts):
 orig=e._reported_positions;sample=orig(e.qpos[:,7:]);delta=torch.zeros_like(sample)
 delta[:,[0,1,3,4]]=e.drive.new_tensor(starts[groups%3,2:])-sample[:,[0,1,3,4]]
 e._reported_positions=lambda q:orig(q)+delta
 e.observer.last_q.copy_(sample+delta)
def clocked(w,groups):
 T=w.drive.gain.new_tensor
 w.dev.phase.copy_(T(np.array([1,2,0])[groups%3]).long())
 for j,k in enumerate(['72','72b','78']):
  frames=json.load(open(ROOT/'frozen'/('trial'+k+'.json')))['frames']
  ids=T(groups%3==j).bool()
  for f in frames:
   if f['elapsed']>=10:w.dev.age[f['elapsed']-10,ids]=torch.as_tensor(np.minimum(f['motor_age'],2),device=w.drive.gain.device)

def extra(e,sim):
 import warp as wp
 drv=e.v2_response


 if True:
  f=wp.to_torch(e.wmodel.geom_friction)
  for wh in sim.ctx.wheels:f[frmask,wh,0]=e.drive.new_tensor(friction[frmask]+(side[frmask] if wh==sim.ctx.wheels[0] else 0))
 driver79.replace(drv,seed%3,mix)
 drv.tau.mul_(e.drive.new_tensor(tau))
 if np.any(tuned) or (train and activity in ['weak','combined','joint']):
  dt=e.drive.new_tensor(perturb)
  drv.delay=(drv.delay+dt[:,6:12]*.8).clamp(0,1.8)
  cut=dt[:,12:].abs()
  if train and activity in ['weak','combined','joint']:
   mask=e.drive.new_tensor(np.isin(lab,['weak','rear','pulse','tau','motor','boost']))[:,None]
   cut=cut+mask*e.drive.new_tensor(rng.uniform(0,.9,(len(lab),6)))
  np.save(ROOT/(tag+'_resistance.npy'),cut.cpu().numpy())
  drv.count82=[0];base=drv.step;mid=drv.mid79
  def shape(c,r):
   resistance=cut*c.new_tensor([.48]*4+[.029]*2)*(.15+.85*torch.exp(-r.abs()*.8))
   return c.sign()*(c.abs()-resistance).clamp_min(0)*(1-.28*cut*max(0,1-drv.count82[0]*2/190))
  def evolve(c,r):
   result=base(shape(c,r),r);drv.count82[0]+=1
   return result
  drv.step=evolve;drv.mid79=lambda c,r:mid(shape(c,r),r)
 np.savez(ROOT/(tag+'_physical.npz'),tau=drv.tau.cpu().numpy(),delay=drv.delay.cpu().numpy(),gain=drv.gain.cpu().numpy(),mu=f[:,sim.ctx.wheels,0].cpu().numpy(),ipos=wp.to_torch(e.wmodel.body_ipos).cpu().numpy(),mass=wp.to_torch(e.wmodel.body_mass).cpu().numpy(),inertia=wp.to_torch(e.wmodel.body_inertia).cpu().numpy())
 import training.packet_clock as pc
 pc.midpoint=lambda d,cmd,rate:d.mid79(cmd,rate)
@torch.inference_mode()
@torch.no_grad()
def run(ep,sim,rows,V,work):
 from training.ppo.world import World
 os.chdir(ROOT)
 e=ep.env.e;T=e.drive.new_tensor;device=e.drive.device
 torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
 torch.manual_seed(seed)
 torch.set_num_threads(2)
 models=[load85(f.split('@')[0],device) for f in files]
 ck={'mapping':json.load(open('mapping.json'))}

 orig=e._reported_positions;sample=orig(e.qpos[:,7:]);delta=torch.zeros_like(sample)
 ii=np.arange(n*m)//m
 delta[:,[0,1,3,4]]=T(starts[ii%3,2:])-sample[:,[0,1,3,4]]
 delta[~risk]=0
 delta[np.ix_(lab=='Z',[0,1,3,4])]=T(zero[lab=='Z'])
 e._reported_positions=lambda q:orig(q)+delta
 e.observer.last_q.copy_(sample+delta)
 w=World(ep,sim,rows,V,ck['mapping'],steps=steps)
 if long==15:
  from evaluation.long_stand import DiagnosticStop
  w.seconds=15
  w.stop=DiagnosticStop(w.dev.q,w.obs.xy,[114]*w.n)
 if hasattr(e.v2_response,'count82'):e.v2_response.count82[0]=0
 beforegain=w.drive.gain.clone()
 if os.getenv('MATCH85'):
  assert groups==['A']*4
  gains[:,0]=np.tile(np.repeat([1,.95,.925,.90],M),n)
  gains[::M,0]=1.
 if train and activity=='pair':
  # A/B nominal, C/D weaker shaft gain. Readout for C/D removes the gain so motion matters.
  f86=(np.arange(w.n)%4>=2)&np.isin(lab,['Ip','field'])
  gain86=rng.uniform(.87,.97,(w.n//4,1)).repeat(4,axis=0)
  motors86=np.where(np.arange(w.n)//4%2==0,0,2)
  gains[np.arange(w.n)[f86],motors86[f86]]*=gain86[f86,0]
 if os.getenv('PROBE90'):
  for j,v in enumerate(variants):
   if v in ('mechanic','both','fixed'):
    gains[j::M,0]=.90;gains[j::M,2]=.90
 w.drive.gain.mul_(T(gains))
 assert torch.isfinite(w.drive.gain).all() and torch.allclose(w.drive.gain,beforegain*T(gains))
 np.savez(ROOT/(tag+'_applied.npz'),gain=w.drive.gain.cpu().numpy(),before=beforegain.cpu().numpy(),q=e.qpos.cpu().numpy())
 ph=w.dev.phase.clone();ag=w.dev.age.clone();clocked(w,ii)
 w.dev.phase[~risk]=ph[~risk];w.dev.age[:,~risk]=ag[:,~risk]
 np.savez_compressed(ROOT/(tag+'_age.npz'),age=w.dev.age.cpu().numpy(),phase=w.dev.phase.cpu().numpy(),offset=delta.cpu().numpy())
 evalprepare.patchscore(w)
 diagnostic=os.getenv('SUB86')
 first512=[];samples=[]
 if diagnostic:
  import warp as wp
  np.savez_compressed(tag+'_initial',q=e.qpos.cpu().numpy(),v=e.qvel.cpu().numpy(),endpoint=w.drive.endpoint.cpu().numpy(),prev=w.drive.previous.cpu().numpy(),warm=wp.to_torch(e.data.qacc_warmstart).cpu().numpy(),phase=w.dev.phase.cpu().numpy(),qd=w.obs.qd.cpu().numpy(),gyro=e.rollout_omega.cpu().numpy(),bias=w.features.bias.cpu().numpy())
 old=w.stop.step
 def step(t,*args):
  bad=old(t,*args);extra=rx79(w)&~bad
  if diagnostic and t<=1600:
   amps=w.drive.endpoint[:,w.features.order]/T([1.261575,1.261575,.3*15.88/(3591/187)]*2)
   samples.append(torch.cat([amps,w.dev.age[w.dev.ms].float(),w.features.submit,w.drive.gain[:,w.features.order],extra[:,None],bad[:,None],w.action],1).clone())
  w.stop.when.masked_fill_(extra,t);w.stop.reason.masked_fill_(extra,512)
  return bad|extra
 w.stop.step=step
 if os.getenv('CBRIDGE'):
  import bridge81 as cbridge
  peak,wheel,err=cbridge.install(w)
 if not os.getenv('CBRIDGE'):
  import native80
  native80.attach(w)
 def state():return torch.cat([w.score(),e.qpos[:,:2],w.obs.xy],1)
 init=state();z=init.clone();z[:,:2]=0;s=[z,init];l=[];sl=[];tr=[];snapshots={}
 t=T(np.array([int(g.split('_')[0][1:])//10 if g.startswith('r') and g[1].isdigit() else 0 for g in lab])).long()
 traj=[];measured=[]
 for key in keys:
  q=actions(key);v=np.array([r['x'] for r in json.load(open(ROOT/'frozen'/('trial'+key+'.json')))['policy']])
  assert len(q)>=68
  traj.append(np.pad(q,((0,76-len(q)),(0,0)),mode='edge'));measured.append(np.pad(v,((0,76-len(v)),(0,0)),mode='edge'))
 index=torch.arange(n*m,device=device)//m%3
 prefix=T(np.stack(traj))[index];real=T(np.stack(measured))[index]
 # r700 is applicable to trial 72b only. Noncovered lanes run independently and are excluded from prefix results.
 t=torch.where((index!=1)&(t>68),0,t)
 assert not ((index!=1)&(t>68)).any()
 startgain=w.drive.gain.clone()
 transient=T(np.isin(lab,['short','pulse'])).bool()
 assert not w.done.any()
 known=[None]*M
 mentors={j:(load85("s30.pt",device),None) for j,v in enumerate(variants) if v.startswith("mentor")}
 def com():return (w.com[:,1]-w.hubs[:,w.geom].mean(1))[:,0]
 def radius():return torch.maximum((e.qpos[:,:2]-w.features.xy).norm(dim=1),(w.obs.xy-w.dev.xy0).norm(dim=1))
 def view(i):
  raw=w.features.read()[0].clone()
  if i==0 and not os.getenv('AGE0'):raw[:,43]=.2
  if not os.getenv('NOSCALE'):raw[:,37:43]*=T([.90,.92,1,.88,.92,1])
  if i<76:
   sw=(i<t)
   if os.getenv('SWT82'):sw=sw&T([variants[j%M] not in ('synthetic','auto') for j in range(w.n)]).bool()
   if os.getenv('SWT82'):
    bridge=T([variants[j%M]=='bridge' for j in range(w.n)]).bool()
    sw=sw&(~bridge|(i+5<t))
   raw=torch.where(sw[:,None],real[:,i],raw)
  if jitter:raw[:,0:3]+=noise81
  if train and os.getenv('AGE82')=='T2':raw[:,43:46]=learner.p.mean[43:46]
  if train and os.getenv('AGE82','T0')=='T1':
   raw[:,43:46]=torch.where((age_mask[i]&(i>=t))[:,None],learner.p.mean[43:46],raw[:,43:46])
  return raw
 jitter=activity=='timing';noise81=T(noise(3)*.004)
 w.dev.age[:,np.isin(lab,['delay','lightdelay'])]=2
 if jitter:
  w.dev.age[60:110,lab=='jitter']=2
  w.dev.age[300:320,lab=='jitter']=2
 if train:
  # Independent sensing variability; do not modify or override protection logic.
  ix=T(rng.random(w.n)<.3).bool()
  if activity in ['timing','joint','brake','robust']:
   for lo,hi in [(0,20),(140,180),(410,430),(720,762)]:
    w.dev.age[lo:hi,ix]=T(rng.integers(0,3,(int(ix.sum()),6))).to(w.dev.age.dtype)
  age_mask=T(rng.random((steps+1,w.n))<(.18 if activity=='timing' else .04)).bool()
  assert M==1
  learner=Trainer(device,train,files[0]);models=[learner.p]
  refstate=None
  rew=Reward(init,w.length(),com(),int(os.getenv('TAU81','100')))
  required=os.environ['FOCUS82'].split()
  assert set(required)<=set(groups) and (is_teacher or np.isin(lab,['A','I']).mean()>=.25)
  focus=T(np.isin(lab,required)).bool()
  sensor=Sensor(init,lab,focus,rng,activity)
  if os.getenv('SENSE90'):
   sense90=T(np.isin(lab,['Ip','field'])).bool()
   sensor90=Sensor(init,lab,sense90,rng,'unified')
  window=np.zeros(w.n,dtype=int)
  if os.getenv('PREFIX_TEACH86'):
   q=np.load(os.environ['PREFIX_TEACH86'])
   assert len(q['release'])==w.n
   window=q['release'];override=T(q['actions'])
  if os.getenv('WINDOW82') and Path('windows.json').exists():
   bank=json.load(open('windows.json'))
   for k in required:
    cand=np.where(lab==k)[0][::3]
    if k in bank and bank[k]:
     window[cand]=np.minimum(180,rng.choice(bank[k],len(cand)))
  release=T(window).long()
  np.save(ROOT/(tag+'_start.npy'),window)
  eps90=torch.Generator(device=device).manual_seed(seed+90)
  end=torch.zeros_like(focus)
  noise_scale=torch.where(focus,learner.sd,.0045)[:,None]
  maxsteps=torch.full_like(t,999)
  if long==15:maxsteps[T((np.arange(w.n)//m)%5==0).bool()]=1499
  learner.horizon=maxsteps
 usepriv=train or any(isinstance(mo,Teacher) for mo in models)
 if usepriv:
  import warp as wp
  if not train:maxsteps=torch.full_like(t,steps)
  static=torch.cat([T(mass),wp.to_torch(e.wmodel.geom_friction)[:,sim.ctx.wheels,0]],1)
  past=com().clone()
  unit=T([31,31,31,31,2,2])
  def privileged(index):
   rel=com();a=state()
   return torch.cat([(w.drive.gain-1)*4,static,rel[:,None]*10,(rel-past)[:,None]*100,a[:,8:10],a[:,4:5].clamp(0,1),((maxsteps-index)/1500)[:,None],w.drive.tau*.1,w.drive.delay*.5,w.drive.endpoint/unit,a[:,11:12],a[:,13:14]],1).clamp(-8,8).clone()
 if cem:knots=T(np.load(cem)[np.arange(w.n)%m])
 pulse=T(np.where((lab=='short')[:,None],np.array([[.4,1,1,1,1,1]]),rng.uniform(.33,.9,(w.n,6))))
 until=T(np.where(lab=='short',20,rng.integers(4,21,w.n))).long()
 begin=T(np.where(lab=='short',10,0)).long()
 if os.getenv('TAPE81'):tape=T(np.load(os.getenv('TAPE81')))
 duration=T([int(g[3:]) if g.startswith('dur') else -1 for g in lab]).long()
 custom=duration>=0
 transient=transient|custom
 pulse=torch.where(custom[:,None],T([[.4,1,1,1,1,1]]),pulse)
 begin=torch.where(custom,10,begin);until=torch.where(custom,10+duration,until)
 for i in range(simsteps):
  if i<=110 or os.getenv('PERSIST90'):w.drive.gain.copy_(startgain*torch.where((transient&(i>=begin)&(i<until))[:,None],pulse,1.))
  raw=view(i)
  if train:
   if activity=='pair':
    readout=raw[:,37:43]
    if i==0:
     correct=np.ones((w.n,6))
     correct[np.arange(w.n)[f86],np.where(motors86[f86]==0,4,0)]=1./gain86[f86,0]
     readscale=T(correct)
    raw[:,37:43]=readout*readscale
   raw=sensor.inject(raw,i)
   if os.getenv('SENSE90'):
    pert=sensor90.inject(raw,i)
    raw=torch.where(sense90[:,None],pert,raw)

  if train:
   learner.priv.append(privileged(i));past=com().clone()
   prev=known[0]
   velocity=body(e.qvel[:,:3],e.qpos[:,3:7]).clone()
   mu,known[0],_=learner.p.privileged_step(raw,prev,learner.priv[-1]) if is_teacher else learner.p.step(raw,prev)
   mem=known[0][0]
   active=(i>=t)&(i>=release)&~end
   scale=torch.where((i>=75)&(i<190)&focus[:,None],noise_scale*1.0,noise_scale).clamp_max(.015)
   eps=torch.randn(mu.shape,generator=eps90,device=device)
   if os.getenv('PAIR86'):eps=eps[::4].repeat_interleave(4,0)
   u=mu+(eps@learner.factor.T)*scale*active[:,None]
   act=u.tanh()
   if os.getenv('PREFIX_TEACH86') and i<override.shape[1]:
    act=torch.where((i<release)[:,None],override[:,i],act)
  else:
   if usepriv:z85=privileged(i);past=com().clone()
   acts=[]
   for j,model in enumerate(models):
    a=raw[j::M].clone();v=variants[j];oldstate=known[j]
    eval86(a,'p2' if v=='both' else v,i)
    if (v=='early90' and i<25) or (v=='middle90' and 25<=i<70):a[:,43:46]=(a[:,43:46]+.2).clamp_max(.4)
    if v=='noscale':a[:,37:43]/=T([.90,.92,1,.88,.92,1])
    if v=='firstage' and i==0:a[:,43]=w.features.read()[0][j::M,43]
    if v=='age':a[:,43:46]=.4
    if v=='clear' and oldstate:oldstate=(oldstate[0],torch.zeros_like(oldstate[1]))
    if v=='shuffle' and oldstate:oldstate=(oldstate[0].roll(m//M,0),oldstate[1].roll(m//M,1))
    if v=='T2':a[:,43:46]=model.mean[43:46]
    if v=='sparse' and i%10==4:a[:,43:46]=(a[:,43:46]+.2).clamp(max=.4)
    if v=='mid' and 25<=i<70:a[:,43:46]=(a[:,43:46]+.2).clamp(max=.4)
    if v=='late' and i>=70:a[:,43:46]=(a[:,43:46]+.2).clamp(max=.4)
    z,known[j],_=model.privileged_step(a,oldstate,z85[j::M]) if isinstance(model,Teacher) and v!='noPriv' else (model.step(a,oldstate,body(e.qvel[j::M,:3],e.qpos[j::M,3:7]) if v=="truth" else None,v=="zero") if isinstance(model,Student) else model.step(a,oldstate))
    y=z.tanh()
    if j in mentors and i<36:
     mp,mm=mentors[j]
     u,mm,_=mp.step(a,mm);mentors[j]=(mp,mm)
     if i>=19:
      end=int(v[6:])
      alpha=max(0,min(1,(end-i)/5)) if end<36 else 1
      y=y+alpha*(u.tanh()-y)
    acts.append(y)
   act=torch.stack(acts,1).flatten(0,1)
   if cem:
    dt=i-t;idx=(dt//5).clamp(0,knots.shape[1]-1)
    act=(act+knots[torch.arange(w.n,device=device),idx]*((dt>=0)&(dt<knots.shape[1]*5))[:,None]).clamp(-1,1)
   for idx,var in enumerate(variants):
    if var.startswith('switch') and i<int(var[6:]):act[idx::M]=act[0::M]
    if var in ('smooth','damp','coupled'):
     jact=act[idx::M]
     if i<65 and i>0 and var!='damp':
      jact[:,[0,1,3,4]]=.72*jact[:,[0,1,3,4]]+.28*lastact[idx::M][:,[0,1,3,4]]
     if 25<=i<115 and var!='smooth':
      jact[:,[2,5]]=(jact[:,[2,5]]-.04*torch.tanh(w.obs.qd[idx::M][:,[2,5]]/15)).clamp(-1,1)
    if var=='fixed':
     src=next(j for j,v in enumerate(variants) if v=='normal' and files[j].split('@')[0]==files[idx].split('@')[0])
     act[idx::M]=act[src::M] if os.getenv('PROBE90') else act[groups.index('A')*M+src::m].repeat_interleave(len(groups),0)
   lastact=act.clone()
   if os.getenv('TAPE81'):act[1::M]=tape[:,i]
  if not train and os.getenv('PREFIX85'):
   for idx,v in enumerate(variants):
    if v.startswith('until') and i<int(v[5:]):act[idx::M]=act[0::m].repeat_interleave(len(groups),0)
  if i<76:
   fixed=(i<t)
   if os.getenv('SWT82'):fixed=fixed&T([variants[j%M]!='auto' for j in range(w.n)]).bool()
   act=torch.where(fixed[:,None],prefix[:,i],act)
  if i<int(os.getenv('SPAN81','200')):tr.append(torch.cat([w.com[:,1],w.hubs[:,w.geom].mean(1),w.drive.endpoint,w.dev.q,w.obs.qd,act,raw,e.qvel[:,:3],e.qpos[:,3:7]],1).cpu())
  l.append(w.length());sl.append(w.slip()[0]);w.advance(act);s.append(state())
  if train:
   score=s[-1][:,:15];rad=radius()
   fail=(score[:,2]!=0)|(rad>.30)|((score[:,6:8]>8)&(score[:,8:10]<.06)).any(1)
   done=fail|w.done|((i+1)>=maxsteps)
   reward,stage=rew.step(score,w.length(),com(),sl[-1],rad,act,fail&~end,e.qpos[:,:2].clone())
   learner.buf.append((mem,u,mu,reward,fail|w.state["done"],active,rew.phase,scale,velocity))
   end|=done
   if (i+1)%48==0 or i+1==simsteps:
    nx=torch.cat([learner.p.features(view(i+1)),privileged(i+1),body(e.qvel[:,:3],e.qpos[:,3:7])],1) if i+1<steps else None
    learner.update(nx,lab,focus)
    if i+1==simsteps:break
 def cpu(a):return torch.stack(a,1).cpu().numpy()
 s,l,sl,tr=map(cpu,(s,l,sl,tr));when=w.stop.when.cpu().numpy()
 if os.getenv('TRACE80')=='1':np.savez(ROOT/(tag+'.npz'),states=s,length=l,slip=sl,trace=tr,when=when,reason=w.stop.reason.cpu().numpy(),offset=t.cpu().numpy(),params=pars,gains=gains,groups=lab,mass=mass,friction=friction,mix=mix,tau=tau)
 if os.getenv('CBRIDGE'):
  np.savez(ROOT/(tag+'_motors.npz'),amps=peak.cpu().numpy(),wheel=wheel.cpu().numpy(),error=err.cpu().numpy(),reason=w.stop.reason.cpu().numpy(),q=tr[:,:,12:18])
 if s.shape[1]!=long*100+1:
  if train:learner.save(True)
  write(tag,dict(incomplete=True,steps=s.shape[1]-2,scope='not accepted for scoring'))
  return
 if diagnostic:np.savez_compressed(tag+'_sub',data=cpu(samples))
 if long==15:write(tag+'_ten',dict(scores=rescore(s[:,:1001],10)))
 scores=rescore(s,long);cases=[stages(*aa) for aa in zip(s,l,when,scores,sl)]
 pair_q=float(np.abs(tr[:,0,12:18].reshape(-1,M,6)-tr[:,0,12:18].reshape(-1,M,6)[:,:1]).max())
 pair_raw=float(np.abs(tr[:,0,30:76].reshape(-1,M,46)-tr[:,0,30:76].reshape(-1,M,46)[:,:1]).max())
 counts={k:np.array([r[k] for r in cases]).reshape(n,len(groups),M).sum(0).tolist() for k in ['start','fold','low','high','s1','s3','s5']}
 counts['s10']=np.array([r['s10'] for r in scores]).reshape(n,len(groups),M).sum(0).tolist()
 print(dict(zip(groups,counts['s5'])))
 if train:
  learner.save(True)
  print('TRAIN',learner.elapsed(),learner.log['eligible'])

 (ROOT/(tag+'.json')).write_text(json.dumps(dict(pair_q=pair_q,pair_raw=pair_raw,work=str(work),seed=seed,files=files,n=n,groups=groups,counts=counts,cases=cases,scores=scores)))
if __name__=='__main__':
 redirect();g=grid()
 lab=np.repeat(np.tile(groups,n),M)
 pars=np.tile(g['A'],(n*m,1));pars[np.isin(lab,['r150','I','field','fit','r350','r500','r600','r650'])]=g['I']
 pars[np.isin(lab,['legacyL','plantL','bothPL'])]=g['L']
 pars[np.isin(lab,['leftP','bothP'])]=g['I']
 def noise(k):return rng.uniform(-1,1,(len(lab)//M,k)).repeat(M,0)
 hard=np.isin(lab,['field','fit','r350','r500','r600','r650'])
 pars[hard,1]+=.002*noise(1)[hard,0]
 gains=np.ones((len(lab),6));tau=gains.copy()
 gains[hard]+=.02*noise(6)[hard]
 gains[np.isin(lab,['L','LR','legacyL','bothPL','leftP','bothP']),0]=.85;gains[np.isin(lab,['R','LR','bothPL','bothP']),2]=.85
 gains[lab=='motor']+=.15*noise(6)[lab=='motor']
 mass=np.ones((len(lab),7));mass[lab=='mass']+=.15*noise(7)[lab=='mass']
 mass[lab=='heavy',0]=1.15;mass[lab=='light',0]=.85
 friction=.425+.125*noise(1)[:,0]
 for index in range(7):
  for sign in (-1,1):mass[lab==f'w{index}{sign:+d}',index]=1+sign*.15
 risk=np.array(['_' in k for k in lab])
 dp,mix,dg,geom=ramp79(['_'.join(k.split('_')[-2:]) if '_' in k else '46_0' for k in lab],g,seed)
 pars[risk]=dp[risk];gains[risk]=dg[risk]+.012*noise(6)[risk];mix[lab=='fit']=1
 zero=.008*noise(4)
 field=np.array([(k.startswith('r') and k[1].isdigit() and '_' not in k) or k=='field' for k in lab])
 pars[lab=='Ip']=g['I'];pars[field]=g['I'];pars[field,1]+=.002*noise(1)[field,0]
 gains[field]=1+.02*noise(6)[field]
 risk|=field
 tuned=np.isin(lab,['aligned'])
 perturb=np.zeros((len(lab),18))
 if tuned.any():
  c=np.load(ROOT/f'align{seed%3}.npz')
  for mat,key in [(pars,'p'),(gains,'g79'),(mix,'coef'),(geom,'contact'),(perturb,'perturb')]:mat[tuned]=c[key][12]
  tau[tuned]=1+perturb[tuned,:6]*.35
  risk|=tuned
 if train and activity in ["timing","joint"]:
  risk|=(rng.random(len(lab))<.25)&~np.isin(lab,["A","I"])
 gains[np.ix_(lab=='weak',[0,2])]=.8+.2*noise(2)[lab=='weak']
 for j,k in enumerate(lab):
  if train and k in ('sweepF','sweepL','sweepR'):
   gains[j,{'sweepF':[0,2],'sweepL':[0],'sweepR':[2]}[k]]=rng.uniform(.89,.975)
  if k.startswith('F') and k[1:2].isdigit():gains[j,[0,2]]=float(k[1:])*.01
  if k[0] in 'LR' and k[1:2].isdigit():gains[j,0 if k[0]=='L' else 2]=float(k[1:])*.01
  if k.startswith('down'):mass[j,0]=1-float(k[4:])*.01
 for k in [3,6,9,12]:mass[lab==f'down{k}',0]=1-k*.01
 for k in ['lightmotor','lightmu','lightdelay']:mass[lab==k,0]=.85
 gains[lab=='lightmotor']+=.15*noise(6)[lab=='lightmotor']
 if train and activity in ["joint","mass","robust"]:
  for i,j in enumerate(np.where(lab=='single')[0]):
   mass[j,(i//2)%7]=1+(-1)**i*.15
 from contact79 import install_contact
 old=base75.install75
 def install():
  old();install_contact(geom)
 base75.install75=install
 src=inspect.getsource(base75.launch75).replace('ref=refs[np.arange(len(a))%2]','ref=refs[np.arange(len(a))%3]').replace('uniform(0,.12','uniform(0,.04')
 base75.refs=starts
 import linecache,pair80 as prepare76
 os.environ["PAIR80"]=str(M)
 linecache.cache["evall79"]=(len(src),None,src.splitlines(True),"evall79")
 exec(compile(src,"evall79","exec"),base75.__dict__)
 prepare76.install(base75)
 if train and os.getenv('PAIR86'):
  width=int(os.environ['PAIR86']);assert m%width==0
  os.environ['PAIR80']=str(width)
 frmask=np.isin(lab,['friction','split','slick','slickmotor','slickmass','lightmu'])
 side=np.where(lab=='split',.15,0.)
 friction[lab=='slick']=.9
 gains[np.ix_(lab=='rear',[1,3])]*=.82
 gains[lab=='boost']+=.075*(1+noise(6)[lab=='boost'])
 gains[lab=='slickmotor']+=.15*noise(6)[lab=='slickmotor']
 tau[lab=='tau']+=.375*noise(6)[lab=='tau']+.125
 mass[lab=='slickmass',0]=1.15
 for dx in [2.5,5,10,15]:
  ix=lab==f'dx{dx}';pars[ix,1]+=dx/1000*noise(1)[ix,0]
 if train and os.getenv('PAIR86'):
  # same physical parameters and same settled states per matched subgroup
  for arr in [pars,gains,mass,friction,side,mix,geom,tau,perturb,risk,zero,frmask]:
   arr[:]=arr[::width].repeat(width,0)
 np.savez(tag+'_spec.npz',lab=lab,pars=pars,mass=mass,gains=gains,friction=friction,side=side,mix=mix,geom=geom,tau=tau,perturb=perturb,seed=seed)

 base75.launch75(run,n,m,pars,mass,seed,extra)
