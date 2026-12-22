from student91 import *
import sys,subprocess as sp,traceback,shutil
from real81 import record
start=int(P('epoch91').read_text())
end=start+36000
base='research_best.pt'
panel='A I friction field F90 F94 L90 F95 2_100 3_100 46_100 R90'
def left():return end-time.time()
def stage(s,**kw):
 data=dict(stage=s,remaining=int(left()),time=time.time(),**kw)
 write('status91',data);event(**{k:v for k,v in data.items() if k!='time'})
 print(data,flush=True)
def job(name,args,limit,**kw):
 if left()<40:raise TimeoutError()
 with open(name+'.log','w') as log:
  rc=sp.run([sys.executable,'-u']+args,stdout=log,stderr=sp.STDOUT,timeout=min(left()-20,limit),env=dict(os.environ,**{k:str(v) for k,v in kw.items()})).returncode
 if rc:raise RuntimeError(name+P(name+'.log').read_text(errors='replace')[-1300:])
def sim(tag,files,g,n,seed,span=3,**kw):
 assert len(g.split())*len(files)%2==0
 job(tag,['engine91.py']+files,1400,EVAL79=tag,GROUP79=g,COUNT79=n,TRACE80=1 if span>3 else 0,SPAN81=span,VAL79=seed,**kw)
 a=read(tag)
 assert a['pair_q']<.001 and a['pair_raw']<.01,(tag,a['pair_q'],a['pair_raw'])
 return a
def audit():
 from base75 import rescore
 from ppo91 import Reward
 z=np.load('data0.npz');s,l,sl,tr=[t.tensor(z[k],device='cuda') for k in ['states','length','slip','trace']]
 scores=rescore(z['states'],10)
 ok=np.array([u['s5'] for u in scores])
 c=tr[:,:,0]-tr[:,:,3];r=Reward(s[:,1],l[:,0],c[:,0],100)
 alive=t.ones(len(s),device='cuda',dtype=t.bool);rs=[]
 for i in range(tr.shape[1]):
  state=s[:,i+2];rad=t.maximum((state[:,15:17]-s[:,1,15:17]).norm(dim=1),(state[:,17:19]-s[:,1,17:19]).norm(dim=1))
  bad=(state[:,2]!=0)|(rad>.30)|((state[:,6:8]>8)&(state[:,8:10]<.06)).any(1)
  val,_=r.step(state,l[:,i],c[:,i],sl[:,i],rad,tr[:,i,24:30],bad&alive,state[:,15:17])
  rs.append(val*alive);alive&=~bad
 ret=t.stack(rs,1).cpu().numpy()
 d={}
 for key,disc in [('raw',1),('discount',.997)]:
  y=ret@(disc**np.arange(ret.shape[1]));d[key]=dict(success=float(y[ok].mean()),failure=float(y[~ok].mean()))
 d['passed']=all(q['success']>q['failure'] for q in d.values())
 d['types']={}
 cases=read('data0')['cases']
 labels=np.array(['stable' if ok[i] else 'breach' if scores[i]['peak_m']>.30 else 'post_lift' if a['high'] else 'no_fold' if not a['fold'] else 'no_lift' for i,a in enumerate(cases)])
 for key in np.unique(labels):
  m=labels==key
  d['types'][key]=dict(count=int(m.sum()),raw=float(ret[m].sum(1).mean()),discount=float(y[m].mean()))
  if key!='stable' and m.sum()>=5 and (ret[m].sum(1).mean()>=d['raw']['success'] or y[m].mean()>=d['discount']['success']):d['passed']=False
 write('reward91',d)
def data():
 stage('S0_collect',baseline=sha(base))
 for i,tag in enumerate(['data0','data1','data2','data3','vet0','vet1']):
  expire=time.time()+850
  while not P(tag+'.json').exists() and time.time()<expire:
   if P(tag+'.log').exists() and 'Traceback (most recent call last)' in P(tag+'.log').read_text(errors='replace')[-2600:] and time.time()-P(tag+'.log').stat().st_mtime>15:break
   time.sleep(12)
  if not P(tag+'.json').exists():
   stage('repair_generation',tag=tag)
   if i<4:sim(tag,[base],'A I field L95 F95 friction 2_100 3_100 46_100 L90 F94 F90 mass short',42,29191000+i,999)
   else:sim(tag,['b90.pt',base,base+'@switch36'],'F90 F94 L90 A I R90',36,29191200+i-4,90)
  assert P(tag+'.npz').exists()
 stage('reward_check');audit()
def review(tag,files,seed,n=24,groups=panel):
 a=sim(tag,[base]+files,groups,n,seed)
 cnt=np.array(a['counts']['s5']).T
 # Disjoint development cohorts with independent reset draws in one physical batch
 raw=np.array([u['s5'] for u in a['cases']]).reshape(n,-1,len(files)+1)
 batches=np.stack([x.mean(0).T for x in np.array_split(raw,2)])
 gap=batches[:,1:,:3]-batches[:,:1,:3]
 regress=(gap<-.05).all(0).any(1)
 summary=dict(files=[base]+files,n=n,groups=a['groups'],success=cnt.tolist(),cohorts=batches.tolist(),regression=regress.tolist())
 write(tag+'_decision',summary)
 return batches,regress
def choose(tag,files,seed):
 x,bad=review(tag,files,seed)
 score=x.mean(0)
 order=sorted(range(len(files)),key=lambda j:(not bad[j],score[j+1,:3].min(),score[j+1,3:].mean()),reverse=True)
 j=order[0];f=files[j]
 if bad[j] or (score[j+1,:3]-score[0,:3]).min()<-.03:
  x,bad=review(tag+'confirm',[f],seed+1000,120,'A I friction field F90 F94 L90 F95')
  score=x.mean(0)
  lost=bool((score[1,:3]-score[0,:3]<-.05).any())
 else:lost=False
 stage('review',group=tag,file=f,retained=not lost,comparison=score.tolist())
 return f,lost
def distill():
 stage('S1_distill')
 if P('warm020.pt').exists():
  job('teaching',['teach91.py','6000'],6400)
  files=['bc040.pt','bc075.pt','bc100.pt']
 else:
  job('teaching',['teach91.py','7200'],7600)
  files=['bc060.pt','bc095.pt','bc120.pt']
 return choose('bcdev',files,29191403)
def reteach(f):
 stage('reteach',file=f)
 # Collect labels only when a teacher succeeds after the student prefix
 a=sim('dagger91',[f,base+'@switch10',base+'@switch30',base+'@switch60'],'A I F95 field L95 friction',36,29191411,190)
 job('refine',['refine91.py',f],3770)
 return choose('refined',[f,'ref030.pt','ref060.pt'],29191412)
def train(f,k,budget):
 startstage=time.time();stop=min(end-6500,startstage+budget)
 j=0;history=[];sd=.0045
 while time.time()+max(360,1.15*(time.time()-startstage)/max(1,j))<stop:
  tag='p%d_%02d'%(k,j);now=time.time()
  if k==1:
   g='A I A I A I L95 L90 R95 R90 F95 F94 F90 field field field short pulse motor rear'
  elif k==2:
   g='A I A I I 2_10 2_20 2_60 2_100 46_5 46_20 46_100 3_5 3_20 3_100 L95 F94 field short motor'
  else:g='A I A I A I F94 L90 motor short tau mass light heavy single friction split slickmotor field delay'
  stage('PPO'+str(k),file=f,rollout=tag,seconds=int(stop-now))
  try:
   job(tag,['engine91.py',f],max(60,stop-now),GROUP79=g,COUNT79=102,VAL79=29192000+k*100+j,TRAIN81=tag,EVAL79=tag,FOCUS82=' '.join(sorted(set(g.split())-{'A','I'})),SPAN81=2,TASK81=['','weak','lift','robust'][k],SD91=sd,SECONDS81=15 if k==2 and j%4==3 else 10)
  except sp.TimeoutExpired:
   if P(tag+'_stats.json').exists():history.append(read(tag+'_stats')['file'])
   break
  stats=read(tag+'_stats')
  assert stats['stats'] and all(v>0 for v in stats['stats'][0]['tasks'].values())
  f=stats['file'];history.append(f)
  if j==0:sd=.006 if np.mean(read(tag)['counts']['s5'][:6])>=60 else .004
  j+=1
 if not history:return f,True
 return choose('stage'+str(k),list(dict.fromkeys([history[len(history)//2],history[-1]])),29193000+k)
def finish(f):
 stage('S8_research_evaluation',file=f)
 shutil.copyfile(f,'research_student91.pt')
 replay(f)
 if left()>1200:
  review('independent',[f],29195511,120,'A I field friction L R LR motor short F90 F94 L90 2_100 3_100 46_100 mass heavy light')
 if left()>950:
  prefix(f)
 if left()>750:
  sim('speedcontrol',[f,f+'@zero',f+'@truth',f+'@fixed'],'A I field L90 F94 F90 2_100 46_100',48,29195514)
 if left()>700:sim('longstand',[base,f],'A I friction field',66,29195516,SECONDS81=15)
 if left()>700:sim('sensors',[base,base+'@rollp',f,f+'@rollp',f+'@p2',f+'@n2'],'A I field F94',66,29195517)
 if left()>700:review('replicate',[f],29195518,120,'A I field friction L R LR motor short F90 F94 L90 2_100 3_100 46_100 mass heavy light')
def prefix(f):
 g='r50 r80 r100 r120 r150 r180 r200 r250 r300 r400 r450 r500 r550 r600 r650 r700'
 rows={}
 for h in range(2):
  if left()<660:break
  tag='prefix91_'+str(h)
  a=sim(tag,[base,f,base+'@synthetic',f+'@synthetic'],g,30,29195600+h,80,SWT82=1)
  z=np.load(tag+'.npz');tr=z['trace'].reshape(30,16,4,80,83);wh=z['when'].reshape(30,16,4)
  win=np.array([u['s5'] for u in a['cases']]).reshape(30,16,4)
  for c,key in enumerate(['72','72b','78']):
   x,tt,*_=record(key)
   for j,group in enumerate(g.split()):
    ms=int(group[1:])
    if ms>tt[-1]:continue
    diff=abs(tr[c::3,j,3,ms//10-1,30:76]-x[0,ms//10-1].numpy())
    before=wh[c::3,j,1];live=(before>ms)|(before<0)
    good=live&(diff[:,9:13].max(1)<.05)&(diff[:,[15,18]].max(1)<.2)&(diff[:,1]<.125)&(diff[:,3:6].max(1)<.08)
    y=win[c::3,j]
    rows.setdefault(key,{}).setdefault(ms,[]).append(dict(n=len(y),wins=y.sum(0).tolist(),live=int(live.sum()),live_wins=y[live].sum(0).tolist(),close=int(good.sum()),close_wins=y[good].sum(0).tolist(),pressure_wins=y[live&~good].sum(0).tolist()))
  write('recovery91',rows)
def main():
 stage('S0_teacher_bank')
 while not P('data0.json').exists() and time.time()-start<1300:time.sleep(10)
 if P('data0.json').exists():
  audit()
  if read('reward91')['passed']:
   stage('S1_initial_V87_distillation')
   job('warmup',['teach91.py','1200'],1500,WARM91=1)
 data();f,lost=distill()
 if lost and left()>11500:f,lost=reteach(f)
 accepted=not lost
 if accepted and read('reward91')['passed']:
  for k,budget in enumerate([7200,7200,5400],1):
   if left()<7600:break
   prev=f;candidate,lost=train(f,k,budget)
   if lost:
    stage('rollback',keep=prev,reject=candidate)
    if k==3:break
   else:f=candidate
 else:stage('withhold_PPO',student=f,retained=accepted)
 finish(f)
if __name__=='__main__':
 try:
  main();stage('complete_research')
 except Exception as e:
  stage('interrupted',reason=str(e));traceback.print_exc();raise
 finally:
  from report91 import report
  report()
