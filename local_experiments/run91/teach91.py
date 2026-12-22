from student91 import *
import sys
def good(tag):
 return np.array([r['s5'] for r in read(tag)['cases']],bool)
def batches():
 Z=[];Y=[];L=[];test=[]
 warm=bool(os.getenv('WARM91'))
 for i in range(1 if warm else 4):
  tag='data'+str(i);d=np.load(tag+'.npz');z=d['trace'];assert z.shape[-1]==83
  Z.append(z[:,:,[*range(24,55),*range(76,83)]].copy());Y.append(good(tag));L.extend(d['groups']);test.extend([i==3]*len(z))
 vet=[];extra=[]
 if warm:test=[i//14>=34 for i in range(len(test))]
 for i in range(0 if warm else 2):
  tag='vet'+str(i);g=good(tag).reshape(-1,3);d=np.load(tag+'.npz');lab=d['groups'][::3]
  vet.append({k:g[lab==k].sum(0).tolist() for k in np.unique(lab)})
  extra.append(d['trace'][2::3][(lab=='F90')&g[:,2]&~g[:,1],:36,24:55])
 accept=not warm and all(v['F90'][2]>=24 and v['F90'][2]>v['F90'][1] for v in vet)
 # Check for conflicting labels at indistinguishable observations; only use supported late samples.
 z=t.tensor(np.concatenate(Z),device='cuda');ok=t.tensor(np.concatenate(Y),device='cuda');hold=t.tensor(test,device='cuda')
 x=z[:,:,6:31];v=body(z[:,:,31:34],z[:,:,34:38]);y=z[:,:,:6]
 assert (x[:,1:,19:25]-y[:,:-1]).abs().max()<1e-5
 groups=np.array(L);base=t.tensor(np.isin(groups,['A','I']),device='cuda')
 val=hold&ok;train=(~hold)&ok
 p=Student().cuda();p.avg.copy_(x[train].mean((0,1)));p.std.copy_(x[train].std((0,1)).clamp_min(.03))
 if not warm and P('warm020.pt').exists():
  p.load_state_dict(t.load('warm020.pt',weights_only=True,map_location='cuda')['v91'])
 X=p.features(x)
 pools=[t.where(b)[0] for b in (train&base,train&~base,val,~hold,hold)]
 def at(a,b,idx):
  return a[b[:,None],(idx[:,None]+t.arange(-4,1,device='cuda')).clamp_min(0)]
 bank=None
 if accept and sum(map(len,extra))>0:
  q=t.tensor(np.concatenate(extra),device='cuda');obs=p.features(q[:,:,6:])
  # Exclude ambiguous prefixes against nearest normal motion (without action history).
  ks=[];target=[]
  for i in range(19,36):
   ref=X[train,i-4:i+1,:19].flatten(1)
   dist=t.cdist(obs[:,i-4:i+1,:19].flatten(1),ref).amin(1)/95**.5
   valid=dist>.06
   ks.append(obs[valid,i-4:i+1]);target.append(q[valid,i,:6])
  if len(t.cat(ks)):bank=t.cat(ks),t.cat(target)
 write('teacher91',dict(vet=vet,accepted_F90=accept,selected_frames=0 if bank is None else len(bank[0]),success=int(train.sum()),validation=int(val.sum()),per_group={k:int(np.concatenate(Y)[groups==k].sum()) for k in set(L)}))
 def batch(k,n,high=False):
  pool=pools[k];b=pool[t.randint(len(pool),(n,),device='cuda')]
  j=t.randint(0,999,(n,),device='cuda')
  if not high:j[:int(.85*n)]%=190
  if k==3:
   j=j%100
   b=t.where(j>=15,pools[0][t.randint(len(pools[0]),(n,),device='cuda')],b)
  return at(X,b,j),y[b,j],v[b,j]
 return p,batch,bank
def teach(seconds):
 t.manual_seed(9101)
 p,batch,bank=batches()
 opts=[t.optim.Adam(m.parameters(),lr=lr) for m,lr in [(p.speed,.0003),(p.actor,.0001)]]
 warm=bool(os.getenv('WARM91'))
 if not warm and P('warm020.pt').exists():
  for op,state in zip(opts,t.load('warm020.pt',weights_only=True,map_location='cuda')['opts']):op.load_state_dict(state)
 start=time.monotonic();n=0;mark=min(300,seconds);last=-1
 while True:
  age=time.monotonic()-start
  if age>=mark and n>last:
   with t.no_grad():
    h,a,v=batch(2,8192);o,s=p(h)
    stat=dict(seconds=age,updates=n,hold_action_rms=float((o.tanh()-a).square().mean().sqrt()),speed_rmse=(s-v).square().mean(0).sqrt().tolist())
   name=('warm%03d.pt' if warm else 'bc%03d.pt')%round(mark/60)
   atomic(dict(v91=p.state_dict(),opts=[a.state_dict() for a in opts],stats=stat),name)
   replay(name);event(stage='distill',file=name,**stat);last=n
   if mark>=seconds:break
   mark=min(seconds,mark+300)
  ratio=age/seconds
  h,a,v=batch(0,512);g,b,w=batch(1,320);j,c,u=batch(0,128,True)
  H=t.cat([h,g,j]);Y=t.cat([a,b,c]);V=t.cat([v,w,u])
  if ratio>.25 and bank is not None:
   idx=t.randint(len(bank[0]),(192,),device='cuda');H=t.cat([H,bank[0][idx]]);Y=t.cat([Y,bank[1][idx]])
  if ratio>.75 and not warm:
   for opt,lr in zip(opts,[.0001,.000033]):opt.param_groups[0]['lr']=lr
  if n%3==0:
   h,_,v=batch(3,256);H=t.cat([H,h])
  o,s=p(H);loss=nn.functional.smooth_l1_loss(o[:len(Y)].tanh(),Y,beta=.01)+nn.functional.mse_loss(s[:len(V)],V)
  if n%3==0:loss=loss+.25*nn.functional.smooth_l1_loss(s[-256:],v)
  for op in opts:op.zero_grad(set_to_none=True)
  loss.backward()
  for op in opts:
   nn.utils.clip_grad_norm_(op.param_groups[0]['params'],1,error_if_nonfinite=True);op.step()
  n+=1
if __name__=='__main__':teach(int(sys.argv[1]))
