from net86 import *
import ctypes as C,sys
T.set_num_threads(1)
lib=C.CDLL(str(P('frozen/78/host.so').resolve()));assert lib.golden()
def ptr(x):return C.c_void_p(x.ctypes.data)
def send(a,q,t):
 a=np.ascontiguousarray(a,np.float32);q=np.ascontiguousarray(q,np.float32)
 out=np.empty((len(t),24),np.float32)
 for i,k in enumerate(t):assert lib.drive72(int(k)-10,ptr(q[i]),ptr(a[i]),ptr(out[i]))
 return out[:,:6]
def pack(a):return (a*np.tile([16384/(1.261575*41.044776)]*2+[16384/(20*.3*15.88/(3591/187))],2)).clip(-16384,16384).astype(int)
keys=['72','72b','78']
def record(k):
 d=read('frozen/trial'+k)
 y=d['policy'];x=T.tensor([f['x'] for f in y])[None];tt=np.array([f['elapsed'] for f in y])
 assert np.array_equal(tt,np.arange(1,len(tt)+1)*10)
 j=[r for r in d['frames'] if r['elapsed']>=10 and r['mode']==3 and r['mask'][0]==3]
 t=np.array([r['elapsed'] for r in j]);q=np.array([r['q']+r['qd'] for r in j])
 a=np.array([r['action'] for r in j]);b=np.array([r['limited'] for r in j])
 ix=np.searchsorted(tt,t,'right')-1
 assert np.all(ix>=0)
 return x,tt,t,q,a,b,ix
def first(t,d):
 # Two consecutive policy intervals with nontrivial request change
 mask=np.max(abs(d)/[31,31,2,31,31,2],1)>.005
 bins=np.unique(t//10);j=[i for i in bins if mask[t//10==i].mean()>=.5]
 return next((int(i*10) for i in j if i+1 in j),None)
@T.no_grad()
def replay(file):
 tag=str(file).replace('/','_');p=load81(file) if file!='baseline' else None
 P('replays').mkdir(exist_ok=True)
 out={}
 for k in keys:
  x,tt,t,q,a,b,ix=record(k)
  z=send(a,q,t);r=dict(frames=len(tt),ticks=len(t),end=int(t[-1]),observed_max_error=float(abs(z-b).max()),gaps=int((np.diff(t)>2).sum()),models={})
  if p:
   logits=p(hist(x))[0];actions={tag:logits.tanh()[0].numpy()}
   mods={}
   for f,col in [('age',[43,44,45]),('front',[10,12]),('rear',[9,11]),('onewheel',[18]),('wheels',[15,18]),('pitch',[1]),('recovered',[10,12])]:
    v=x.clone()
    if f=='age':v[:,:,col]=.4
    elif f in ('onewheel','wheels','pitch'):v[:,:,col]*=1.15
    else:
     v[:,:,col]=x[:,:1,col]+.7*(x[:,:,col]-x[:,:1,col])
     if f=='recovered':v[:,15:]=x[:,15:]
    mods[f]=p(hist(v))[0].tanh()[0].numpy()
   mods['nohistory']=p(hist(x).reshape(-1,1,230))[0].tanh()[:,0].numpy()
   r['sensitivity_max']={nm:np.max(abs(v-actions[tag]),0).tolist() for nm,v in mods.items()}
   r['logit_peak']=logits.abs().max().item()
  else:
   from drep import replay as old
   from chain80 import forward
   actions={'V78':forward('frozen/78/winner.pt',x)[0][0],'H1':old('H1/minute_05.pt',x,2)[0],'dyn0':old('dyn0.pt',x,2)[0]}
  dense=np.arange(t[0],t[-1]+1,2);j=np.searchsorted(tt,dense,'right')-1
  hold=q[np.searchsorted(t,dense,'right')-1]
  interp=np.stack([np.interp(dense,t,v) for v in q.T],1)
  for name,y in actions.items():
   u=send(y[ix],q,t);delta=u-b
   h=send(y[j],hold,dense);v=send(y[j],interp,dense)
   np.savez('replays/'+name+'_'+k,time=t,tt=tt,original=a,actual=b,x=x.numpy()[0],q=q,y=y,request=u,can_est=pack(u),dense=dense,hold=h,interp=v,logits=logits[0].numpy() if p else np.empty(0))
   scores={}
   for l,e in zip([10,50,100,150,250,400,500,600],[50,100,150,250,400,500,600,999]):
    w=(t>=l)&(t<e)
    scores[l]=dict(n=int(w.sum()),delta=delta[w].mean(0).tolist(),abs_nm=abs(delta[w]).mean(0).tolist(),sat=(abs(y[ix][w])>.96).mean(0).tolist(),action=(y[ix][w]-a[w]).mean(0).tolist(),can_change=abs(pack(u[w])-pack(b[w])).mean(0).tolist())
   r['models'][name]=dict(first=first(t,delta),windows=scores,fill_rms=float(np.mean((h-v)**2)**.5),persistent_ticks=int((np.max(abs(delta)/[31,31,2,31,31,2],1)>.005).sum()))
  out[k]=r
 write('replays/'+tag,dict(source=file,hash=None if not p else sha(file),records=out))
 print(tag,[(k,r['frames'],r['observed_max_error']) for k,r in out.items()])
if __name__=='__main__':
 for k in sys.argv[1:]:replay(k)

