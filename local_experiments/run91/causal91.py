from chain83 import *
def fit(k):
 x,tt,t,q,a,b,ix=record(k)
 raw=x[0].numpy()
 yy=np.load('real91/research_best_'+k+'.npz')['action']
 dense=np.arange(10,t[-1]+1,2);ids=np.searchsorted(t,dense,side='right')-1
 qi=np.stack([np.interp(dense,t,c) for c in q.T],1)
 u=yy[np.searchsorted(tt,dense,'right')-1]
 s={}
 for name,j,tv,acts in [('recorded',q,t,yy[ix]),('hold',q[ids],dense,u),('interp',qi,dense,u)]:
  alpha=np.stack([send(np.clip(acts+e*.01,-1,1),j,tv) for e in np.r_[np.eye(6),-np.eye(6)]])
  fixed=abs(alpha-send(acts,j,tv)).max(0)<1e-5
  s[name]={}
  for lo,hi in [(50,350),(350,450),(450,600),(600,680)]:
   z=(tv>=lo)&(tv<hi);both=fixed[z][:,[0,4]].all(1)
   s[name][lo]=dict(total=int(z.sum()),both=int(both.sum()),fraction=float(both.mean()),all6=fixed[z].mean(0).tolist())
 # causal readout model from limited requests only. Latency and filter response estimated without fitting mechanical output.
 order=[1,0,2,3,4,5]
 frames=[r for r in read("frozen/trial"+k)['frames'] if r['elapsed']>=10 and r['mode']==3 and r['mask'][0]==3]
 obs=raw[:,37:43]*lim
 assert np.isin(tt,t).all()
 ages=np.array([v['motor_age'] for v in frames])[np.searchsorted(t,tt)][:,order]
 def design(lag,tau):
  ms=np.arange(0,tt[-1]+1)
  ind=np.searchsorted(t,ms-lag-1,side='right')-1
  demand=np.where((ind>=0)[:,None],b[ind][:,order],0.)
  curr=demand[0]*0;ys=[]
  for z in demand:
   curr=curr+(z-curr)*(1-np.exp(-1/tau))
   ys.append(curr)
  return np.array(ys)[(tt[:,None]-ages).clip(0),np.arange(6)]
 return s,np.array([design(l,tau) for l,tau in grid]),obs
grid=[(l,tau) for l in [0,1,2,3,4,5,6,8] for tau in [.5,1,2,3,5,8,12,20]]
z=[fit(k) for k in keys]
out={}
for m,k in enumerate(keys):
 train=[i for i in range(3) if i!=m]
 a=np.concatenate([z[i][1] for i in train],1);b=np.vstack([z[i][2] for i in train])
 gain=(a*b).sum(1)/(a*a).sum(1).clip(1e-9)
 best=np.square(a*gain[:,None,:]-b).mean(1).argmin(0)
 f=gain[best,np.arange(6)]
 pred=z[m][1][best,:,np.arange(6)].T*f
 truth=z[m][2]
 rmse=np.mean((pred-truth)**2,0)**.5
 out[k]=dict(config=[[*grid[i],g] for i,g in zip(best,f)],rmse=rmse.tolist(),relative=(rmse/np.sqrt(np.mean(truth**2,0))).tolist(),sensitivity=z[m][0])
 print(k,np.round(out[k]['relative'],3),[round(row[450]['fraction'],3) for row in z[m][0].values()])
write('causal91_cv',dict(rows=out,fit_order='RB RF RW LB LF LW',scope='whole-trial holdout, policy feedback scaled by nominal limits, no mechanical labels. Causal zero order hold. State interpolation is sensitivity only.'))

