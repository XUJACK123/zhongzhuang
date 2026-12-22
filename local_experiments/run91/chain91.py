from chain83 import measure,record,keys,write,send,np,P
def compute(name):
 out={}
 for k in keys:
  _,tt,t,q,a,b,ix=record(k)
  d=np.load('real91/'+name+'_'+k+'.npz')
  y=d['action'];z=measure(t,q,y[ix])
  assert abs(z[:,24:30]-d['request']).max()<.0001
  dense=np.arange(10,t[-1]+1,2);j=np.searchsorted(t,dense,'right')-1
  u=y[np.searchsorted(tt,dense,'right')-1]
  hold=send(u,q[j],dense)
  interp=send(u,np.stack([np.interp(dense,t,col) for col in q.T],1),dense)
  np.savez_compressed('real91/'+name+'_'+k+'_chain.npz',t=t,pre=z[:,12:18],shaft=z[:,18:24],limited=z[:,24:30],dense=dense,hold=hold,interp=interp)
  out[k]=dict(saturation=(abs(z[:,12:18]-z[:,24:30])>.00001).mean(0).tolist(),gap_sensitivity=abs(hold-interp).mean(0).tolist(),samples=len(t))
 write('real91/'+name+'_chain',out)
def allchains():
 for f in P('real91').glob('*.json'):
  if not f.stem.endswith('_chain') and not f.with_name(f.stem+'_chain.json').exists():compute(f.stem)
if __name__=='__main__':allchains()
