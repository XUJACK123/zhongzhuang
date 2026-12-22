from real81 import *
import subprocess
def build():
 text=P('../run72/export72.py').read_text()
 cmd=text[text.index("defs='"):text.index("d=C.CDLL")].replace('../run72/host72.c',str(P('host83.c').resolve())).replace('host.so','probe83.so')
 exec(cmd,dict(out=P.cwd(),project=P('../run75/firmware'),subprocess=subprocess))
if not P('probe83.so').exists():build()
probe=C.CDLL(str(P('probe83.so').resolve()))
def measure(t,q,y):
 q=np.ascontiguousarray(q,np.float32);y=np.ascontiguousarray(y,np.float32)
 o=np.empty((len(t),36),np.float32)
 for i,k in enumerate(t):assert probe.probe83(int(k)-10,ptr(q[i]),ptr(y[i]),ptr(o[i]))
 assert np.max(abs(send(y,q,t)-o[:,24:30]))<.0001
 return o
lim=np.array([31,31,2]*2)
def audit(file):
 tag=file.replace('/','_')
 rec={}
 for k in keys:
  x,tt,t,q,a,b,ix=record(k)
  f=np.load('replays/'+tag+'_'+k+'.npz');r=np.load('replays/v81.pt_'+k+'.npz')
  out=measure(t,q,f['y'][ix]);ref=measure(t,q,r['y'][ix])
  delta=out[:,24:30]-ref[:,24:30]
  chain=dict(target=out[:,:6],target_v=out[:,6:12],pre=out[:,12:18],shaft=out[:,18:24],final=out[:,24:30],virtual=out[:,30:36],t=t)
  np.savez_compressed('replays/'+tag+'_'+k+'_chain',**chain)
  def stats(z):return np.mean(abs(z),0).tolist()
  rows={}
  for lo,hi in zip([10,50,100,250,450,650],[50,100,250,450,650,999]):
   m=(t>=lo)&(t<hi)
   rows[lo]=dict(n=int(m.sum()),action=stats((f['y'][ix]-r['y'][ix])[m]),pre_nm=stats((out-ref)[m,12:18]),limited_nm=stats(delta[m]),signed_nm=delta[m].mean(0).tolist(),vs_historical_nm=stats((out[:,24:30]-b)[m]),sat=(abs(out[m,12:18]-out[m,24:30])>1e-5).mean(0).tolist(),changed_CAN_estimate=(pack(out[m,24:30])!=pack(ref[m,24:30])).mean(0).tolist())
  rec[k]=dict(first_vs81_ms=first(t,delta),first_vs_actual_ms=first(t,f['request']-b),mean_abs_action=float(np.mean(abs(f['y']-r['y']))),mean_full_scale=float(np.mean(abs(delta)/lim)),windows=rows)
 write('replays/'+tag+'_delta',rec)
 print(tag,[v['first_vs81_ms'] for v in rec.values()])
if __name__=='__main__':
 for f in sys.argv[1:]:audit(f)
