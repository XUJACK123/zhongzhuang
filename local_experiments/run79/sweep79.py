from base75 import *
from pathlib import Path as P
import warp as wp
from guard79 import rx79
from common import pose,cmd
ROOT=P(__file__).resolve().parent
tag=os.getenv('RUN79','probe')
from contact79 import install_contact,contact_design
seed79=int(os.getenv('SEED79','79001'))
size=int(os.getenv('SIZE79','6'))
def read79(v):
 data=json.load(open(ROOT/('frozen/trial'+v+'.json')));m={j['elapsed']:j for j in data['frames']}
 g=m[10]['gravity'];q=np.array(m[10]['q']);start=np.r_[np.arctan2(-g[1],-g[2]),np.arcsin(g[0]),q[[0,1,3,4]]]
 sent={k:np.array(j['limited'])[[4,3,0,1,5,2]] for k,j in m.items() if j['mode']==3}
 for j in data['policy'][1:]:
  a=(np.array(j['x'][31:37])*([31,31,2]*2))[[4,3,1,0,5,2]]
  k=j['elapsed']-2
  if k in sent:assert abs(sent[k]-a).max()<.002
  sent[k]=a
 t=sorted(sent);u=np.stack([sent[k] for k in t]);ts=np.arange(10,data['fault_tick']-data['trigger'],2)
 f=[k for k in sorted(m) if k>=10]
 feedback=np.array([m[k]['feedback'] for k in f])*np.array([-1.261575,-1.261575,.3*15.88/(3591/187),1.261575,1.261575,-.3*15.88/(3591/187)])
 def interp(t,u):return np.stack([np.interp(ts,t,v) for v in u.T],1)
 return start,[interp(t,u),u[np.searchsorted(t,ts,'right')-1],interp(f,feedback)[:,[4,3,0,1,5,2]]]
def assemble():
 from simulation.hero_replay import tape
 cases=[read79(v) for v in ('72','72b','78')]
 for k in ['B01','B02','B03','B04']:
  a,u,y,_=tape(V0,k);cases.append((a,[u,u,y]))
 cases.append((pose,[cmd]*3))
 for mm in [114,100]:
  a,_,u,_=old(mm);cases.append((a,[u]*3))
 return cases
def design():
 g=grid();rng=np.random.default_rng(seed79)
 p=rng.uniform([.92,-.022,-.018,.94,.82,.7,.6,.87,.70,.65,.68,-.65],[1.36,.008,.012,1.06,1.34,1.7,1.7,1.05,1.22,1.22,1.35,.65],(size,12))
 p[:2]=g['A'],g['I']
 return p
def run(ep,sim,rows,V,work):
 from training.ppo.world import World
 from evaluation.ablation_eval import MAPPING
 e=ep.env.e;n=len(e.drive);dev=e.drive.device
 print('plant',e.mj.geom_size[sim.ctx.wheels],e.mj.geom_pos[sim.ctx.belly],sim.ctx.belly,e.mj.geom_type[sim.ctx.belly])
 print('shape',[(k,wp.to_torch(getattr(e.wmodel,k)).shape) for k in ('geom_pos','geom_solref','geom_solimp','geom_friction')])
 print('actuator',e.v2_response.gain[:1],e.v2_response.tau[:1],e.v2_response.delay[:1])
 print('case',work,n)
 original=e._reported_positions
 init=original(e.qpos[:,7:]).clone()
 delta=torch.zeros_like(init);delta[:,[0,1,3,4]]=e.drive.new_tensor(starts.repeat(4,0)[:,2:])-init[:,[0,1,3,4]]
 e._reported_positions=lambda q:original(q)+delta
 e.observer.last_q.copy_(init+delta)
 w=World(ep,sim,rows,V,MAPPING,steps=76)
 ticks=[];acts=[];obs=[];vs=[]
 u=e.drive.new_tensor(np.stack([np.pad(b[:380],((0,max(0,380-len(b))),(0,0))) for a,bs in cases for i in range(size) for b in bs+[bs[0]]]))
 import ctypes as C
 lib=C.CDLL(str((ROOT/'frozen/78/host.so').resolve()));assert lib.golden()
 def ptr(x):return C.c_void_p(x.ctypes.data)
 factor=e.drive.new_tensor([31,31,2]*2)
 act=np.zeros((n//4,6),np.float32);d=w.dev
 def drive(c,r):
  j=w.j;w.j+=1
  v=u[:,j].clone()
  guard=w.stop.step(10+j*2,d.q,w.obs.qd,d.valid,w.obs.xy,d.quat,d.confidence[:,0].isfinite())
  guard=guard|rx79(w)
  w.stop.when.masked_fill_(guard&(w.stop.when<0),10+2*j)
  v[3::4]=c.clamp(-w.caps[j],w.caps[j]).masked_fill((guard|w.env.done|w.done)[:,None],0.)[3::4]
  w.features.record_motor(v,r)
  ticks.append(torch.cat([d.q,w.obs.qd,-w.env.rotation(d.quat)[:,2],w.drive.endpoint,e.rollout_omega],1))
  vs.append(v)
  return w.base(v,r)
 w.drive.step=drive
 for i in range(76):
  x=w.features.read()[0]
  packet=torch.cat([x[:,:3]*4,x[:,3:9],d.q,w.obs.qd,x[:,19:25],w.obs.xy,w.env.angles(d.quat)[:,2:3],x[:,31:37]*factor,x[:,37:43]*factor,x[:,43:46]*5],1)[3::4].contiguous().cpu().numpy()
  assert lib.policies(len(act),int(i==0),ptr(packet),ptr(act))
  a=w.zero.clone();a[3::4]=a.new_tensor(act)
  obs.append(x.clone());acts.append(a[3::4].clone());w.advance(a)
 def cpu(a):return torch.stack(a,1).cpu().numpy()
 x=cpu(ticks).reshape(len(cases),size,4,380,-1)
 np.savez(ROOT/(tag+'.npz'),contact=contact_design(size,seed79),x=x,p=params,actions=cpu(acts),inputs=cpu(obs),sent=cpu(vs),when=w.stop.when.cpu().numpy(),work=str(work),offset=delta.cpu().numpy())
 print('saved',tag,x.shape,np.isfinite(x).mean())
def hook(d,t):
 global cases,params,starts
 cases=assemble();params=design()
 starts=np.repeat(np.stack([x[0] for x in cases]),size,0)
 materialize();install75()
 install_contact(np.tile(contact_design(size,seed79),(len(cases),1)).repeat(4,0))
 orig=d.draws
 def draws(V,domain):
  a,b=orig(V,domain);return a[:3]*(size*len(cases)//3)+a[size*len(cases):],b
 d.draws=draws
 d.measured_starts=lambda V,rows,work:starts.copy()
 idle=d.settle.idle
 def before(env,path):
  e=env.e;sim=env
  import types
  sim=types.SimpleNamespace(ctx=ctx[0])
  setup(e,sim,np.zeros(len(e.drive),int))
  p=np.tile(params,(len(cases),1)).repeat(4,0)
  plant(e,sim,p[:,3:]);mass75(e,p,np.ones((len(p),7)),path)
  idle(env,path)
 ctx=[];prep=d.prepare
 def prepare(sim,*args):ctx.append(sim.ctx);return prep(sim,*args)
 d.prepare=prepare;d.settle.idle=before;t.run=run
if __name__=='__main__':
 import inspect,common
 (ROOT/'runs').mkdir(exist_ok=True)
 env=dict(vars(common),ROOT=ROOT)
 src=inspect.getsource(launch).replace(".read_text().replace('from evaluation", """.read_text().replace("work=V/'runs'", "work=Path("+repr(str(ROOT)) +")/'runs'").replace('from evaluation""")
 exec(src,env);env['launch'](hook,10*size)

