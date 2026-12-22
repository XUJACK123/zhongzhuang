import numpy as np,warp as wp
def install_contact(params):
 import v2_runtime
 orig=v2_runtime.install
 def init(e,spec,ctx):
  from simulation.candidate import shape,CROWN_M
  a=e.drive.new_tensor(params)
  assert len(a)==len(e.drive)
  ids=list(ctx.belly);wh=list(ctx.wheels);ground=[int(ctx.floor)]+wh
  for name in ['geom_pos','geom_solref','geom_solimp']:
   obj=getattr(e.wmodel,name);x=wp.to_torch(obj)
   if len(x)==1:
    x=x.repeat(len(a),1,1);setattr(e.wmodel,name,wp.from_torch(x,dtype=obj.dtype))
   assert len(x)==len(a)
   if name=='geom_pos':
    b=x[:,ids,0]
    x[:,ids,2]+=shape(b,a[:,0:1],a[:,1:2])-shape(b,CROWN_M,0.)
    e.underside_positions=x[:,ids,:]
   elif name=='geom_solref':
    x[:,ground,0]=a[:,2:3].where(a[:,2:3]>0,x[:,ground,0])
   else:
    x[:,ground,:2]=a[:,3:4,None].where(a[:,2:3,None]>0,x[:,ground,:2])
  return orig(e,spec,ctx)
 v2_runtime.install=init
def contact_design(size,seed):
 rng=np.random.default_rng(seed)
 x=np.zeros((size,4));x[:,0]=.00125
 x[2:,:2]=rng.uniform([0,-.055],[.004,.055],(size-2,2))
 x[3::2,2:]=rng.uniform([.004,.7],[.016,.95],(len(x[3::2]),2))
 return x
