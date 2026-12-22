"""Keep matching requested poses while preserving independent settled states per physics group."""
import inspect,textwrap,torch,numpy as np,json
def install(base):
 base.inspect=inspect
 src=inspect.getsource(base.launch75)
 ix=src.index("  def paired(")
 end=src.index("  d.prepare=",ix)
 src=src[:ix]+"""  def paired(e,m,work):
   width=int(__import__('os').environ.get('PAIR80','1'))
   assert m%width==0
   if width>1:
    import warp as wp
    for a in (e.qpos,e.qvel,e.v2_break_state,wp.to_torch(e.data.qacc_warmstart),e.observer.qd,e.observer.velocity,e.observer.xy,e.observer.last_q):
     a.copy_(a[::width].repeat_interleave(width,0))
   q=e.qpos
   spread=(q-q[::m].repeat_interleave(m,0)).abs().max()
   (work/'rest_spread.json').write_text(json.dumps({'max':float(spread),'within_model_group':width}))
  oldcheck='assert torch.equal(init,init[::m].repeat_interleave(m,0))'
  code=inspect.getsource(prep)
  assert oldcheck in code
  gd=prep.__globals__.copy()
  exec(code.replace(oldcheck,"assert torch.isfinite(init).all() and np.array_equal(target,target[::m].repeat(m,0))"),gd)
  prep=gd['prepare']
"""+src[end:]
 exec(src,base.__dict__)
 return base.launch75
def patchscore(w):
 from balance76 import mass_scale
 scale=mass_scale(w.e)
 original=w.score
 def score():
  q=original()
  q[:,8:10]/=scale[:,None]
  return q
 w.score=score
 return scale



