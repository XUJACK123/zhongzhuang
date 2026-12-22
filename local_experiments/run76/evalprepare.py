"""Keep matching requested poses while preserving independent settled states per physics group."""
import inspect,textwrap,torch,numpy as np,json
def install(base,width):
 base.base_width=width
 base.inspect=inspect
 src=inspect.getsource(base.launch75)
 ix=src.index("  def paired(")
 end=src.index("  d.prepare=",ix)
 src=src[:ix]+"""  def paired(e,m,work):
   pair(e,base_width,work)
   q=e.qpos
   spread=(q-q[::m].repeat_interleave(m,0)).abs().max()
   (work/'rest_spread.json').write_text(json.dumps({'max':float(spread),'overwrite':False}))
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

