import torch,numpy as np,ctypes as C
from pathlib import Path
root=Path(__file__).resolve().parent
host=C.CDLL(str(root/'frozen/78/host.so'),mode=C.RTLD_GLOBAL)
lib=C.CDLL(str(root/'batch80.so'))
def ptr(a):return C.c_void_p(a.ctypes.data)
def attach(w,mode='apply'):
 original=w.drive.step;out=np.zeros((w.n,24),np.float32)
 def drive(cmd,rate):
  state=torch.cat([w.dev.q,w.obs.qd,w.action],1).contiguous().cpu().numpy()
  assert lib.offline_batch(w.n,2*w.j,ptr(state),ptr(out))
  u=cmd.new_tensor(out[:,:6])[:,[4,3,0,1,5,2]]
  return original(u,rate)
 w.drive.step=drive

