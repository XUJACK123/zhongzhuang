import torch,numpy as np,json
from pathlib import Path
def params(fold):
 obj=json.load(open(Path(__file__).resolve().parent/'actuator_cv.json'))
 return np.array([[a[fold]['tau_ms'],*a[fold]['coeff']] for a in obj])
def replace(drv,fold,weight):
 # blend fitted and legacy integrated shaft dynamics; retain state, command history and driver order
 t=drv.endpoint.new_tensor;mask=t(weight).reshape(-1,1)
 par=t(params(fold))
 nominal=drv.gain.clone()
 tau=drv.tau.clone();delay=drv.delay.clone()
 drv.tau=tau*(1-mask)+mask*par[:,0]
 drv.delay=delay*(1-mask)
 from hero_fold_plant import motoring_envelope
 def segment(request,rate,ms,state):
  u=motoring_envelope(request,rate,drv.slope,drv.onset)
  f=1-((rate[:,:4].abs()-drv.start)/drv.span).clamp(0,1)
  a=u[:,:4]
  legacy=torch.cat([torch.where(a*rate[:,:4]>0,a*f,a),u[:,4:]],1)*drv.gain
  motor_speed=(rate.abs()/rate.new_tensor([20,20,20,20,50,50])).clamp_max(1.)
  demand=request[:,:4].abs().sum(1,keepdim=True)/100
  fitted=u*(par[:,1]+motor_speed*par[:,2]+demand*par[:,3])*(drv.gain/nominal)
  target=legacy+mask*(fitted-legacy)
  delta=(target-state)*(-torch.expm1(-ms/drv.tau))
  return state+delta,target*ms-delta*drv.tau
 def step(cmd,rate):
  mid,v=segment(drv.previous,rate,drv.delay,drv.endpoint)
  end,z=segment(cmd,rate,2-drv.delay,mid)
  drv.previous.copy_(cmd);drv.endpoint.copy_(end)
  return (v+z)*.5
 drv.step=step
 def midpoint(cmd,rate):
  lag=drv.delay.clamp(0,1)
  mid,_=segment(drv.previous,rate,lag,drv.endpoint)
  end,_=segment(cmd,rate,1-lag,mid)
  return end[:,[3,2,5,1,0,4]]
 drv.mid79=midpoint

