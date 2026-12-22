import torch
def rejected(amps,age):
 return ((~torch.isfinite(amps))|(amps.abs()>amps.new_tensor([27.,27.,10.,27.,27.,10.]))|(age>6)|(age<0)|~torch.isfinite(age)).any(1)
def rx79(w):
 d=w.dev
 amps=w.drive.endpoint[:,w.features.order]/w.drive.endpoint.new_tensor([1.261575,1.261575,.3*15.88/(3591/187)]*2)
 return rejected(amps,d.age[d.ms].float())

