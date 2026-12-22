from student91 import *
import sys
import teach91
p=model(sys.argv[1],'cuda')
_,batch,_=teach91.batches()
z=np.load('dagger91.npz')['trace'].reshape(-1,4,190,83)
ok=teach91.good('dagger91').reshape(-1,4)
H=[];Y=[]
for j,i in enumerate([10,30,60],1):
 take=ok[:,j]&~ok[:,0]
 if not take.any():continue
 X=t.tensor(z[take,j],device='cuda')
 H.append(p.features(X[:,i-4:i+24,30:55]).unfold(1,5,1).transpose(-1,-2).flatten(0,1))
 Y.append(X[:,i:i+24,24:30].flatten(0,1))
event(stage='reteach_samples',n=sum(len(h) for h in H))
op=t.optim.Adam(p.actor.parameters(),lr=1e-5)
if H:H=t.cat(H);Y=t.cat(Y)
start=time.monotonic();mark=300;it=0
while mark<=3600:
 h,a,_=batch(0,768);g,b,_=batch(1,256)
 h=t.cat([h,g]);a=t.cat([a,b])
 if len(H):
  idx=t.randint(len(H),(384,),device='cuda')
  h=t.cat([h,H[idx]]);a=t.cat([a,Y[idx]])
 loss=nn.functional.smooth_l1_loss(p(h)[0].tanh(),a,beta=.002)
 op.zero_grad();loss.backward();nn.utils.clip_grad_norm_(p.actor.parameters(),.5,error_if_nonfinite=True);op.step();it+=1
 if time.monotonic()-start>=mark:
  name='ref%03d.pt'%(mark//60)
  atomic(dict(v91=p.state_dict(),refine_opt=op.state_dict(),parent=sys.argv[1],seconds=mark),name)
  replay(name);event(stage='refine',file=name,updates=it,seconds=mark);mark+=300
