import run91 as r
from run91 import np,read,write,stage,P,base,left
from report91 import report
import traceback
def paired(tag,files,g,n,seed,span=3,**kw):
 if not kw.get('SWT82'):return orig(tag,files,g,n,seed,span,**kw)
 if not P(tag+'.json').exists():
  r.job(tag,['engine91.py']+files,1400,EVAL79=tag,GROUP79=g,COUNT79=n,TRACE80=1,SPAN81=span,VAL79=seed,**kw)
 a=read(tag)
 assert a['files']==files and a['groups']==g.split() and a['seed']==seed and a['pair_q']<.001 and a['n']==n
 x=np.load(tag+'.npz')['trace'][:,0,30:76].reshape(-1,4,46)
 errors=[float(abs(x[:,i]-x[:,i+1]).max()) for i in (0,2)]
 write(tag+'_pairs',dict(within=errors,cross_source=a['pair_raw']))
 assert max(errors)<.01
 return a
orig=r.sim;r.sim=paired
f='ref030.pt'
try:
 stage('resume_prefix',candidate=f)
 r.prefix(f)
 stage('velocity_ablation')
 for i,student in enumerate(['bc040.pt',f]):
  r.sim('speedcontrol'+str(i),[student,student+'@zero',student+'@truth',student+'@fixed'],'A I field L90 F94 F90 2_100 46_100',48,29195514)
 stage('checkpoint_comparison')
 files=['warm020.pt','bc005.pt','bc020.pt','bc040.pt','bc055.pt','bc075.pt','bc100.pt','ref005.pt','ref030.pt','ref060.pt']
 scores=[]
 for i in range(2):
  x,reg=r.review('screen91_'+str(i),files,29195900+i,30,'A I friction field F90 F94')
  scores.append(x.mean(0))
 y=np.array(scores);gap=y[:,1:,:3]-y[:,:1,:3]
 order=sorted(range(len(files)),key=lambda j:(gap[:,j].min(),y[:,j+1,3:].mean()),reverse=True)
 best=files[order[0]]
 stage('confirm_screen',candidate=best)
 x,reg=r.review('top91',[best],29195905,120,'A I friction field F90 F94 L90 F95')
 qualified=bool((gap[:,order[0]]>=-.05).all() and (x.mean(0)[1,:3]-x.mean(0)[0,:3]>=-.05).all())
 write('resume_selection',dict(file=best,passed=qualified))
 if qualified and read('reward91')['passed'] and left()>8500:
  candidate,lost=r.train(best,1,min(7200,left()-6500))
  if not lost:best=candidate
 if left()>1500:r.review('replicate',[best],29195518,120,'A I field friction L R LR motor short F90 F94 L90 2_100 3_100 46_100 mass heavy light')
 if left()>1000:r.sim('longstand',[base,best],'A I friction field',66,29195516,SECONDS81=15)
 if left()>850:r.sim('sensors',[base,base+'@rollp',best,best+'@rollp',best+'@p2',best+'@n2'],'A I field F94',66,29195517)
 stage('complete_research',research_candidate=best,screen_qualified=qualified)
except Exception as e:
 stage('interrupted',reason=str(e));traceback.print_exc();raise
finally:report()
