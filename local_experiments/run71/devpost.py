"""Independent rescoring and stage identification on 102 x 5 development conditions."""
from pathlib import Path
import json,sys,numpy as np,collections,os
home=Path(__file__).resolve().parent
sys.path.insert(0,str(home.parent/'candidate63'))
from evaluation.score_v3 import score_v3
from catalog import table,sha
def read(p):return json.loads(p.read_text())
def stages(s,leg,when,score,slip=None):
 end=min([10001,*score['faults_ms'].values(),int(when) if when>=0 else 10001])
 t=s[:,0]
 valid=(t<end)&(t>0)
 foot=(s[:,6:8]<=8).all(1)&(s[:,8:10].min(1)>=.12)&(s[:,8:10].sum(1)>=.55)
 validlegs=valid[1:1+len(leg)]
 def hit(ok,n):
  return bool(len(ok)>=n and np.convolve(ok.astype(int),np.ones(n),'valid').max()>=n)
 fold=hit((leg.max(1)<.18)&validlegs,3)
 low=hit(foot&(s[:,3]>=20)&valid,5)
 high=hit(foot&(s[:,3]>=80)&valid,5)
 result=dict(start=end>160,ongoing=end>360,fold=fold,low=low,high=high,**{k:score[k] for k in ['s1','s3','s5']})
 result['first_miss']=next((k for k,v in result.items() if not v),'pass')
 if slip is not None:
  wheel=validlegs[:,None]&(s[1:1+len(leg),8:10]>.06)
  result['slip']=hit(((slip>.7)&wheel).any(1),5)
  result['slip_peak']=float(np.max(slip*wheel))
 result['end']=end
 result['fault']=min(score['faults_ms'],key=score['faults_ms'].get) if score['faults_ms'] else 'clean'
 return result
def analyze(path):
 with np.load(path/'development.npz') as a:
  states=a['states'];when=a['when'];lengths=a['lengths'];slip=a['slip'];friction=a['friction']
 scores=read(path/'scores.json')
 assert len(scores)==2040 and len(states)==2040
 assert all(s==score_v3(x[:,:15],x[:,15:17],x[:,17:]) for x,s in zip(states,scores))
 assert np.array_equal(friction,np.repeat(friction[::4],4,0))
 meta=read(path/'development.json')
 for i in [1,2,3]:assert sha(path/f'minute_{5*i:02d}.pt')==meta['models'][i]['sha256']
 tags=['N','NJ','32D','32J','122D']
 details=[]
 for i,(s,l,t,q,v) in enumerate(zip(states,lengths,when,scores,slip)):
  details.append(dict(lane=i,profile=tags[i%20//4],model=i%4,kind='near' if i//20<36 else 'other' if i//20<72 else 'low',**stages(s,l,t,q,v)))
 table_at(path/'cases.csv',details)
 def group(a):
  return dict(n=len(a),**{k:sum(r[k] for r in a) for k in ['start','ongoing','fold','low','high','s1','s3','s5','slip']},first=dict(collections.Counter(r['first_miss'] for r in a)),fault=dict(collections.Counter(r['fault'] for r in a)))
 result={}
 for i in range(4):
  a=details[i::4]
  result[i]=dict(all=group(a),**{k:group([r for r in a if k in [r['profile'],r['kind']]]) for k in tags+['near','other','low']})
  r=result[i]
  r['gains']=sum(y['s5'] and not x['s5'] for x,y in zip(details[::4],a))
  r['lost']=sum(x['s5'] and not y['s5'] for x,y in zip(details[::4],a))
  r['keep']=r['N']['s5']>=result[0]['N']['s5']-5
  r['merit']=r['all']['s5']+r['32J']['s5']+r['122D']['s5']+.1*r['all']['ongoing']
  print(i,[r['all'][k] for k in ['start','ongoing','fold','low','high','s5']],[r[k]['s5'] for k in tags],r['keep'])
 best=max(range(4),key=lambda i:(result[i]['keep'],result[i]['merit']))
 (path/'stage_review.json').write_text(json.dumps(dict(groups=result,best=best),indent=2))
 print('selected',best)
 return best,details,scores
def table_at(p,details):
 import csv
 with p.open('w',newline='',encoding='utf-8-sig') as f:
  w=csv.DictWriter(f,details[0].keys());w.writeheader();w.writerows(details)
if __name__=='__main__':analyze(home/sys.argv[1])

