import json,time
from pathlib import Path as P
def report():
 def get(k):
  f=P(k+'.json')
  return json.loads(f.read_text()) if f.exists() else {}
 s=get('status91')
 rows=[json.loads(a) for a in P('events91.jsonl').read_text().splitlines()]
 validation=get('../run90/physics_validation')
 decisions={a.stem:json.loads(a.read_text()) for a in P('.').glob('*_decision.json')}
 archive=[a for a in rows if 'updates' in a]
 write=lambda k,v:P(k+'.json').write_text(json.dumps(v,indent=2,ensure_ascii=False))
 write('training_summary',dict(status=s,events=rows,checks=decisions))
 from chain91 import allchains
 allchains()
 gaps=list(validation.get('missing',[]))
 if not get('physics_validation').get('passed'):gaps.append('V91 independent physical validation not established')
 if not get('recovery91'):gaps.append('missing paired prefix evaluation')
 if not get('formal_blind'):gaps.append('blind testing withheld pending prerequisites')
 write('final_acceptance',dict(release=not gaps and get('formal_blind').get('passed',False),missing=gaps,student_evaluated=P('research_student91.pt').exists(),formal_blind=bool(get('formal_blind'))))
 r=['# V91 离线研究','当前阶段 '+s.get('stage','unknown'),'本轮未获实车资格。既有物理验证不完整，本轮未独立证明三次失败可纠正。未烧录。','保存更新记录 '+str(len(archive))+' 条。','旧物理验证缺口 '+str(validation.get('missing'))]
 for group,item in decisions.items():
  r+=['## '+group,'每组 '+str(item['n'])+' 次，依次为 '+', '.join(item['groups'])]
  for f,y in zip(item['files'],item['success']):r+=[f+'  '+str(y)]
 for k in ['teacher91','reward91','recovery91']:
  if get(k):r+=['['+k+']('+k+'.json)']
 P('V91_REPORT.md').write_text('\n\n'.join(r))
if __name__=='__main__':report()
