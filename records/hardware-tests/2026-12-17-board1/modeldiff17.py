import json,statistics
from pathlib import Path
def match(a,b):
 def iou(x,y):
  l,t,r,d=x['bbox'];L,T,R,D=y['bbox']
  i=max(0,min(r,R)-max(l,L))*max(0,min(d,D)-max(t,T))
  return i/max(1,(r-l)*(d-t)+(R-L)*(D-T)-i)
 hits=[];used=set();taken=set()
 for q,i,j in sorted(((iou(x,y),i,j) for i,x in enumerate(a) for j,y in enumerate(b) if x['category']==y['category']),reverse=True):
  if q<.5 or i in used or j in taken:continue
  used.add(i);taken.add(j)
  hits.append(dict(i=i,j=j,iou=round(q,5),confidence_delta=round(abs(a[i]['conf']-b[j]['conf']),4),edge_px=max(abs(x-y) for x,y in zip(a[i]['bbox'],b[j]['bbox']))))
 return hits
a,b=[json.loads(Path(f).read_text())['rows'] for f in ['onnx.json','r17-om.json']]
assert len(a)==len(b)==71
results=[]
for x,y in zip(a,b):
 assert all(x[k]==y[k] for k in ('sha256','scan','image'))
 hits=match(x['boxes'],y['boxes'])
 results.append(dict(scan=x['scan'],image=x['image'],pairs=hits,onnx_only=len(x['boxes'])-len(hits),om_only=len(y['boxes'])-len(hits)))
pairs=[p for r in results for p in r['pairs']]
summary=dict(frames=len(a),onnx=sum(len(r['boxes']) for r in a),om=sum(len(r['boxes']) for r in b),matched=len(pairs),unmatched_frames=sum(bool(r['onnx_only']+r['om_only']) for r in results),max_edge_px=max(p['edge_px'] for p in pairs),max_conf_delta=max(p['confidence_delta'] for p in pairs),min_iou=min(p['iou'] for p in pairs),median_detect_ms=[round(statistics.median(x['ms'] for x in rows),3) for rows in [a,b]])
print(summary)
Path('model-diff.json').write_text(json.dumps(dict(summary=summary,frames=results),indent=1))
