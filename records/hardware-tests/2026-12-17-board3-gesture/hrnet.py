import json,sys,hashlib,platform
from pathlib import Path
import cv2,numpy as np
sys.path.insert(0,str(Path('code/app/src').resolve()))
from hardware import models as M
cfg=json.loads(Path('code/app/config/interaction.json').read_text())['gesture']
labels=cfg['labels']
neg=json.loads(Path('gs-candidates.json').read_text())
items=[]
for i,r in enumerate(neg):
 f=Path(f'background/{i:02d}.jpg')
 assert hashlib.sha256(f.read_bytes()).hexdigest()==r['sha']
 items.append((f,'none',r['path']))
if len(sys.argv)>1:
 d=Path(sys.argv[1])
 for k in labels:
  files=sorted((d/k).glob('*.jpg'));assert len(files)>=7
  for i in np.linspace(round(.1*len(files)),round(.9*len(files))-1,5,dtype=int):
   f=files[i];items.append((f,k,str(f.relative_to(d))))
 images=[cv2.resize(cv2.imread(str(f)),(200,150)) for f,k,n in items if k!='none']
 cv2.imwrite('out-hands.jpg',np.vstack([np.hstack(images[i:i+5]) for i in range(0,len(images),5)]))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
assert len({sha(f) for f,_,_ in items})==len(items)
model=M.Models({'gesture':M.MODELS['gesture']}).get('gesture')
rows=[]
for f,label,name in items:
 image=M.decode(f.read_bytes())
 found,elapsed=model.detect(image)
 assert len(found)==1
 row=found[0]
 rows.append(dict(source=name,truth=label,sha256=sha(f),ms=round(elapsed*1000,3),**row))
res=dict(node=platform.node(),python=platform.python_version(),opencv=cv2.__version__,numpy=np.__version__,model=sha(Path('code/data/models/gesture_hrnet/hrnet.om')),config=cfg,crop=M.GESTURE_VIEW,rows=rows)
Path('out-gesture.json').write_text(json.dumps(res,indent=1,ensure_ascii=False))
print(len(rows),model.info())
