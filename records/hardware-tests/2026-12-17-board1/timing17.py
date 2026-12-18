import subprocess,sys,platform,time,os,json,ctypes,hashlib
from pathlib import Path
root=Path(__file__).resolve().parent
win=os.name=='nt'
code=root.parent/'board1-1216/code' if win else root/'code'
inputs=root.parent/'board1-frozen' if win else root/'inputs'
side='windows' if win else 'atlas'
os.chdir(code)
def cpu():
 if win:
  a,b,c=[ctypes.c_ulonglong() for i in range(3)]
  assert ctypes.windll.kernel32.GetSystemTimes(*map(ctypes.byref,[a,b,c]))
  return a.value,b.value+c.value
 t=list(map(int,Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
 return t[3]+t[4],sum(t)
scans=sorted(x for x in inputs.iterdir() if (x/'views.json').exists())
assert len(scans)==8
if 'model' in sys.argv:
 import cv2,numpy
 sys.path.insert(0,str(code/'app/src/vision'))
 from blocks_detector import BlocksDetector
 kind='onnx' if win else 'om'
 model=code/'app/assets/models/blocks4/v3'/('best.onnx' if win else 'blocks4_yolov8n.om')
 net=BlocksDetector(model,backend=kind)
 rows=[]
 for d in scans:
  for v in json.loads((d/'views.json').read_text()):
   f=d/v['image'];im=cv2.imread(str(f))
   start=time.perf_counter();found=net.detect(im,conf=0.25)
   rows.append(dict(scan=d.name,image=f.name,sha256=hashlib.sha256(f.read_bytes()).hexdigest(),ms=round((time.perf_counter()-start)*1000,3),boxes=found))
 (root/(kind+'.json')).write_text(json.dumps(dict(version=platform.python_version(),cv=cv2.__version__,numpy=numpy.__version__,model=hashlib.sha256(model.read_bytes()).hexdigest(),rows=rows),default=lambda x:x.tolist()))
 sys.exit()
env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
for k in ['ARM_APP','ARM_MAP']:env.pop(k,None)
stats=[]
for i in ([1,2] if win else [2]):
 dst=root/f'{side}{i}.json'
 t=time.time();a,b=cpu()
 with dst.with_suffix('.log').open('w') as f:
  subprocess.run([sys.executable,'dev/tools/solve_replay.py','--out',str(dst),*map(str,scans)],stdout=f,stderr=subprocess.STDOUT,check=True,env=env)
 c,d=cpu()
 stats.append(dict(run=i,elapsed=time.time()-t,cpu_percent=round(100*(1-(c-a)/(d-b)),2),node=platform.node(),cores=os.cpu_count()))
 print(stats[-1],flush=True)
 data=json.loads(dst.read_text())['scans']
 assert len(data)==8 and all('error' not in s and len(s['took_s'])==6 for s in data.values())
 (root/(side+'-load.json')).write_text(json.dumps(stats))
