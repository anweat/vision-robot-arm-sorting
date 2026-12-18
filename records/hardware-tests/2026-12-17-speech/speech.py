import json,hashlib,sys,time,platform,wave,io,tempfile
from pathlib import Path
root=Path.cwd()
sys.path.insert(0,str(root/'code/app/tests'))
from test_hardware import HardwareTest,RemoteError,MI
from audio import asr
from unittest.mock import patch
def digest(b):return hashlib.sha256(b).hexdigest()
expected=json.loads((root/'code/records/hardware-tests/2026-11-19-asr-gesture.json').read_text())['speech']['result']
sample=asr.DEFAULT_DIR/'sample.wav'
original=sample.read_bytes()
with wave.open(io.BytesIO(original),'rb') as w:
 rate=w.getframerate()
 assert w.getnchannels()==1 and w.getsampwidth()==2
 frames=w.getnframes()
 raw=w.readframes(frames)
if rate!=16000:
 import numpy as np,torch,torchaudio
 x=torch.from_numpy(np.frombuffer(raw,dtype='<i2').astype('float32'))/32768
 raw=(torchaudio.functional.resample(x,rate,16000).numpy()*32768).round().clip(-32768,32767).astype('<i2').tobytes()
wav=MI.to_wav(raw)
r=dict(python=platform.python_version(),node=platform.node(),sample_sha256=digest(original),source_rate=rate,seconds=frames/rate,wav_sha256=digest(wav),bytes=len(wav),expected=expected,results=[],sha256={f:digest((sample.parent/f).read_bytes()) for f in ['model.py','vocab.txt','offline_encoder.om']})
case=HardwareTest()
case.setUp()
try:
 with tempfile.TemporaryDirectory() as empty,patch.object(asr,'DEFAULT_DIR',Path(empty)):
  try:case.hw.transcribe(wav)
  except RemoteError as e:r['missing']=e.code
  assert r.get('missing')=='unavailable'
  r['info_ok']=case.hw.info()['node']=='test'
  r['frame_ok']=bool(case.hw.frame()['jpeg'])
 assert r['info_ok'] and r['frame_ok']
 for _ in range(2):
  t=time.monotonic()
  reply=case.hw.transcribe(wav)
  r['results'].append(dict(text=reply['text'],matches=reply['text']==expected,seconds=reply['seconds'],http_s=round(time.monotonic()-t,4)))
finally:
 Path('out-speech.json').write_text(json.dumps(r,ensure_ascii=False,indent=1))
 case.tearDown();case.doCleanups()
assert all(x['matches'] for x in r['results'])
print('passed')
