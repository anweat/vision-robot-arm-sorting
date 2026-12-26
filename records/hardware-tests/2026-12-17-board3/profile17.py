"""Time two pinned detectors on stored JPEGs only. No camera, microphone or arm."""
import json, os, sys, time, hashlib, platform, statistics
from pathlib import Path
import cv2
import numpy as np

root = Path(__file__).resolve().parent
vision = root / 'code/app/src/vision'
sys.path.insert(0, str(vision))
import blocks_detector as B
import official_garbage as O

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def locate(name):
    for folder in (Path('/root/arm-app/models'), Path('/root/arm-app/data/models'), root/'code/app/assets/models'):
        path = folder / name
        if path.is_file():
            return path
    raise FileNotFoundError(name)

def run(name, net, image):
    start = time.perf_counter_ns()
    if name == 'official':
        img, ratio, pad = O.letterbox(image)
        tensor = np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1), dtype=np.float16)[None] / np.float16(255)
    else:
        tensor, ratio, pad = B.preprocess(image)
    prepared = time.perf_counter_ns()
    output = net.session.infer([tensor])[0]
    inferred = time.perf_counter_ns()
    decoder = O.decode if name == 'official' else B.decode
    found = decoder(np.asarray(output), ratio, pad, image.shape[:2])
    end = time.perf_counter_ns()
    return found, dict(pre_ms=(prepared-start)/1e6, infer_ms=(inferred-prepared)/1e6,
                       post_ms=(end-inferred)/1e6, total_ms=(end-start)/1e6)

def main():
    paths = dict(official=locate('official_arm/yolov5s_bs1.om'), blocks4=locate('blocks4/v3/blocks4_yolov8n.om'))
    files = [sorted(p.glob('*.jpg'))[0] for p in sorted((root/'inputs').iterdir()) if p.is_dir()]
    assert len(files) == 8
    images = [cv2.imread(str(f)) for f in files]
    assert all(im is not None for im in images)
    nets = dict(official=O.OfficialGarbage(paths['official']), blocks4=B.BlocksDetector(paths['blocks4'], backend='om'))
    results = dict(host=platform.node(), python=platform.python_version(), numpy=np.__version__, opencv=cv2.__version__,
                   load_start=os.getloadavg(), cpu_count=os.cpu_count(), model_sha256={k:digest(v) for k,v in paths.items()},
                   source_sha256={f.name:digest(f) for f in (vision/'blocks_detector.py',vision/'official_garbage.py')},
                   inputs=[dict(scan=f.parent.name,file=f.name,sha256=digest(f)) for f in files], samples=[], median_ms={})
    for name, net in nets.items():
        for _ in range(3):
            net.detect(images[0])
        for image in images:
            if run(name, net, image)[0] != net.detect(image):
                raise RuntimeError('output mismatch: '+name)
    for repeat in range(4):
        for i, image in enumerate(images):
            for name in (list(nets) if (repeat+i)%2==0 else list(nets)[::-1]):
                boxes, timing = run(name,nets[name],image)
                results['samples'].append(dict(model=name,frame=i,repeat=repeat,boxes=len(boxes),**timing))
    for name in nets:
        rows=[r for r in results['samples'] if r['model']==name]
        results['median_ms'][name]={k:statistics.median(r[k] for r in rows) for k in timing}
    results['load_end']=os.getloadavg()
    print('BOARD3_JSON '+json.dumps(results))

if __name__ == '__main__':
    main()
