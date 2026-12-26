"""Time two pinned detectors on stored JPEGs only. No camera, microphone or arm."""
import json, os, sys, time, hashlib, platform, statistics
from pathlib import Path
import cv2
import numpy as np

root = Path(os.environ.get('BOARD3_REPO', Path(__file__).resolve().parents[2]))
vision = root / 'app/src/vision'
inputs = Path(os.environ.get('BOARD3_INPUTS', root / 'data/board1-frozen'))
sys.path.insert(0, str(vision))
import blocks_detector as B
import official_garbage as O

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def locate(name):
    for folder in (Path('/root/arm-app/models'), Path('/root/arm-app/data/models'), root/'app/assets/models'):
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

def check_host():
    from unittest.mock import Mock
    from types import SimpleNamespace
    detector = B.BlocksDetector(backend='onnx')
    net = SimpleNamespace(session=SimpleNamespace(infer=lambda xs: [detector.raw(xs[0])]))
    official = O.OfficialGarbage.__new__(O.OfficialGarbage)
    official.session = Mock()
    pred = np.zeros((1, 25200, 8), np.float16)
    pred[0, 0] = [200, 200, 40, 40, .9, 1, 0, 0]
    official.session.infer.return_value = [pred]
    rows = []
    for folder in sorted(p for p in inputs.iterdir() if p.is_dir()):
        path = sorted(folder.glob('*.jpg'))[0]
        image = cv2.imread(str(path))
        boxes = detector.detect(image)
        if run('blocks4', net, image)[0] != boxes or run('official', official, image)[0] != official.detect(image):
            raise RuntimeError('detector output mismatch')
        calls = official.session.infer.call_args_list[-2:]
        if not np.array_equal(*(c.args[0][0] for c in calls)):
            raise RuntimeError('official input mismatch')
        official.session.reset_mock()
        rows.append(dict(scan=folder.name, file=path.name, sha256=digest(path), blocks4_boxes=len(boxes)))
    if len(rows) != 8:
        raise ValueError('expected eight scan directories')
    print(json.dumps(dict(mode='host ONNX + mocked official output', python=platform.python_version(),
                          numpy=np.__version__, opencv=cv2.__version__, model_sha256=digest(detector.model),
                          source_sha256={f.name:digest(f) for f in (vision/'blocks_detector.py',vision/'official_garbage.py')},
                          matched_frames=rows), indent=2))


def main():
    if sys.argv[1:] == ['--check-host']:
        return check_host()
    if sys.argv[1:]:
        raise SystemExit('Usage: board3_profile.py [--check-host]')
    paths = dict(official=locate('official_arm/yolov5s_bs1.om'), blocks4=locate('blocks4/v3/blocks4_yolov8n.om'))
    files = [sorted(p.glob('*.jpg'))[0] for p in sorted(inputs.iterdir()) if p.is_dir()]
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
