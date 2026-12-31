"""Paired, single-frame regression against an existing game_1 deployment."""
import json
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
original = Path(sys.argv[1]).expanduser()
frames = sorted(p.parent for p in (original/'outputs').glob('diagnostic_*/result.json')
                if (p.parent/'rgb.png').is_file() and (p.parent/'depth.png').is_file())
if not frames:
    raise SystemExit('No recorded RGB-D frames')


def run(binary, folder, frame):
    report = json.loads(subprocess.check_output(
        [str(binary), '--root', str(folder), '--source', 'rgbd', '--input', str(frame),
         '--yolo', '--headless'], text=True))
    return {k: report[k] for k in ('frame', 'instances', 'poses')}


count = min(len(frames), 24)
valid = oriented = detected = 0
for i in range(count):
    frame = frames[i*(len(frames)-1)//max(1, count-1)]
    before = run(original/'build/game_1_pose', original, frame)
    after = run(root/'build/vision/game_1_pose', root/'vision/game_1', frame)
    if before != after:
        raise SystemExit(f'Different detection or pose: {frame}')
    valid += bool(after['poses'])
    detected += bool(after['instances'])
    oriented += any(p['orientation_valid'] for p in after['poses'])
print(f'PASS identical={count} detected={detected} valid_position={valid} oriented={oriented}')
