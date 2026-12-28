import argparse
import json
import math
import os
import pathlib
import re
import subprocess
import sys

import yaml

from . import db
from . import geometry as g
from . import rig

HERE = pathlib.Path(__file__).resolve().parents[1]


def data_root():
    return pathlib.Path(os.environ.get('RCCAR_DATA') or '~/rccar-bags').expanduser().resolve()


def find_bags(root, names):
    """Full bag names from full names, paths or unambiguous parts of them."""
    known = [r['bag'] for r in db.query(root, 'SELECT bag FROM bags ORDER BY start_utc')]
    out = []
    for name in names:
        path = pathlib.Path(name).expanduser()
        text = str(path.resolve().relative_to(root)) if path.exists() and path.resolve().is_relative_to(root) else name
        hits = [b for b in known if b == text] or [b for b in known if text in b]
        if len(hits) != 1:
            raise SystemExit(f'"{name}" matches {len(hits)} bags' + (': ' + ', '.join(hits) if hits else
                             '; "lab index" picks up new ones, "lab list" shows them'))
        out += hits
    return out


def table(rows, columns):
    if not rows:
        return print('nothing here yet')
    cells = [[('' if r[c] is None else str(r[c]))[:48] for c in columns] for r in rows]
    widths = [max(len(c), *(len(r[i]) for r in cells)) for i, c in enumerate(columns)]
    for r in [columns, ['-' * w for w in widths], *cells]:
        print('  '.join(v.ljust(w) for v, w in zip(r, widths)).rstrip())


def jetson():
    return (yaml.safe_load((HERE / 'lab.yaml').read_text()) or {}).get('jetson') or {}


def sync(root):
    j = jetson()
    if not j.get('bags'):
        raise SystemExit('Set jetson: bags: in analysis/lab.yaml first (on the Jetson: echo $ISAAC_ROS_WS/runs/bags)')
    root.mkdir(parents=True, exist_ok=True)
    command = ['rsync', '-avP', '-e', f"ssh -p {j.get('port', 22)}",
               '--exclude=auto.yaml', '--exclude=notes.yaml', f"{j['ssh']}:{j['bags'].rstrip('/')}/", f'{root}/']
    print(' '.join(command))
    if subprocess.run(command).returncode:
        raise SystemExit('rsync did not finish; run "lab sync" again and it carries on')


def set_rig(root, bags, ref):
    commit = 'none' if ref == 'none' else rig.resolve(ref)
    known = rig.load(commit)
    for bag in bags:
        path = root / bag / 'notes.yaml'
        text = path.read_text()
        line = f'rig: "{commit}"' + (f'   # {known["what"]}' if known['commit'] else '')
        # a function, so that nothing in the commit's title is taken as a group reference
        text, n = re.subn(r'(?m)^rig:.*$', lambda _: line, text, count=1)
        path.write_text(text if n else text.rstrip('\n') + '\n' + line + '\n')
        print(f'{bag}: {known["id"]}  {commit}  {known["what"]}')


def set_calibration(root, ref, vector, source, details):
    known = rig.load(rig.resolve(ref))
    folder = root / 'calibration'
    folder.mkdir(exist_ok=True)
    (folder / f"{known['id']}.json").write_text(json.dumps(
        {'T_lidar_camera': vector, 'source': source, 'created': db.now(), 'rig': known, **details}, indent=1))
    base = g.lidar_mount(known) @ g.from_vector(vector)
    down = math.degrees(math.asin(max(-1.0, min(1.0, -base[2, 2]))))
    print(f"saved for {known['id']} ({known['commit']} {known['what']})\n"
          f'  puts the camera {base[0, 3]:.3f} m forward, {base[1, 3]:+.3f} m left, {base[2, 3]:.3f} m up, '
          f'looking {down:.1f} deg down: check that against the car')


def main():
    p = argparse.ArgumentParser(prog='lab', description='RC-ros2 bags: catalog, 3D and depth training.')
    commands = p.add_subparsers(dest='command', required=True, metavar='command')

    def add(name, text, bags=None):
        c = commands.add_parser(name, help=text, description=text)
        if bags:
            c.add_argument('bags', nargs=bags, metavar='bag', help='name, or any part that matches one bag')
        return c

    add('sync', 'copy new bags from the Jetson, then index them')
    add('index', 'read new bags and rebuild lab.db').add_argument('--force', action='store_true', help='re-read every bag')
    add('list', 'the bags, and what has been made from each')
    add('sql', 'run a query on lab.db').add_argument('query')
    c = add('odom', "work out the car's path (Point-LIO)", '+')
    c.add_argument('--rate', type=float, default=1.0, help='playing speed')
    c.add_argument('--search', type=float, default=60.0, help='seconds to look for the car standing still')
    c.add_argument('--no-level', action='store_true', help='use the raw IMU')
    c = add('map', 'build the 3D cloud of the drive', '+')
    c.add_argument('--voxel', type=float, default=0.03, help='metres')
    c.add_argument('--max-range', type=float, default=20.0, help='metres')
    c.add_argument('--min-points', type=int, default=2, help='drop cells hit fewer times')
    c = add('pairs', 'make image and depth pairs for training', '+')
    c.add_argument('--window', type=float, default=1.0, help='seconds of lidar either side of a picture')
    c.add_argument('--every-m', type=float, default=0.15)
    c.add_argument('--every-deg', type=float, default=5.0)
    c.add_argument('--max-turn', type=float, default=40.0, help='skip pictures while turning faster, deg/s')
    c.add_argument('--max-depth', type=float, default=20.0, help='metres')
    c.add_argument('--allow-guess', action='store_true', help='use an uncalibrated camera pose')
    c = add('rig', "say which commit's URDF has the sensor mounts as they were for these bags", '+')
    c.add_argument('ref', help='commit, branch or tag; none for a bag not made on the car')
    c = add('calib-guess', "camera pose from a commit's URDF, for a first look")
    c.add_argument('ref')
    c = add('calib-import', 'camera pose from direct_visual_lidar_calibration')
    c.add_argument('ref', help='commit whose URDF has the mounts as they were')
    c.add_argument('file', type=pathlib.Path, help='its calib.json')
    c = add('view', 'open a drive in the 3D viewer', 1)
    c.add_argument('--save', help='write an .rrd file instead')
    c = add('browse', 'open lab.db in the web browser')
    c.add_argument('--port', type=int, default=8001)
    c = add('train', 'fine-tune a depth model')
    c.add_argument('--name', required=True)
    c.add_argument('--train', nargs='+', required=True, metavar='bag')
    c.add_argument('--val', nargs='+', required=True, metavar='bag', help='whole bags held back for scoring')
    c.add_argument('--base', default='depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf')
    c.add_argument('--epochs', type=int, default=20)
    c.add_argument('--batch', type=int, default=4)
    c.add_argument('--width', type=int, default=518, help='network input width, pixels')
    c.add_argument('--lr', type=float, default=5e-5)
    c.add_argument('--unfreeze', action='store_true', help='also train the backbone: for thousands of pairs')
    c.add_argument('--workers', type=int, default=4)
    c = add('predict', "pictures of a trained model's depth beside the lidar", 1)
    c.add_argument('--name', required=True)
    c.add_argument('--count', type=int, default=20)
    c = add('export', 'pack a trained depth model for the car (camera_depth_test.launch.py)')
    c.add_argument('--name', required=True, help='the trained model; with --base, a name for the result')
    c.add_argument('--base', nargs='?', const='depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf',
                   help='export this model as downloaded instead, to see what training has to beat')
    c.add_argument('--camera', default='640x480', help='with --base: the size of the camera\'s pictures')
    c.add_argument('--width', type=int, default=518, help='with --base: network input width, pixels')
    a = p.parse_args()
    root = data_root()

    if a.command == 'sync':
        sync(root)
    if a.command in ('sync', 'index'):
        db.rebuild(root, getattr(a, 'force', False))
        rows = db.query(root, 'SELECT bag, what, warnings FROM bags ORDER BY start_utc')
        print(f'{len(rows)} bags in {root / "lab.db"}; {sum(not r["what"] for r in rows)} still need notes.yaml')
        for r in rows:
            if r['warnings']:
                print(f"  {r['bag']}: {r['warnings']}")
        return
    if a.command == 'browse':
        db.rebuild(root)
        os.execvp('datasette', ['datasette', 'serve', '--immutable', str(root / 'lab.db'), '--port', str(a.port), '-o'])
    if a.command in ('calib-guess', 'calib-import'):
        root.mkdir(parents=True, exist_ok=True)
        if a.command == 'calib-guess':
            known = rig.load(rig.resolve(a.ref))
            t = g.guess_camera(known)
            if t is None:
                raise SystemExit(f'the URDF of {a.ref} has no {rig.CAMERA}')
            _, old = g.load_calibration(root, known['id'])
            if old and old['source'] != 'guess':
                raise SystemExit(f"{known['id']} is already calibrated; a guess would replace it")
            set_calibration(root, a.ref, g.to_vector(t), 'guess', {})
        else:
            record = json.loads(a.file.expanduser().read_text())
            vector = (record.get('results') or {}).get('T_lidar_camera') or record.get('T_lidar_camera')
            if not vector:
                raise SystemExit(f'{a.file} has no results/T_lidar_camera: has "calibrate" been run and saved?')
            set_calibration(root, a.ref, vector, 'direct_visual_lidar_calibration',
                            {'file': str(a.file), 'camera': record.get('camera')})
        db.rebuild(root)
        return

    if not (root / 'lab.db').exists():
        db.rebuild(root)
    if a.command == 'rig':
        set_rig(root, find_bags(root, a.bags), a.ref)
        db.rebuild(root)
    elif a.command == 'list':
        table(db.query(root, 'SELECT * FROM overview'),
              ['bag', 'start_local', 'duration_s', 'what', 'rig_id', 'quality', 'odom', 'map', 'pairs', 'stale'])
        trained = db.query(root, 'SELECT * FROM trainings ORDER BY created')
        if trained:
            print()
            table(trained, ['name', 'train_pairs', 'val_pairs', 'abs_rel_before', 'abs_rel_after', 'val_bags'])
    elif a.command == 'sql':
        rows = db.query(root, a.query)
        table(rows, list(rows[0].keys()) if rows else [])
    elif a.command == 'view':
        from . import view
        view.run(root, find_bags(root, a.bags)[0], a.save)
    elif a.command == 'train':
        from . import train
        train.fit(root, a.name, find_bags(root, a.train), find_bags(root, a.val), a.base, a.epochs, a.batch,
                  a.width, a.lr, a.unfreeze, a.workers)
        db.rebuild(root)
    elif a.command == 'export':
        from . import export
        size = re.fullmatch(r'(\d+)x(\d+)', a.camera)
        if not size:
            raise SystemExit('--camera is WIDTHxHEIGHT, such as 640x480')
        out = export.run(root, a.name, a.base, [int(v) for v in size.groups()], a.width)
        print('To the car:\n  ' + export.send_command(out, jetson()))
    elif a.command == 'predict':
        from . import train
        train.predict(root, a.name, find_bags(root, a.bags)[0], a.count)
    else:
        failed = []
        for bag in find_bags(root, a.bags):
            print(f'{a.command} {bag}', flush=True)
            try:
                if a.command == 'odom':
                    from . import odom
                    odom.run(root, bag, a.rate, a.search, a.no_level)
                elif a.command == 'map':
                    from . import cloud
                    cloud.run(root, bag, a.voxel, a.max_range, a.min_points)
                else:
                    from . import pairs
                    pairs.run(root, bag, a.window, a.every_m, a.every_deg, a.max_turn, a.max_depth, a.allow_guess)
            except SystemExit as e:   # one bad bag should not stop the rest
                print(f'  FAILED {e}', file=sys.stderr)
                failed.append(bag)
        db.rebuild(root)
        if failed:
            raise SystemExit(f'{len(failed)} failed: {", ".join(failed)}')


if __name__ == '__main__':
    main()
