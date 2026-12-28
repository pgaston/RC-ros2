"""lab.db: a SQLite index over the files. The files are the truth (auto.yaml,
notes.yaml, the URDFs in git and the manifest.json each step writes), so the database
is rebuilt from them in full each time and can be deleted freely."""
import csv
import datetime as dt
import json
import os
import sqlite3
import sys

import yaml

from rc_hardware_control import l2_range

from . import describe, rig

SCHEMA = """
CREATE TABLE rigs (rig_id TEXT PRIMARY KEY, commits TEXT, what TEXT, camera TEXT, calibrated TEXT, T_base_lidar TEXT, T_base_camera TEXT);
CREATE TABLE bags (
  bag TEXT PRIMARY KEY, start_local TEXT, start_utc TEXT, duration_s REAL, size_mb REAL,
  what TEXT, kind TEXT, place TEXT, surface TEXT, conditions TEXT, rig TEXT,
  rig_id TEXT REFERENCES rigs(rig_id),
  l2_power_cycle TEXT, level_start TEXT, loop_closed TEXT, code TEXT, quality TEXT, remarks TEXT,
  warnings TEXT, camera TEXT);
CREATE TABLE topics (bag TEXT REFERENCES bags(bag), topic TEXT, type TEXT, count INTEGER, mb REAL,
  hz REAL, longest_gap_s REAL, gap_at_s REAL, stamp_to_record_ms REAL, PRIMARY KEY (bag, topic));
CREATE TABLE events (bag TEXT REFERENCES bags(bag), t REAL, note TEXT);
CREATE TABLE products (bag TEXT REFERENCES bags(bag), kind TEXT, path TEXT, created TEXT,
  stale TEXT, summary TEXT, PRIMARY KEY (bag, kind));
CREATE TABLE pairs (bag TEXT REFERENCES bags(bag), stamp_ns INTEGER, t REAL, image TEXT, depth TEXT,
  n_points INTEGER, coverage REAL, median_depth_m REAL, speed_mps REAL, turn_dps REAL,
  PRIMARY KEY (bag, stamp_ns));
CREATE TABLE trainings (name TEXT PRIMARY KEY, created TEXT, base_model TEXT, train_bags TEXT,
  val_bags TEXT, train_pairs INTEGER, val_pairs INTEGER, abs_rel_before REAL, abs_rel_after REAL,
  rmse_before REAL, rmse_after REAL, details TEXT);
CREATE VIEW overview AS SELECT b.bag, b.start_local, b.duration_s, b.what, b.kind, b.place, b.rig, b.rig_id,
  b.quality, EXISTS(SELECT 1 FROM products p WHERE p.bag=b.bag AND p.kind='odom') AS odom,
  EXISTS(SELECT 1 FROM products p WHERE p.bag=b.bag AND p.kind='map') AS map,
  (SELECT count(*) FROM pairs d WHERE d.bag=b.bag) AS pairs,
  (SELECT group_concat(p.kind || ': ' || p.stale, '; ') FROM products p WHERE p.bag=b.bag AND p.stale<>'') AS stale,
  b.warnings FROM bags b ORDER BY b.start_utc;
"""


def now():
    return dt.datetime.now().astimezone().isoformat(timespec='seconds')


def plain(value):
    """A cell: YAML reads a bare yes/no as true/false, and dates as dates."""
    if isinstance(value, bool):
        return 'yes' if value else 'no'
    return value if value is None or isinstance(value, (int, float, str)) else json.dumps(value, default=str)


def load_yaml(path):
    try:
        return yaml.safe_load(path.read_text()) or {}
    except FileNotFoundError:
        return {}
    except yaml.YAMLError as e:
        print(f'WARNING {path} is not valid YAML and is ignored: {e}', file=sys.stderr)
        return {}


def rig_name(notes):
    """notes.yaml's rig as text: YAML reads an all-digit commit as a number."""
    value = notes.get('rig')
    if isinstance(value, (int, float)):
        raise SystemExit(f'put quotes round the rig in notes.yaml (YAML read it as the number {value})')
    return value or ''


def bag_info(root, bag):
    """(auto, notes, rig), for a step that needs to know the rig."""
    folder = root / bag
    notes = load_yaml(folder / 'notes.yaml')
    known = rig.of_bag(folder, rig_name(notes))
    if not known['id']:
        raise SystemExit(f'{bag} has no URDF with it: "lab rig {bag} REF" names the commit whose URDF has the mounts as '
                         'they were for it (none if it was not made on the car)')
    return load_yaml(folder / 'auto.yaml'), notes, known


def derived(root, bag, kind):
    return root / 'derived' / bag / kind


def write_manifest(root, bag, kind, summary, inputs):
    """inputs: what the product was made from; the index compares it to flag stale ones."""
    folder = derived(root, bag, kind)
    (folder / 'manifest.json').write_text(json.dumps(
        {'bag': bag, 'kind': kind, 'created': now(), 'summary': summary, 'inputs': inputs}, indent=1))


def read_manifest(root, bag, kind):
    path = derived(root, bag, kind) / 'manifest.json'
    return json.loads(path.read_text()) if path.exists() else None


def rig_inputs(root, known):
    path = root / 'calibration' / f"{known['id']}.json"
    return {'rig': known, 'calibration': json.loads(path.read_text()) if path.exists() else None,
            'l2_range_divisor': l2_range.DIVISOR}


def staleness(root, manifest, known):
    made, reasons = manifest['inputs'], []
    if made['rig']['id'] != known['id']:
        reasons.append('sensor mounts changed')
    if made.get('l2_range_divisor', 1.0) != l2_range.DIVISOR:
        reasons.append('L2 range correction changed')
    if manifest['kind'] in ('map', 'pairs'):
        if made.get('calibration') != rig_inputs(root, known)['calibration']:
            reasons.append('camera calibration changed')
        odom = read_manifest(root, manifest['bag'], 'odom')
        if odom and made.get('odom_created') != odom['created']:
            reasons.append('odometry rerun since')
    return ', '.join(reasons)


def rebuild(root, force=False):
    root.mkdir(parents=True, exist_ok=True)
    describe.describe_all(root, force)
    path, temporary = root / 'lab.db', root / 'lab.db.new'
    temporary.unlink(missing_ok=True)
    db = sqlite3.connect(temporary)
    db.executescript(SCHEMA)

    def insert(table, row):
        columns = [c[1] for c in db.execute(f'PRAGMA table_info({table})')]
        used = {k: plain(v) for k, v in row.items() if k in columns}
        db.execute(f'INSERT INTO {table} ({",".join(used)}) VALUES ({",".join("?" * len(used))})',
                   list(used.values()))

    seen = {}
    for folder in describe.bag_folders(root):
        bag = str(folder.relative_to(root))
        auto, notes = load_yaml(folder / 'auto.yaml'), load_yaml(folder / 'notes.yaml')
        try:
            known = rig.of_bag(folder, rig_name(notes))
        except SystemExit as e:
            print(f'WARNING {bag}: {e}', file=sys.stderr)
            known = rig.NOT_KNOWN
        if known['T_base_lidar']:
            seen.setdefault(known['id'], []).append(known)
        insert('bags', {**auto, **notes, 'bag': bag, 'rig_id': known['id'],
                        'warnings': '; '.join(auto.get('warnings') or [])})
        for topic, entry in (auto.get('topics') or {}).items():
            insert('topics', {**entry, 'bag': bag, 'topic': topic})
        for event in notes.get('events') or []:
            if isinstance(event, dict):
                insert('events', {**event, 'bag': bag})
        for kind in ('odom', 'map', 'pairs'):
            manifest = read_manifest(root, bag, kind)
            if not manifest:
                continue
            insert('products', {'bag': bag, 'kind': kind, 'created': manifest['created'],
                                'path': str(derived(root, bag, kind).relative_to(root)),
                                'stale': staleness(root, manifest, known),
                                'summary': manifest['summary']})
        frames = derived(root, bag, 'pairs') / 'frames.csv'
        if frames.exists():
            with frames.open(newline='') as f:
                for row in csv.DictReader(f):
                    insert('pairs', {**row, 'bag': bag})
    for rig_id, same in seen.items():
        calibration = rig_inputs(root, same[0])['calibration'] or {}
        insert('rigs', {**same[0], 'rig_id': rig_id, 'calibrated': calibration.get('source', ''),
                        'commits': ', '.join(dict.fromkeys(k['commit'] for k in same))})
    for path_ in sorted((root / 'models').glob('*/manifest.json')):
        insert('trainings', json.loads(path_.read_text()))
    db.commit()
    db.close()
    os.replace(temporary, path)
    return path


def query(root, sql, parameters=()):
    db = sqlite3.connect(f'file:{root / "lab.db"}?mode=ro', uri=True)
    db.row_factory = sqlite3.Row
    return db.execute(sql, parameters).fetchall()
