"""Where the sensors were, from the car's own URDF, one copy kept with each bag.

recorded.urdf   written by the car's recorder (session_bag.py): the URDF as it was then
robot.urdf      written here: the one in use for the bag

They differ when notes.yaml names another commit ("lab rig"), which is for
mounts that were measured after the recording, and for bags from before the
recorder kept the URDF. "none" is for bags not made on the car.

Bags whose URDFs have the same camera and put it and the L2 in the same places
share a rig id, so other changes to the car do not call for a new camera
calibration, and a new camera or a moved mount does."""
import functools
import hashlib
import json
import pathlib
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from . import geometry as g

REPO = pathlib.Path(__file__).resolve().parents[2]
PACKAGE = 'src/RCCar/rc_hardware_control'
XACRO = f'{PACKAGE}/description/description.urdf.xacro'
BASE, LIDAR, CAMERA = 'base_footprint', 'unilidar_lidar', 'camera_link'


class RigError(SystemExit):
    pass


def git(*arguments):
    # safe.directory: in the container the checkout can belong to another uid
    run = subprocess.run(['git', '-c', f'safe.directory={REPO}', '-C', str(REPO), *arguments],
                         capture_output=True, text=True)
    if run.returncode:
        raise RigError(run.stderr.strip())
    return run.stdout


def resolve(ref):
    """A git ref as a commit, 10 characters. Refuses HEAD when the URDF has edits
    that no commit holds."""
    commit = git('rev-parse', '--verify', '--quiet', f'{ref}^{{commit}}').strip() \
        if _exists(ref) else None
    if not commit:
        raise RigError(f'"{ref}" is not a commit, branch or tag here; git fetch may be needed')
    if ref == 'HEAD' and git('status', '--porcelain', '--', XACRO).strip():
        raise RigError('The URDF has uncommitted changes. Commit them first, so the bag can name them.')
    return commit[:10]


def _exists(ref):
    return subprocess.run(['git', '-c', f'safe.directory={REPO}', '-C', str(REPO), 'rev-parse', '--verify',
                           '--quiet', f'{ref}^{{commit}}'], capture_output=True).returncode == 0


def link_pose(urdf, base, link):
    """T_base_link through the URDF's joints, moving ones at zero; None if there is no such chain."""
    parents = {}
    for joint in ET.fromstring(urdf).findall('joint'):
        origin = joint.find('origin')
        values = {'xyz': '0 0 0', 'rpy': '0 0 0', **(origin.attrib if origin is not None else {})}
        rotation = Rotation.from_euler('xyz', [float(v) for v in values['rpy'].split()])
        parents[joint.find('child').get('link')] = (
            joint.find('parent').get('link'), g.transform(rotation, [float(v) for v in values['xyz'].split()]))
    pose = np.eye(4)
    while link != base:
        if link not in parents:
            return None
        link, step = parents[link]
        pose = step @ pose
    return pose


NOT_KNOWN = {'id': '', 'commit': '', 'what': '', 'camera': '', 'T_base_lidar': None, 'T_base_camera': None}


def describe(urdf, commit, what):
    """The rig in a URDF: its id, the camera's name, and the poses as vectors or None."""
    try:
        poses = {name: link_pose(urdf, BASE, link)
                 for name, link in (('T_base_lidar', LIDAR), ('T_base_camera', CAMERA))}
        visual = ET.fromstring(urdf).find(f"link[@name='{CAMERA}']/visual")
    except ET.ParseError as e:
        raise RigError(f'the URDF of {commit} ({what}) is not readable: {e}') from None
    poses = {k: None if v is None else [round(x, 6) + 0.0 for x in g.to_vector(v)] for k, v in poses.items()}
    if poses['T_base_lidar'] is None:
        raise RigError(f'The URDF of {commit} ({what}) has no {LIDAR} link: '
                       "it is from before the L2 was put on the car's TF tree (7776db4, 2026-12-09)")
    # The camera was not named before it was first changed: until then it is the D435.
    camera = (visual.get('name') if visual is not None else None) or 'D435'
    digest = hashlib.sha256(json.dumps([camera, poses], sort_keys=True).encode()).hexdigest()
    return {'id': 'rig-' + digest[:8], 'commit': commit, 'what': what, 'camera': camera, **poses}


@functools.lru_cache(maxsize=None)
def at_commit(commit):
    """(rig, URDF text) of a commit in this checkout."""
    if not _exists(commit):
        raise RigError(f'"{commit}" is not in this git checkout: git fetch may be needed')
    with tempfile.NamedTemporaryFile('w', suffix='.urdf.xacro') as f:
        f.write(git('show', f'{commit}:{XACRO}'))
        f.flush()
        run = subprocess.run(['xacro', f.name], capture_output=True, text=True)
    if run.returncode:
        raise RigError(f'xacro cannot read the URDF of {commit}: {run.stderr.strip()}')
    subject = git('log', '-1', '--format=%cs %s', commit).strip()
    origin = json.dumps({'commit': commit, 'what': subject}).replace('--', '-_')
    return describe(run.stdout, commit, subject), f'{run.stdout.rstrip()}\n<!-- rccar: {origin} -->\n'


def origin_of(text):
    """The rccar comment at the end of a kept URDF."""
    found = re.findall(r'<!-- rccar: (\{.*\}) -->', text)
    return json.loads(found[-1]) if found else {}


def of_bag(folder, named):
    """The rig of a bag, given the commit its notes name, if any. Keeps robot.urdf up to date."""
    kept, recorded = folder / 'robot.urdf', folder / 'recorded.urdf'
    if named == 'none':
        kept.unlink(missing_ok=True)
        return {**NOT_KNOWN, 'id': 'none', 'what': 'not on the car'}
    if named:
        text = kept.read_text() if kept.exists() else ''
        origin = origin_of(text)
        if origin.get('commit') == named:   # needs no git, so a rebased-away commit does no harm
            return describe(text, named, origin.get('what', ''))
        rig, text = at_commit(named)
    elif recorded.exists():
        text = recorded.read_text()
        origin = origin_of(text)
        rig = describe(text, origin.get('commit', ''), 'as recorded' + (
            ', with uncommitted changes' if origin.get('uncommitted') else ''))
    else:
        return NOT_KNOWN
    if not kept.exists() or kept.read_text() != text:
        kept.write_text(text)
    return rig
