"""Where the sensors were, from the car's own URDF.

A bag's notes.yaml names the git commit ("rig") whose
rc_hardware_control/description/description.urdf.xacro describes the car as it
was for that bag. That is often a later commit than the recording's, since
mounts get measured afterwards. "none" is for bags not made on the car.

Bags whose URDFs put the L2 and camera in the same places share a rig id, so a
commit that changes something else does not call for a new camera calibration."""
import functools
import hashlib
import json
import pathlib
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


@functools.lru_cache(maxsize=None)
def load(commit):
    """{'id', 'commit', 'what', 'T_base_lidar', 'T_base_camera'} from that commit's URDF.
    The poses are vectors, or None where the URDF has no such link."""
    if not commit or commit == 'none':
        return {'id': commit or '', 'commit': '', 'what': 'not on the car' if commit else '',
                'T_base_lidar': None, 'T_base_camera': None}
    if not _exists(commit):
        raise RigError(f'rig "{commit}" is not in this git checkout: git fetch may be needed')
    with tempfile.NamedTemporaryFile('w', suffix='.urdf.xacro') as f:
        f.write(git('show', f'{commit}:{XACRO}'))
        f.flush()
        run = subprocess.run(['xacro', f.name], capture_output=True, text=True)
    if run.returncode:
        raise RigError(f'xacro cannot read the URDF of {commit}: {run.stderr.strip()}')
    poses = {}
    for name, link in (('T_base_lidar', LIDAR), ('T_base_camera', CAMERA)):
        pose = link_pose(run.stdout, BASE, link)
        poses[name] = None if pose is None else [round(v, 6) + 0.0 for v in g.to_vector(pose)]
    subject = git('log', '-1', '--format=%cs %s', commit).strip()
    if poses['T_base_lidar'] is None:
        raise RigError(f'The URDF of {commit} ({subject}) has no {LIDAR} link: '
                       'it is from before the L2 was put on the car\'s TF tree (7776db4, 2026-12-09)')
    digest = hashlib.sha256(json.dumps(poses, sort_keys=True).encode()).hexdigest()
    return {'id': 'rig-' + digest[:8], 'commit': commit, 'what': subject, **poses}
