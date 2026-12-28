"""The car's URDF as one self-contained text, for keeping with a bag.

The sensor mounts move and the camera changes, and a bag read months later
needs the URDF of its own day (analysis/). This is description.urdf.xacro
expanded, with where it came from in a comment at the end:

    <!-- rccar: {"commit": "9def7b1fb8", "branch": "...", "uncommitted": false} -->

Pure Python; needs the xacro and git commands. No git is not an error: the
commit is then empty, and the URDF still says where everything was.
"""
import json
import pathlib
import subprocess

from rc_hardware_control.vehicle_geometry import DEFAULT_XACRO


def _git(folder, *arguments):
    try:
        run = subprocess.run(['git', '-c', 'safe.directory=*', '-C', str(folder), *arguments],
                             capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return ''
    return run.stdout.strip() if run.returncode == 0 else ''


def snapshot(xacro=DEFAULT_XACRO):
    """The expanded URDF and its origin. Raises OSError or subprocess.SubprocessError if xacro fails."""
    # Resolved: a --symlink-install share directory leads back to the source tree, and so to git.
    path = pathlib.Path(xacro).resolve()
    urdf = subprocess.run(['xacro', str(path)], capture_output=True, text=True, timeout=20, check=True).stdout
    origin = {'commit': _git(path.parent, 'rev-parse', '--short=10', 'HEAD'),
              'branch': _git(path.parent, 'rev-parse', '--abbrev-ref', 'HEAD'),
              'uncommitted': bool(_git(path.parent, 'status', '--porcelain', '--', path.name))}
    # XML forbids "--" inside a comment, and a branch name may have it.
    return f'{urdf.rstrip()}\n<!-- rccar: {json.dumps(origin).replace("--", "-_")} -->\n'
