"""
launch_utils.py
---------------
Small helpers shared by the launch files in launch/.
"""

import os
import tempfile
from datetime import datetime

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import ExecuteProcess

PACKAGE = 'visual_pose_estimator'


def share_path(*parts) -> str:
    return os.path.join(get_package_share_directory(PACKAGE), *parts)


def default_params_file() -> str:
    return share_path('config', 'params.yaml')


def node_params(params_file: str, name: str, overrides: dict = None, section: str = None) -> list:
    """parameters=[...] for the Node named `name`: params_file, then `overrides`
    in a temp file keyed by the node name.

    A plain dict in parameters=[...] is applied as a `/**` wildcard, and ROS 2
    lets the node's own section in params_file win over any wildcard whatever
    the order, so overriding a key that params.yaml also sets in that section
    would be silently ignored. Keyed by the node name, the later file wins.
    `section`: base the values on this params.yaml section (for a node that
    runs under another name, e.g. tf_broadcaster_target).
    """
    values = {}
    if section:
        with open(params_file, 'r') as f:
            values.update(yaml.safe_load(f).get(section, {}).get('ros__parameters', {}))
    values.update(overrides or {})
    if not values:
        return [params_file]
    fd, path = tempfile.mkstemp(prefix=f'launch_params_{name}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump({name: {'ros__parameters': values}}, f)
    return [params_file, path]


def load_shared_params(params_file: str) -> dict:
    """The `/**` ros__parameters section of params.yaml (namespaces, bag config, ...)."""
    with open(params_file, 'r') as f:
        return yaml.safe_load(f).get('/**', {}).get('ros__parameters', {})


def as_bool(value: str) -> bool:
    return str(value).strip().lower() in ('true', '1', 'yes', 'on')


def bag_record_process(shared: dict, label: str) -> ExecuteProcess:
    """ros2 bag record of shared['bag_topics'] into <bag_base_path>/<date>/<time>_<label>."""
    base = os.path.expanduser(shared.get('bag_base_path', '~/bags'))
    now = datetime.now()
    out = os.path.join(base, now.strftime('%b%d_%Y'), f"{now.strftime('%H_%M')}_{label}")
    topics = list(shared.get('bag_topics', []))
    return ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', out] + topics,
        output='screen')
