"""Helpers of the launch files."""
import os
from datetime import datetime

import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = get_package_share_directory('experimental_tools')
CONFIG = os.path.join(SHARE, 'config', 'experiments.yaml')


def load(path=''):
    with open(path or CONFIG) as f:
        return yaml.safe_load(f)


def run_dir(cfg, name):
    root = os.path.expanduser(cfg.get('output_dir', '~/experiments'))
    d = os.path.join(root, f'{name}_{datetime.now().strftime("%Y%m%d_%H%M%S")}')
    os.makedirs(d, exist_ok=True)
    return d
