"""Explicit installed plans for isolated readiness tests; never launch their nodes.

Budgets come from the checked-in test YAML, not from the observed ROS graph.
Every caller gets a new frozen bundle and can only shorten/configure its sample
window before compilation. No implicit production API defaults are restored.
"""
import json
from pathlib import Path
import shutil
import subprocess
import sys

import yaml

ROOT = Path(__file__).resolve().parents[3]
APPLICATION = Path(__file__).parent / 'fixtures/application_test.yaml'


def make_bundle(directory, *, entry='first_trial/mapping', duration=3.0):
    directory = Path(directory)
    config = directory / 'readiness_config'
    shutil.copytree(ROOT / 'config', config)
    application = yaml.safe_load(APPLICATION.read_text())
    application['readiness']['sample_window_s'] = float(duration)
    (config / 'profiles/application.yaml').write_text(yaml.safe_dump(application, sort_keys=False))
    bundle = directory / 'readiness_bundle'
    command = [sys.executable, '-B', '-m', 'sentry_bringup.plan_cli', 'plan', '--installed',
               '--entry', entry, '--config', str(config / 'tuning.yaml'), '--robot-radius', '.42',
               '--output', str(bundle)]
    if entry.startswith('first_trial/'):
        command += ['--world', 'readiness_fixture']
    if entry == 'first_trial/navigation':
        image = directory / 'readiness_fixture.pgm'
        image.write_bytes(b'P5\n10 10\n255\n' + bytes([254]) * 100)
        map_file = image.with_suffix('.yaml')
        map_file.write_text('image: readiness_fixture.pgm\nresolution: 0.1\n'
                            'origin: [0.0, 0.0, 0.0]\nnegate: 0\n'
                            'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
        command += ['--map', str(map_file)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads(result.stdout)
    assert report['plan']['scope'] == 'entry@4'
    return bundle
