"""Differential test against the linked installed MPPI optimizer, no ROS graph."""
import json
import math
import os
from pathlib import Path
import random
import struct
import subprocess
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).parents[1]))
from sentry_config.mppi_contract import validate_controller


def test_period_and_float_rounding_match_the_installed_optimizer(tmp_path):
    from ament_index_python.packages import get_package_share_directory

    package = Path(get_package_share_directory('nav2_mppi_controller'))
    assert ET.parse(package / 'package.xml').findtext('version') == '1.1.20'
    executable = Path(os.environ['SENTRY_MPPI_ORACLE'])
    pairs = []
    for frequency in (1.0, 10.0, 20.0, 30.0, 100.0, 200.0, 1e6):
        period = 1.0 / frequency
        for boundary in (period, period - 1e-6, period + 1e-6):
            for dt in (math.nextafter(boundary, -math.inf), boundary,
                       math.nextafter(boundary, math.inf)):
                if dt > 0:
                    pairs.append((frequency, dt))
        for offset in (-2e-6, -.5e-6, .5e-6, 2e-6):
            if period + offset > 0:
                pairs.append((frequency, period + offset))
    randomizer = random.Random(20261024)
    for _ in range(200):
        frequency = 10 ** randomizer.uniform(0, 5)
        dt = (1.0 / frequency) * randomizer.uniform(.5, 1.5)
        pairs.append((frequency, dt))
    result = subprocess.run([str(executable)], input=''.join(f'{f!r} {dt!r}\n' for f,dt in pairs),
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stdout + result.stderr
    (tmp_path / 'oracle.stdout').write_text(result.stdout)
    (tmp_path / 'oracle.stderr').write_text(result.stderr)
    actual = [tuple(map(int, line.split())) for line in result.stdout.splitlines()]
    assert len(actual) == len(pairs)
    report = []
    for (frequency, dt), (accepted, shift, bits) in zip(pairs, actual):
        expected_bits = struct.unpack('=I', struct.pack('=f', dt))[0]
        assert bits == expected_bits, (frequency, dt, bits, expected_bits)
        parameters = {'FollowPath.plugin': 'nav2_mppi_controller::MPPIController',
                      'controller_frequency': frequency, 'FollowPath.model_dt': dt,
                      'FollowPath.time_steps': 40, 'FollowPath.temperature': .3}
        try:
            predicted_shift = validate_controller(parameters)
            predicted_accepted = True
        except ValueError:
            predicted_shift, predicted_accepted = False, False
        assert bool(accepted) == predicted_accepted, (frequency, dt, accepted, predicted_accepted)
        if accepted:
            assert bool(shift) == predicted_shift, (frequency, dt, shift, predicted_shift)
        report.append(dict(frequency=frequency, model_dt=dt, float32_bits=bits,
                           accepted=bool(accepted), shift=bool(shift)))
    (tmp_path / 'oracle_comparison.json').write_text(json.dumps(report, indent=2)+'\n')
