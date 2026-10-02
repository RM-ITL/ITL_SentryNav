import pytest
from sentry_simulation.gate_window import stable_gate_status


def test_pre_drive_unhealthy_snapshot_does_not_override_healthy_drive():
    samples = [(0., False, 'frame:missing')] + [(i/10, True, 'ok') for i in range(5, 11)]
    assert stable_gate_status(samples, 1.).healthy


@pytest.mark.parametrize('samples', [[], [(0., True, 'ok')],
    [(i/10, True, 'ok') for i in range(5, 8)],
    [(i/10, True, 'ok' if i<9 else 'frame:stale') for i in range(5, 11)],
    [(.5, True, 'ok'), (.6, True, 'ok'), (.6, True, 'ok'), (1., True, 'ok')]])
def test_missing_stale_changing_and_duplicate_status_do_not_pass(samples):
    with pytest.raises(ValueError): stable_gate_status(samples, 1.)


def test_bridge_fault_phase_is_preserved():
    status = stable_gate_status([(i/10, False, 'bridge:missing') for i in range(5, 11)], 1.)
    assert not status.healthy and status.diagnostic == 'bridge:missing'
