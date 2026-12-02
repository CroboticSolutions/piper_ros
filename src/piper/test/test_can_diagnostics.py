"""CAN feedback health checks published on /diagnostics."""
from types import SimpleNamespace as NS

from piper.can_diagnostics import FeedbackMonitor

FIELDS = ('joint_1_angle_limit', 'communication_status_joint_1')


def by_name(checks):
    return {c['name']: c for c in checks}


def test_no_feedback_yet_is_warn():
    checks = by_name(FeedbackMonitor('can0', FIELDS).statuses(now=100.0))
    assert checks['can_feedback']['level'] == 1
    assert checks['arm_status']['level'] == 1


def test_fresh_feedback_at_full_rate_is_ok():
    m = FeedbackMonitor('can0', FIELDS)
    for i in range(400):
        m.frame(stamp=98.0 + i * 0.005, now=98.0 + i * 0.005)
    m.status = NS(err_code=0, joint_1_angle_limit=False, communication_status_joint_1=False,
                  ctrl_mode=1, arm_status=0, motion_status=0, teach_status=0)
    checks = by_name(m.statuses(now=100.0))
    assert checks['can_feedback']['level'] == 0, checks['can_feedback']
    assert checks['arm_status']['level'] == 0


def test_stale_feedback_and_firmware_error_are_errors():
    m = FeedbackMonitor('can0', FIELDS)
    m.frame(stamp=99.0, now=99.0)
    m.status = NS(err_code=0, joint_1_angle_limit=False, communication_status_joint_1=True)
    checks = by_name(m.statuses(now=99.5))
    assert checks['can_feedback']['level'] == 2 and 'stale' in checks['can_feedback']['message']
    assert checks['arm_status']['level'] == 2
    assert 'communication_status_joint_1' in checks['arm_status']['message']


def test_low_rate_and_lost_port():
    m = FeedbackMonitor('can0', FIELDS)
    for i in range(20):
        m.frame(stamp=99.0 + i * 0.05, now=99.0 + i * 0.05)
    assert by_name(m.statuses(now=100.0))['can_feedback']['level'] == 1
    m.lost = True
    assert by_name(m.statuses(now=100.0))['can_feedback']['message'] == 'can0 lost'


def test_latched_guard_is_error():
    guard = NS(ready=True, active=False, stopped=True, teaching=False, healthy=lambda now: True)
    checks = by_name(FeedbackMonitor('can0', FIELDS).statuses(guard, guarded=True, now=1.0))
    assert checks['command_guard']['level'] == 2


def test_firmware_mismatch_is_an_arm_status_error():
    m = FeedbackMonitor('can0', FIELDS)
    m.status = NS(err_code=0, joint_1_angle_limit=False, communication_status_joint_1=False)
    m.firmware = 'PROFILE MISMATCH'
    check = by_name(m.statuses(now=1.0))['arm_status']
    assert check['level'] == 2 and 'profile' in check['message']
    m.firmware = 'matches profile'
    check = by_name(m.statuses(now=1.0))['arm_status']
    assert check['level'] == 0 and check['values']['firmware'] == 'matches profile'


def test_backend_firmware_check_returns_none_true_false(monkeypatch):
    import sys
    import types
    from piper import sdk_backend

    fake = types.SimpleNamespace(ArmModel=types.SimpleNamespace(PIPER='piper'),
                                 resolve_firmware_profile=lambda model, sw: 'v183' if '1.8' in sw else 'v170')
    monkeypatch.setitem(sys.modules, 'pyAgxArm', fake)
    logs = []
    backend = sdk_backend.AgxArmBackend.__new__(sdk_backend.AgxArmBackend)
    backend.firmware = 'v183'
    backend.logger = types.SimpleNamespace(info=lambda t: logs.append(('info', t)),
                                           warn=lambda t: logs.append(('warn', t)),
                                           error=lambda t: logs.append(('error', t)))
    answers = iter([None, None, {'software_version': 'S-V1.8-6'}, {'software_version': 'S-V1.7-2'}])
    backend.arm = types.SimpleNamespace(get_firmware=lambda timeout: next(answers))
    assert backend.check_firmware(final=False) is None and logs[-1][0] == 'info'
    assert backend.check_firmware(final=True) is None and logs[-1][0] == 'warn'
    assert backend.check_firmware() is True
    assert backend.check_firmware() is False and logs[-1][0] == 'error'
