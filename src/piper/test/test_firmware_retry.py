"""The firmware check must run while ros2_control streams commands."""
import threading
import time
from types import SimpleNamespace as NS

from piper import piper_ctrl_single_node as node


def fake(answers):
    calls = []

    def check(final, timeout):
        calls.append((final, timeout))
        return answers.pop(0) if answers else None
    return NS(arm=NS(check_firmware=check), guard=NS(active=True), firmware_attempts=0,
              feedback_monitor=NS(firmware=None, last_stamp=time.time()),
              can_command_lock=threading.RLock()), calls


def test_answer_found_while_commands_are_active():
    me, calls = fake([None, None, True])
    for _ in range(5):
        node.PiperRosNode.retry_firmware_check(me)
    assert me.feedback_monitor.firmware == 'matches profile'
    assert calls == [(None, 0.0)] * 3  # never blocks, stops once answered


def test_gives_up_after_the_last_try():
    me, calls = fake([])
    for _ in range(node.FIRMWARE_TRIES + 5):
        node.PiperRosNode.retry_firmware_check(me)
    assert len(calls) == node.FIRMWARE_TRIES and calls[-1][0] is True
    assert me.feedback_monitor.firmware == 'not verified (no answer)'
