import json
import time
from threading import Event

from ssh_output import SSHOutput


class BlockedProcess:
    def __init__(self):
        self.stdin = self
        self.entered = Event()
        self.release = Event()
        self.killed = Event()
        self.messages = []

    def write(self, lines):
        self.entered.set()
        assert self.release.wait(3)
        if self.killed.is_set():
            raise BrokenPipeError
        self.messages.extend(json.loads(line) for line in lines.splitlines())

    def flush(self):
        pass

    def close(self):
        pass

    def poll(self):
        return -1 if self.killed.is_set() else None

    def kill(self):
        self.killed.set()
        self.release.set()

    def wait(self, timeout):
        return self.poll()


def test_blocked_transport_aborts_without_flushing_old_commands():
    process = BlockedProcess()
    output = SSHOutput(process)
    try:
        assert output.submit([{'type': 'map_view'}])
        assert process.entered.wait(1)
        assert output.submit([{'type': 'cmd', 'linear': .05}], periodic=True)
        assert output.submit([{'type': 'coverage_cmd', 'cmd': 'start'}])
        assert output.error(time.monotonic() + output.WRITE_TIMEOUT + 1, True)
    finally:
        output.close(abort=True)
    assert output.finished.wait(1)
    assert not process.messages


def test_stop_replaces_unsent_motion_and_start_requests():
    process = BlockedProcess()
    output = SSHOutput(process)
    try:
        assert output.submit([{'type': 'map_view'}])
        assert process.entered.wait(1)
        assert output.submit([{'type': 'coverage_cmd', 'cmd': 'start'}])
        assert output.submit([{'type': 'cmd', 'linear': .05}], periodic=True)
        output.close(final_messages=[{'type': 'point_pause'}])
    finally:
        process.release.set()
    assert output.finished.wait(1)
    assert process.messages == [{'type': 'map_view'}, {'type': 'point_pause'}]
