"""Send dashboard commands without blocking Tk's event loop."""

from collections import deque
import json
import subprocess
import threading
import time


class SSHOutput:
    WRITE_TIMEOUT = 1.5
    RECEIVE_TIMEOUT = 4.0
    PERIODIC_MAX_AGE = 0.25
    QUEUE_LIMIT = 32

    def __init__(self, process, label='SSH'):
        self.process = process
        self.label = label
        self.condition = threading.Condition()
        self.requests = deque()
        self.periodic = None
        self.write_started = None
        self.last_received = time.monotonic()
        self.failure = None
        self.closing = False
        self.finished = threading.Event()
        threading.Thread(target=self.run, daemon=True).start()

    def submit(self, messages, *, periodic=False, urgent=False):
        text = ''.join(json.dumps(message) + '\n' for message in messages)
        with self.condition:
            if self.closing or self.failure or self.process.poll() is not None:
                return False
            if urgent:
                self.requests.clear()
                self.periodic = None
            if periodic:
                self.periodic = (text, time.monotonic())
            elif len(self.requests) < self.QUEUE_LIMIT:
                self.requests.append(text)
            else:
                self.failure = self.label + '请求积压'
                return False
            self.condition.notify()
        return True

    def received(self):
        with self.condition:
            self.last_received = time.monotonic()

    def error(self, now, connected):
        with self.condition:
            if self.failure:
                return self.failure
            if self.write_started is not None and now-self.write_started > self.WRITE_TIMEOUT:
                return self.label + ' 写入超时'
            if connected and now-self.last_received > self.RECEIVE_TIMEOUT:
                return '小车状态回传超时'
        return None

    def run(self):
        try:
            while True:
                with self.condition:
                    self.condition.wait_for(
                        lambda: self.closing or self.requests or self.periodic)
                    if self.requests:
                        text = self.requests.popleft()
                    elif self.closing:
                        break
                    else:
                        text, enqueued = self.periodic
                        self.periodic = None
                        if time.monotonic()-enqueued > self.PERIODIC_MAX_AGE:
                            continue
                    self.write_started = time.monotonic()
                self.process.stdin.write(text)
                self.process.stdin.flush()
                with self.condition:
                    self.write_started = None
        except (OSError, ValueError):
            with self.condition:
                if not self.closing:
                    self.failure = self.label + ' 写入失败'
        finally:
            try:
                self.process.stdin.close()
            except (OSError, ValueError):
                pass
            finally:
                self.finished.set()

    def close(self, final_messages=(), *, abort=False):
        with self.condition:
            if self.closing:
                return
            self.closing = True
            self.requests.clear()
            self.periodic = None
            if final_messages:
                self.requests.append(''.join(json.dumps(message) + '\n'
                                              for message in final_messages))
            self.condition.notify()
        threading.Thread(target=self.reap, args=(abort,)).start()

    def reap(self, abort):
        # Killing the local ssh process releases a blocked writer without
        # waiting on the Python pipe's lock from Tk's thread.
        try:
            if not abort and self.finished.wait(.5):
                self.process.wait(timeout=1.0)
                return
        except subprocess.TimeoutExpired:
            pass
        try:
            self.process.kill()
            self.process.wait(timeout=1.0)
        except (OSError, subprocess.TimeoutExpired):
            pass
