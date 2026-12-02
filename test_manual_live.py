"""Raised-wheel, short manual drive check through the deployed bridge.

Run only after the operator confirms the wheels are clear. The bridge itself
enforces fresh scan/odometry, a short command lease, and zero on disconnect.
"""
import json
import os
import queue
import re
import subprocess
import threading
import time


KEY = os.path.join(os.environ['USERPROFILE'], '.ssh', 'tarkbot_ed25519')
SSH = ['ssh', '-4', '-T', '-i', KEY, '-o', 'BatchMode=yes',
       '-o', 'ConnectTimeout=5', 'xtark@192.0.2.120']


def odom_x():
    result = subprocess.run(
        SSH + ['timeout 4 bash /home/xtark/car_patrol/ros1.sh rostopic echo -n 1 /tarkbot_odom_raw'],
        capture_output=True, text=True, timeout=8)
    match = re.search(r'position:\s*\n\s*x:\s*([-+\d.eE]+)', result.stdout)
    if result.returncode or match is None:
        raise RuntimeError('No fresh odometry: ' + result.stderr[-200:])
    return float(match.group(1))


before = odom_x()
process = subprocess.Popen(
    SSH + ['bash /home/xtark/car_dashboard/start_bridge.sh'],
    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
    text=True, encoding='utf-8', errors='replace', bufsize=1)
events = queue.Queue()


def read_events():
    for line in process.stdout:
        if line.startswith('CARAPP '):
            try:
                events.put(json.loads(line[7:]))
            except ValueError:
                pass


threading.Thread(target=read_events, daemon=True).start()


def send(linear):
    process.stdin.write(json.dumps({'type': 'cmd', 'linear': linear,
                                    'angular': 0.0}) + '\n')
    process.stdin.flush()


nonzero = False
ready = False
try:
    deadline = time.monotonic() + 12
    while time.monotonic() < deadline and process.poll() is None:
        try:
            event = events.get(timeout=.2)
        except queue.Empty:
            continue
        if event.get('type') == 'status' and event.get('control_ready'):
            ready = True
            break
    if not ready:
        raise RuntimeError('Bridge never became control-ready')
    deadline = time.monotonic() + .7
    while time.monotonic() < deadline:
        send(.05)
        time.sleep(.1)
        while not events.empty():
            event = events.get_nowait()
            if event.get('type') == 'status' and event.get('output', [0])[0] > 0:
                nonzero = True
    send(0.0)
    time.sleep(.7)
finally:
    if process.poll() is None:
        for _ in range(5):
            send(0.0)
            time.sleep(.06)
        process.stdin.close()
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.terminate()

after = odom_x()
print('control_ready=%s nonzero_output=%s odom_x_before=%.4f odom_x_after=%.4f delta=%.4f' %
      (ready, nonzero, before, after, after-before))
if not nonzero or abs(after-before) < .005:
    raise RuntimeError('Short drive command or odometry movement was not confirmed')
