"""Exercise ROS point mode and lost heartbeat without submitting a motion goal."""
import json
import os
import queue
import socket
import subprocess
import threading
import time

key = os.path.join(os.environ['USERPROFILE'], '.ssh', 'tarkbot_ed25519')
source = next((address for address in socket.gethostbyname_ex(socket.gethostname())[2]
               if address.startswith('192.168.0.')), None)
command = ['ssh', '-4', '-T', '-i', key, '-o', 'BatchMode=yes',
           '-o', 'ConnectTimeout=10']
if source:
    command[1:1] = ['-b', source]
command += ['xtark@192.0.2.120',
            'bash /home/xtark/car_dashboard/start_bridge.sh']
process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, text=True, encoding='utf-8',
                           errors='replace', bufsize=1)
events = queue.Queue()
errors = []


def read_output():
    for line in process.stdout:
        if line.startswith('CARAPP '):
            try:
                event = json.loads(line[7:])
                if event.get('type') in ('hello', 'auto_status', 'mission_status',
                                         'actuator_status', 'relocalize_status',
                                         'amcl', 'error'):
                    events.put(event)
            except ValueError:
                pass


def read_error():
    for line in process.stderr:
        if line.strip():
            errors.append(line.strip()[:200])


threading.Thread(target=read_output, daemon=True).start()
threading.Thread(target=read_error, daemon=True).start()


def send(payload):
    process.stdin.write(json.dumps(payload) + '\n')
    process.stdin.flush()


def collect(seconds, heartbeats=True):
    got = []
    until = time.monotonic() + seconds
    while time.monotonic() < until and process.poll() is None:
        if heartbeats:
            send({'type': 'heartbeat'})
        try:
            while True:
                got.append(events.get_nowait())
        except queue.Empty:
            pass
        time.sleep(.1)
    return got


started = False
try:
    collect(2)
    send({'type': 'auto_start', 'name': 'hector_test'})
    startup = collect(45)
    print('AMCL reports during startup:', sum(item.get('type') == 'amcl'
                                               for item in startup))
    statuses = [item for item in startup if item.get('type') == 'auto_status']
    if not any(item.get('auto_mode') is True for item in statuses):
        raise RuntimeError('Auto start failed: %r stderr=%r' %
                           (statuses[-3:], errors[-3:]))
    started = True
    steady = collect(3.0)
    print('AMCL reports while parked:', sum(item.get('type') == 'amcl'
                                              for item in steady))
    send({'type': 'initial_pose', 'x': 2.17, 'y': .81, 'yaw': 0.0})
    seeded = collect(4.0)
    print('AMCL reports after a test pose seed:',
          sum(item.get('type') == 'amcl' for item in seeded))
    assert all(item.get('type') != 'actuator_status' or
               item['data'].get('output') == [0.0, 0.0, 0.0] for item in seeded)
    assert any(item.get('type') == 'actuator_status' and
               item['data'].get('network_ok') for item in steady)
    assert all(item.get('type') != 'actuator_status' or
               item['data'].get('output') == [0.0, 0.0, 0.0] for item in steady)
    send({'type': 'relocalize_start', 'floor_clear': False})
    refusal = collect(1.2)
    assert any(item.get('type') == 'relocalize_status' and
               item['data'].get('code') == 'LOCALIZATION_ROTATION_UNSAFE'
               for item in refusal)
    assert all(item.get('type') != 'actuator_status' or
               item['data'].get('output') == [0.0, 0.0, 0.0] for item in refusal)
    send({'type': 'point_resume'})
    no_goal = collect(.7)
    assert any(item.get('type') == 'mission_status' and
               item['data'].get('state') == 'NO_SAVED_GOAL'
               for item in no_goal)
    lost = collect(1.3, heartbeats=False)
    assert any(item.get('type') == 'actuator_status' and
               item['data'].get('reason') == 'STOP_PC_HEARTBEAT' for item in lost)
    recovered = collect(1.3)
    assert any(item.get('type') == 'actuator_status' and
               item['data'].get('network_ok') for item in recovered)
    assert all(item.get('type') != 'actuator_status' or
               item['data'].get('output') == [0.0, 0.0, 0.0] for item in recovered)
    print('Paused auto mode, heartbeat loss, recovery and zero output: OK')
finally:
    if started and process.poll() is None:
        send({'type': 'auto_stop'})
        stopped = collect(8)
        print('stop status:', [item.get('message') for item in stopped
                                if item.get('type') == 'auto_status'][-2:])
    if process.poll() is None:
        process.stdin.close()
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.terminate()
