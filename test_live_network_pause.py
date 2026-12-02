"""One raised-wheel test: freeze the app SSH transport and observe ROS stopping.

The physical goal is submitted by the operator from the dashboard. This script
only pauses its transport briefly after seeing nonzero motor output, then sends
a final mission pause over its own SSH connection.
"""
import json
import os
import queue
import socket
import subprocess
import threading
import time

import psutil

HOME = os.environ['USERPROFILE']
KEY = os.path.join(HOME, '.ssh', 'tarkbot_ed25519')
SOURCE = next((ip for ip in socket.gethostbyname_ex(socket.gethostname())[2]
               if ip.startswith('192.168.0.')), None)
SSH = ['ssh', '-4', '-T', '-i', KEY, '-o', 'BatchMode=yes',
       '-o', 'ConnectTimeout=8']
if SOURCE:
    SSH[1:1] = ['-b', SOURCE]
SSH += ['xtark@192.0.2.120']


def app_ssh():
    for process in psutil.process_iter(['pid', 'name', 'cmdline']):
        try:
            args = process.info['cmdline'] or []
            if process.info['name'].lower() == 'ssh.exe' and any(
                    'start_bridge.sh' in arg for arg in args):
                parent = process.parent()
                if parent and any('car_dashboard\\app.py' in arg for arg in
                                  parent.cmdline()):
                    return process
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    raise RuntimeError('Dashboard SSH child was not found')


monitor = subprocess.Popen(SSH + [
    'bash /home/xtark/car_patrol/ros1.sh /usr/bin/python -u '
    '/home/xtark/car_dashboard/monitor_auto_live.py'],
    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    encoding='utf-8', errors='replace', bufsize=1)
events = queue.Queue()


def read_lines():
    for line in monitor.stdout:
        try:
            events.put(json.loads(line))
        except ValueError:
            pass


threading.Thread(target=read_lines, daemon=True).start()
transport = None
seen_stop = seen_resume = False
motion_started = False
try:
    print('READY: click Start Route in the dashboard within 120 seconds', flush=True)
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        try:
            item = events.get(timeout=.2)
        except queue.Empty:
            if monitor.poll() is not None:
                raise RuntimeError('ROS monitor exited: ' + monitor.stderr.read()[-400:])
            continue
        if item['kind'] == 'mission':
            print('mission', item['data'], flush=True)
        elif any(abs(float(v)) > .001 for v in item['data']['output']):
            motion_started = True
            print('MOTION', item['data'], flush=True)
            break
    if not motion_started:
        raise RuntimeError('No motor output during test window')

    transport = app_ssh()
    transport.suspend()
    print('APP_SSH_SUSPENDED', flush=True)
    deadline = time.monotonic() + 1.7
    while time.monotonic() < deadline:
        try:
            item = events.get(timeout=.1)
        except queue.Empty:
            continue
        if item['kind'] == 'actuator' and not item['data']['network_ok']:
            seen_stop |= (item['data']['output'] == [0.0, 0.0, 0.0]
                          and item['data']['reason'] == 'STOP_PC_HEARTBEAT')
            if seen_stop:
                print('NETWORK_LOST_STOP', item['data'], flush=True)
                break
    transport.resume()
    transport = None
    print('APP_SSH_RESUMED', flush=True)
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        try:
            item = events.get(timeout=.1)
        except queue.Empty:
            continue
        if item['kind'] == 'mission':
            print('mission', item['data'], flush=True)
        if item['kind'] == 'actuator' and item['data']['network_ok'] and any(
                abs(float(v)) > .001 for v in item['data']['output']):
            seen_resume = True
            print('MOTION_RESUMED', item['data'], flush=True)
            break
    print('RESULT stopped=%s resumed=%s' % (seen_stop, seen_resume), flush=True)
finally:
    if transport is not None:
        transport.resume()
    pause = subprocess.run(SSH + [
        'bash /home/xtark/car_patrol/ros1.sh rostopic pub -1 '
        '/car_dashboard/pause std_msgs/Empty "{}"'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        timeout=10)
    print('FINAL_PAUSE_EXIT', pause.returncode, flush=True)
    monitor.terminate()
    try:
        monitor.wait(timeout=3)
    except subprocess.TimeoutExpired:
        monitor.kill()
