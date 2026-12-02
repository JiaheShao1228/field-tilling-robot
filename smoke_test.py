"""Read-only connection test: sends only zero velocity."""
import json
import os
import subprocess
import sys
import threading
import time

key = os.path.join(os.environ['USERPROFILE'], '.ssh', 'tarkbot_ed25519')
command = ['ssh', '-T', '-i', key, '-o', 'BatchMode=yes',
           'xtark@192.0.2.120',
           'bash /home/xtark/car_dashboard/start_bridge.sh']
process = subprocess.Popen(command, stdin=subprocess.PIPE,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           text=True, encoding='utf-8', errors='replace', bufsize=1)
counts = {}
latest_status = None
errors = []


def read_stdout():
    global latest_status
    for line in process.stdout:
        if not line.startswith('CARAPP '):
            continue
        try:
            item = json.loads(line[7:])
        except ValueError:
            continue
        kind = item.get('type', 'unknown')
        counts[kind] = counts.get(kind, 0) + 1
        if kind == 'status':
            latest_status = item
        elif kind in ('error', 'warning'):
            errors.append(item.get('message'))


def read_stderr():
    for line in process.stderr:
        if line.strip():
            errors.append(line.strip()[:200])


threading.Thread(target=read_stdout, daemon=True).start()
threading.Thread(target=read_stderr, daemon=True).start()
try:
    if sys.argv[1:]:
        process.stdin.write('{"type":"camera_start"}\n')
        process.stdin.flush()
    end = time.time() + 25
    while time.time() < end and process.poll() is None:
        process.stdin.write('{"type":"cmd","linear":0,"angular":0}\n')
        process.stdin.flush()
        if counts.get('scan', 0) >= 2 and (not sys.argv[1:] or counts.get('camera', 0) >= 2):
            break
        time.sleep(0.1)
finally:
    process.stdin.close()
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        process.terminate()
print('counts:', counts)
print('latest_status:', latest_status)
print('errors:', errors[-4:])
if counts.get('scan', 0) < 2:
    raise SystemExit('No LiDAR frames')
if sys.argv[1:] and counts.get('camera', 0) < 2:
    raise SystemExit('No camera frames')
if not latest_status or not latest_status.get('control_ready'):
    raise SystemExit('Control route not ready')
