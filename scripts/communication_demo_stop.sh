#!/usr/bin/env bash
# Stops the current communication demonstration through its own supervisor.
set -e
python3 - <<'PY'
import os,signal,time
from pathlib import Path
pointer=Path('/tmp/agx_platform_demo_current')
if not pointer.exists():
    print('No communication demo session recorded.');raise SystemExit(0)
root=Path(pointer.read_text().strip())
pid=int((root/'supervisor.pid').read_text().strip())
proc=Path('/proc')/str(pid)
if not proc.exists():
    print('Communication demo already stopped.');raise SystemExit(0)
command=(proc/'cmdline').read_bytes().split(b'\0')
if not any(arg.endswith(b'/scripts/communication_demo.sh') for arg in command):
    raise SystemExit('Recorded PID no longer belongs to this demo; no process stopped.')
os.kill(pid,signal.SIGTERM)
deadline=time.monotonic()+15
while proc.exists() and time.monotonic()<deadline:
    if (proc/'stat').read_text().split()[2]=='Z':break
    time.sleep(.2)
print('Stop requested for communication demo:',pid)
PY
