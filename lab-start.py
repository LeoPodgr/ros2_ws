#!/usr/bin/env python3
"""Keep SITL on the interactive terminal, isolate the ROS launch process group."""
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time

ROOT = Path(__file__).resolve().parent
os.chdir(ROOT)
log = ROOT / 'log' / 'heavy-launch.log'

def plugin_bound():
    return any(row.split()[1].endswith(':232A')
               for row in Path('/proc/net/udp').read_text().splitlines()[1:]
               if len(row.split()) > 1)

def ready():
    if not plugin_bound():
        return False
    try:
        result = sp.run(['gz', 'model', '--list'], capture_output=True,
                        text=True, timeout=5)
    except sp.TimeoutExpired:
        return False
    return result.returncode == 0 and any(
        line.strip() == '- wildthumper' for line in result.stdout.splitlines())

def stop_group(proc):
    for sig, delay in [(signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 1)]:
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + delay
        while time.monotonic() < deadline:
            proc.poll()
            try:
                os.killpg(proc.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(.2)

def main():
    for name in ('heavy-start.sh', 'sitl-start.sh', 'install/setup.bash',
                 '3rdparty/ardupilot/build/sitl/bin/ardurover',
                 '3rdparty/ardupilot_gazebo/build/libArduPilotPlugin.so'):
        if not Path(name).is_file():
            sys.exit('Missing ' + name + ' — see LAB.md')
    if plugin_bound():
        sys.exit('UDP 9002 already in use. Stop the previous simulation first.')
    log.parent.mkdir(exist_ok=True)
    print('Starting Gazebo and ROS. Log:', log, flush=True)
    with log.open('w') as out:
        sim = sp.Popen(['bash', 'heavy-start.sh', *sys.argv[1:]],
                       start_new_session=True, stdin=sp.DEVNULL,
                       stdout=out, stderr=sp.STDOUT)
        try:
            deadline = time.monotonic() + 120
            while sim.poll() is None and time.monotonic() < deadline:
                if ready():
                    print('wildthumper + UDP 9002 ready. Starting SITL.', flush=True)
                    sitl = sp.Popen(['bash', 'sitl-start.sh'])
                    try:
                        while sitl.poll() is None:
                            if sim.poll() is not None:
                                sys.exit('ROS launch exited. See '+str(log))
                            time.sleep(.3)
                        return sitl.returncode
                    finally:
                        if sitl.poll() is None:
                            sitl.send_signal(signal.SIGINT)
                            try:
                                sitl.wait(timeout=8)
                            except sp.TimeoutExpired:
                                sitl.terminate()
                time.sleep(1)
            sys.exit('No Gazebo model or UDP 9002. See '+str(log))
        finally:
            stop_group(sim)

if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('Stopping lab.')
