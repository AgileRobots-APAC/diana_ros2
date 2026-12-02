#!/usr/bin/env python3
# Copyright (c) 2026 Agile Robots SE
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Clean up only this Gazebo test's processes before releasing its ROS domain."""

import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import time
import uuid


TOKEN = 'DIANA_GAZEBO_TEST_TOKEN'


def scoped_pids(marker):
    """Find processes that inherited this test's unique environment marker."""
    pids = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdecimal() or int(entry.name) == os.getpid():
            continue
        try:
            if marker in (entry / 'environ').read_bytes().split(b'\0'):
                pids.append(int(entry.name))
        except (OSError, ProcessLookupError):
            # Processes can exit while /proc is scanned; other users' processes
            # are not part of the scope and may not be readable.
            continue
    return pids


def cleanup(marker):
    """Allow graceful exit, escalating only for surviving tagged processes."""
    for sig, timeout in ((signal.SIGTERM, 3.0), (signal.SIGKILL, 3.0)):
        deadline = time.monotonic() + timeout
        announced = set()
        while True:
            pids = scoped_pids(marker)
            if not pids:
                return True
            for pid in pids:
                if pid not in announced:
                    print(f'[gazebo-test-cleanup] {sig.name} PID {pid}', flush=True)
                    announced.add(pid)
                try:
                    # Recheck the marker immediately before signalling.
                    if marker in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0'):
                        os.kill(pid, sig)
                except (OSError, ProcessLookupError):
                    continue
            if time.monotonic() >= deadline:
                break
            time.sleep(0.15)
    remaining = scoped_pids(marker)
    if remaining:
        print(f'[gazebo-test-cleanup] ERROR: surviving PIDs: {remaining}', flush=True)
        return False
    return True


def run_scoped(command):
    """Execute the original test command and clean up before returning."""
    env = os.environ.copy()
    env[TOKEN] = uuid.uuid4().hex
    marker = f'{TOKEN}={env[TOKEN]}'.encode()
    process = None
    status = 1

    def interrupted(signum, _frame):
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    try:
        process = subprocess.Popen(command, env=env, start_new_session=True)
        status = process.wait()
    finally:
        # Do not let a second interrupt skip cleanup.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if not cleanup(marker):
            status = 1
        if process is not None:
            try:
                process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                status = 1
    return status if status >= 0 else 128 - status


def main():
    """Wrap the command inside the normal ament ROS isolation runner."""
    args = sys.argv[1:]
    if args and args[0] == '--scoped-command':
        return run_scoped(args[1:])

    from ament_index_python.packages import get_package_share_directory

    standard_runner = (Path(get_package_share_directory('ament_cmake_ros')) /
                       'cmake' / 'run_test_isolated.py')
    index = args.index('--command')
    sys.argv = [str(standard_runner), *args[:index + 1], sys.executable,
                str(Path(__file__).resolve()), '--scoped-command', *args[index + 1:]]
    # The standard runner keeps its domain reservation until the wrapped
    # command (including cleanup) has completed.
    runpy.run_path(str(standard_runner), run_name='__main__')
    return 0


if __name__ == '__main__':
    sys.exit(main())
