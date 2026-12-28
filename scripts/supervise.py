#!/usr/bin/env python3
"""Keep the outer lock until the private session finishes its own SIGINT cleanup."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def main():
    requested = False

    def on_stop(_signum, _frame):
        nonlocal requested
        requested = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_stop)
    # Ctrl+C must not kill unshare before the inner shell can shut Gazebo down.
    # Only the private init receives the stop request. Its X server must outlive Gazebo.
    command = ["setpriv", "--pdeathsig", "SIGKILL", "unshare", "--user", "--map-root-user", "--net",
               "--pid", "--fork", "--mount-proc", "--kill-child", "setsid",
               "bash", "scripts/session.sh", *sys.argv[1:]]
    process = subprocess.Popen(command, start_new_session=True, pass_fds=(8, 9))
    # This exec'd unshare PID, not this supervisor, owns the isolated network.
    # Only the holder of the exclusive lock can replace the PID.
    os.ftruncate(9, 0)
    os.write(9, ("%d\n" % process.pid).encode("ascii"))
    children = Path("/proc/%d/task/%d/children" % (process.pid, process.pid))
    deadline = None
    while process.poll() is None:
        if requested:
            if deadline is None:
                # Target this unshare process's only child, never a name or a shared host group.
                deadline = time.monotonic()+25.
                try:
                    child, = map(int, children.read_text().split())
                    if os.getpgid(child) == child and os.getsid(child) == child:
                        os.kill(child, signal.SIGTERM)
                    else:
                        process.kill()
                except (OSError, ValueError):
                    process.kill()
            elif time.monotonic() >= deadline:
                print("[SITL] 清理超时，停止本轮隔离环境", file=sys.stderr)
                process.kill()
                process.wait()
                return 1
        try:
            process.wait(timeout=.10)
        except subprocess.TimeoutExpired:
            pass
    return 130 if requested else process.returncode


if __name__ == "__main__":
    sys.exit(main())
