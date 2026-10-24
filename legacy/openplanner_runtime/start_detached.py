#!/usr/bin/env python3
"""Keep Runtime Manager's host supervisor alive after the launching terminal exits."""
from pathlib import Path
import subprocess

base = Path(__file__).resolve().parent
with (base / 'runtime.log').open('a') as output:
    process = subprocess.Popen(['bash', str(base / 'start.sh')], stdin=subprocess.DEVNULL,
                               stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
print('Runtime Manager launcher PID:', process.pid)
