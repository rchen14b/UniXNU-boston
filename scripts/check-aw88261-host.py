#!/usr/bin/env python3
"""Host tests of the AW88261 sequences (package/tests/aw88261_host.c) against a simulated chip. Model tests only. When
scripts/prepare-boston-aw88261.py's header is in .cache/boston-audio/, the phone's own Music profiles are run through as well."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'package'
PROFILE = ROOT / '.cache/boston-audio'

extra = ['-DWITH_PROFILE', '-I', str(PROFILE)] if (PROFILE / 'BostonAwProfile.h').is_file() else []
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'aw88261-host'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined', *extra,
                    str(PACKAGE / 'tests/aw88261_host.c'), str(PACKAGE / 'BostonAw88261.c'), '-o', str(exe)], check=True)
    result = subprocess.run([str(exe)], capture_output=True, text=True)
sys.stderr.write(result.stderr)
print(result.stdout.strip())
sys.exit(0 if result.returncode == 0 and 'PASS' in result.stdout else 1)
