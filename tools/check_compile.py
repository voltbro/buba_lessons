#!/usr/bin/env python3
"""Compile every lesson sketch with the real Arduino toolchain; never upload."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cli', default=shutil.which('arduino-cli') or str(Path.home() / '.local/bin/arduino-cli'))
parser.add_argument('--boards', nargs='+', default=['rp2040:rp2040:rpipico', 'rp2040:rp2040:rpipico2'])
parser.add_argument('--output', type=Path, default=ROOT / 'build/arduino')
args = parser.parse_args()
args.output.mkdir(parents=True, exist_ok=True)
def metadata(*cmd):
    p = subprocess.run([args.cli, *cmd], capture_output=True, text=True)
    if p.returncode:
        sys.exit(p.stderr or p.stdout)
    return p.stdout.strip()
report = {'checked_at_utc': datetime.now(timezone.utc).isoformat(), 'cli': metadata('version'), 'cores': metadata('core', 'list'),
          'libraries': metadata('lib', 'list'), 'results': []}
sketches = sorted(ROOT.glob('lessons/*/code/*/*.ino'))
for board in args.boards:
    for ino in sketches:
        key = f'{board.split(":")[-1]}/{ino.relative_to(ROOT).parts[1]}-{ino.stem}'
        target = args.output / key
        target.mkdir(parents=True, exist_ok=True)
        cmd = [args.cli, 'compile', '--fqbn', board, '--warnings', 'all',
               '--jobs', '4', '--output-dir', str(target / 'artifacts'), str(ino.parent)]
        result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        (target / 'compile.log').write_text(result.stdout)
        report['results'].append({'sketch': str(ino.relative_to(ROOT)), 'board': board,
                                  'sha256': hashlib.sha256(ino.read_bytes()).hexdigest(),
                                  'ok': result.returncode == 0, 'log': str(target / 'compile.log')})
        (args.output / 'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        print(f'{"PASS" if result.returncode == 0 else "FAIL"} {board} {ino.relative_to(ROOT)}', flush=True)
failed = sum(not r['ok'] for r in report['results'])
print(f'{len(report["results"]) - failed}/{len(report["results"])} builds passed')
sys.exit(bool(failed))
