#!/usr/bin/env python3
"""Check changed C translation units using an existing MATEKH743HD build cache.

Does not configure/link firmware or generate HEX. The reference cache and its
compiler must already exist; generated settings metadata remains from that cache.
"""
import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--reference-root', type=Path, required=True)
parser.add_argument('--compiler', type=Path, required=True)
parser.add_argument('--report', type=Path, required=True)
args = parser.parse_args()
root = Path(__file__).resolve().parents[3]
reference = args.reference_root.resolve()
flags = (reference / 'build/firmware/src/main/target/MATEKH743/CMakeFiles/MATEKH743HD.elf.dir/flags.make').read_text()
options = []
for key in ['C_DEFINES', 'C_INCLUDES', 'C_FLAGS']:
    options += shlex.split(re.search(r'^' + key + r' = (.*)$', flags, re.M)[1])
options = [option.replace(str(reference / 'src'), str(root / 'src')) for option in options]
files = set(subprocess.check_output(['git', 'diff', '--name-only'], cwd=root, text=True).splitlines())
files.update(subprocess.check_output(['git', 'ls-files', '--others', '--exclude-standard'], cwd=root, text=True).splitlines())
files = sorted(name for name in files if name.startswith('src/main/') and name.endswith('.c'))
results = []
for feature in [True, False]:
    current = options if feature else [option for option in options if option != '-DMATEKH743HD'] + ['-DMATEKH743']
    for name in files:
        result = subprocess.run([str(args.compiler.resolve()), *current, '-fsyntax-only',
                                 '-Werror=implicit-function-declaration', '-Werror=dangling-else', str(root / name)],
                                cwd=root, text=True, capture_output=True)
        results.append(dict(feature=feature, file=name, code=result.returncode, stderr=result.stderr))
args.report.write_text(json.dumps(results, indent=2) + '\n')
for result in results:
    if result['code']:
        print(result)
print(f"ARM syntax: {sum(result['code'] == 0 for result in results)}/{len(results)} passed")
raise SystemExit(any(result['code'] for result in results))
