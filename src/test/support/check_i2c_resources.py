#!/usr/bin/env python3
"""Compile selected ARM objects for local resource evidence; no firmware link/HEX.

Uses existing H743HD cache metadata. Object section sizes and local stack frames
are not release-map usage, full call depth, baseline deltas or hardware watermarks.
"""
import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--reference-root', type=Path, required=True)
parser.add_argument('--compiler', type=Path, required=True)
parser.add_argument('--report', type=Path, required=True)
args = parser.parse_args()
root = Path(__file__).resolve().parents[3]
reference = args.reference_root.resolve()
compiler = args.compiler.resolve()
flags = (reference / 'build/firmware/src/main/target/MATEKH743/CMakeFiles/MATEKH743HD.elf.dir/flags.make').read_text()
options = []
for key in ['C_DEFINES', 'C_INCLUDES', 'C_FLAGS']:
    options += shlex.split(re.search(r'^' + key + r' = (.*)$', flags, re.M)[1])
options = [option.replace(str(reference / 'src'), str(root / 'src')) for option in options]
report = []
with tempfile.TemporaryDirectory(prefix='inav-i2c-resource-') as name:
    for source in ['src/main/config/i2c_config_flash_proof.c', 'src/main/fc/config.c', 'src/main/config/config_eeprom.c']:
        obj = Path(name) / (Path(source).stem + '.o')
        command = [str(compiler), *options, '-fno-lto', '-fstack-usage', '-c', source, '-o', str(obj)]
        subprocess.run(command, cwd=root, check=True)
        size = subprocess.check_output([str(compiler.parent / 'arm-none-eabi-size'), '-A', str(obj)], text=True)
        allocated = '\n'.join(line for line in size.splitlines() if re.match(r'^\.(?:text|rodata|bss|data)', line))
        stack = obj.with_suffix('.su').read_text()
        report.append(dict(file=source, allocated=allocated, stack=stack))
        print(source)
        for line in stack.splitlines():
            if any(symbol in line for symbol in ['i2c', 'I2c', 'writeConfig', 'writeSettings', 'readEEPROM', 'mavlink_sha']):
                print(line)
args.report.write_text(json.dumps(report, indent=2) + '\n')
