#!/usr/bin/env python3
"""Compile real codec/core/MSP implementation for host ASan/UBSan tests, no firmware link."""
from pathlib import Path
import subprocess
import tempfile
import argparse

parser = argparse.ArgumentParser()
parser.add_argument('--configurator', type=Path)
parser.add_argument('--node', default='node')
args = parser.parse_args()

root = Path(__file__).resolve().parents[4]
support = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory(prefix="inav-i2c-tests-") as temporary:
    tmp = Path(temporary)
    stubs = {
        'platform.h': '#pragma once\n#include <stdint.h>\n#include <stdbool.h>\n',
        'common/maths.h': '#pragma once\n#define MIN(a,b) ((a)<(b)?(a):(b))\n',
        'common/utils.h': '#pragma once\n#define UNUSED(x) ((void)(x))\n',
        'drivers/time.h': '#pragma once\n#include <stdint.h>\nuint32_t millis(void);\n',
        'config/parameter_group.h': '#pragma once\n#define PG_DECLARE(type,name)\n',
        'fc/config.h': '#pragma once\n#include "drivers/i2c_device_catalog.h"\nvoid i2cRegistryGetDependencies(i2cDeviceAddressDependencies_t *);\nbool i2cRegistryDependenciesValid(void);\nbool writeEEPROM(void);\nbool writeI2cRecoveryEEPROM(void);\n',
        'msp/msp_serial.h': '#pragma once\n#include <stdint.h>\nuint32_t mspSerialGetCurrentOwner(void);\n',
    }
    for name, text in stubs.items():
        path = tmp / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    core = ['src/main/config/i2c_device_addresses.c', 'src/main/drivers/i2c_device_catalog.c']
    codec = ['src/main/msp/msp_i2c_device_addresses_codec.c']
    groups = {
        'wire': (codec, 'wire_codec_test.c'),
        'flash-proof': (['src/main/config/i2c_config_flash_proof.c'], 'flash_proof_test.c'),
        'core': (core, 'core_test.c'),
        'msp': (core + codec + ['src/main/msp/msp_i2c_device_addresses.c', 'src/main/common/streambuf.c'], 'msp_test.c'),
    }
    if args.configurator:
        groups['interop'] = (groups['msp'][0], 'msp_server_test.c')
    for name, (sources, test) in groups.items():
        command = ['clang', '-std=c11', '-Wall', '-Wextra', '-Werror', '-g',
                   '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                   '-DI2C_DEVICE_ADDRESS_HOST_TEST', '-DUSE_I2C_DEVICE_ADDRESSES',
                   '-I' + str(tmp), '-I' + str(root / 'src/main'), '-I' + str(root / 'lib/main/MAVLink')]
        command += [str(root / source) for source in sources]
        command += [str(support / test), '-o', str(tmp / (name + '-test'))]
        subprocess.run(command, check=True, cwd=root)
        if name == 'interop':
            subprocess.run([args.node, str(support / 'interop_test.mjs'), str(tmp / (name + '-test')),
                            str(args.configurator.resolve())], check=True, cwd=root)
        else:
            subprocess.run([str(tmp / (name + '-test'))], check=True, cwd=root)

    subprocess.run(["python3", str(support / "source_integration_test.py"), str(tmp)], check=True, cwd=root)
