"""Run the actual ESP32 lift C++ on a host CPU; no servo physics is emulated."""
import shutil
import subprocess
import hashlib
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_firmware_bundle_matches_source():
    root = ROOT/'firmware/v8_s3'
    manifest = json.loads((root/'dist/manifest.json').read_text())
    assert set(manifest['files']) == {'0x0', '0x8000', '0xe000', '0x10000'}
    assert (manifest['lift_up'], manifest['lift_down']) == (25, 200)
    for item in manifest['files'].values():
        data = (root/'dist'/item['name']).read_bytes()
        assert len(data) == item['size']
        assert hashlib.sha256(data).hexdigest() == item['sha256']
    for name, digest in manifest['source_sha256'].items():
        assert hashlib.sha256((root/'yahboom_robot_arduino'/name).read_bytes()).hexdigest() == digest


@pytest.mark.skipif(shutil.which('g++') is None, reason='host C++ compiler unavailable')
@pytest.mark.parametrize('name,controllers', [
    ('lifter', ['lifter_controller.cpp']),
    ('chassis', ['chassis_controller.cpp', 'lifter_controller.cpp']),
])
def test_production_controllers(tmp_path, name, controllers):
    firmware = ROOT/'firmware/v8_s3/yahboom_robot_arduino'
    support = ROOT/'tests/firmware_host'
    executable = tmp_path/(name+'_test')
    subprocess.run(['g++', '-std=c++17', '-Wall', '-Wextra', '-Werror',
                    '-I'+str(support), '-I'+str(firmware),
                    str(support/(name+'_test.cpp')), *(str(firmware/p) for p in controllers),
                    '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True, timeout=10)
