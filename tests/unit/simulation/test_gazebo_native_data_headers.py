"""Check build-time JSON stays inside C++ raw-string literals."""

import json
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from ping_pong_sim.simulation.gazebo_physics_profile import native_contact_profile

SOURCE = Path(__file__).parents[3] / 'src/ping_pong_sim'
NATIVE = SOURCE / 'simulation/gazebo_native'


def render_headers():
    values = {
        'PPS_CONTI_JSON': (SOURCE / 'data/reference/conti2026.json').read_text(),
        'PPS_SPINDOE_JSON': (SOURCE / 'data/reference/spindoe_fit.json').read_text(),
        'BALL_CONTACT_JSON': json.dumps(native_contact_profile()),
    }
    for name, keys in [
        ('ball_aerodynamics_data.hh', ['PPS_CONTI_JSON', 'PPS_SPINDOE_JSON']),
        ('ball_contact_data.hh', ['BALL_CONTACT_JSON']),
    ]:
        template = (NATIVE / (name + '.in')).read_text()
        # configure_file(@ONLY) expands tokens in comments as well as code.
        rendered = re.sub(r'@([A-Z_]+)@', lambda m: values[m[1]], template)
        yield name, template, rendered, {key: values[key] for key in keys}


def test_generated_json_is_confined_to_raw_string_literals():
    for name, _, rendered, values in render_headers():
        literals = list(re.finditer(r'R"([^ ()\\\t\r\n]{0,16})\((.*?)\)\1"', rendered, re.S))
        assert len(literals) == len(values), name
        assert [json.loads(m[2]) for m in literals] == [json.loads(v) for v in values.values()]
        outside = rendered
        for match in reversed(literals):
            outside = outside[: match.start()] + 'nullptr' + outside[match.end() :]
        outside = re.sub(r'//[^\n]*', '', outside)
        assert '"' not in outside, f'{name}: JSON escaped its C++ raw-string declaration'


def test_cmake_generated_data_headers_compile_when_tools_available(tmp_path):
    cmake = shutil.which('cmake')
    compiler = shutil.which('c++') or shutil.which('g++') or shutil.which('clang++')
    if not cmake or not compiler:
        pytest.skip('CMake and a C++ compiler are required for native header compilation')
    script = []
    for name, template, _, values in render_headers():
        input_path = tmp_path / (name + '.in')
        input_path.write_text(template)
        for key, value in values.items():
            script.append(f'set({key} [==[{value}]==])')
        script.append(f'configure_file("{input_path}" "{tmp_path / name}" @ONLY)')
    cmake_script = tmp_path / 'generate.cmake'
    cmake_script.write_text('\n'.join(script))
    subprocess.run([cmake, '-P', str(cmake_script)], check=True, capture_output=True, text=True)
    source = tmp_path / 'headers.cc'
    source.write_text('#include "ball_aerodynamics_data.hh"\n#include "ball_contact_data.hh"\n')
    subprocess.run(
        [compiler, '-std=c++17', '-fsyntax-only', str(source)],
        check=True,
        capture_output=True,
        text=True,
    )
