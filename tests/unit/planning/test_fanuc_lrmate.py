from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ping_pong_sim.planning.fanuc_lrmate import (
    JOINT_NAMES,
    JOINT_LOWER_RAD,
    JOINT_UPPER_RAD,
    SIMULATION_DYNAMICS,
    forward_kinematics,
    inverse_kinematics,
)


MODEL = Path(__file__).parents[3] / 'src/ping_pong_sim/data/models/fanuc_lrmate200id'


def test_fk_ik_round_trip_and_joint_bounds():
    joints = np.deg2rad([20, -20, 25, 15, -35, 30])
    pose = forward_kinematics(joints)
    recovered = inverse_kinematics(pose['tool'], pose['rotation'], seed_rad=joints + 0.01)
    result = forward_kinematics(recovered)
    assert np.all(recovered >= JOINT_LOWER_RAD)
    assert np.all(recovered <= JOINT_UPPER_RAD)
    np.testing.assert_allclose(result['tool'], pose['tool'], atol=1e-3)
    np.testing.assert_allclose(result['rotation'], pose['rotation'], atol=1e-2)


def test_ik_rejects_infeasible_pose_instead_of_clamping():
    with pytest.raises(ValueError, match='infeasible'):
        inverse_kinematics([8.0, 4.0, 6.0], np.eye(3))


def test_trial_dynamics_profile_is_positive_and_explicitly_approximate():
    assert len(SIMULATION_DYNAMICS.link_mass_kg) == 8
    assert len(SIMULATION_DYNAMICS.joint_effort_limit_nm) == 6
    assert all(value > 0 for value in SIMULATION_DYNAMICS.link_mass_kg)
    assert all(value > 0 for value in SIMULATION_DYNAMICS.joint_inertia_kg_m2)
    assert all(value > 0 for value in SIMULATION_DYNAMICS.joint_effort_limit_nm)
    assert 'not FANUC specifications' in (MODEL / 'dynamics-profile.json').read_text()


def test_sdf_has_six_actuated_joints_fixed_base_and_racket():
    root = ET.parse(MODEL / 'model.sdf').getroot()
    model = root.find('./model')
    assert model is not None
    revolute = {
        joint.attrib['name']
        for joint in model.findall('./joint')
        if joint.attrib['type'] == 'revolute'
    }
    assert revolute == set(JOINT_NAMES)
    fixed = {
        joint.attrib['name']: joint
        for joint in model.findall('./joint')
        if joint.attrib['type'] == 'fixed'
    }
    assert fixed['world_base_fixed'].findtext('parent') == 'world'
    assert fixed['world_base_fixed'].findtext('child') == 'base_link'
    assert fixed['racket_fixed'].findtext('parent') == 'link_6'
    assert fixed['racket_fixed'].findtext('child') == 'racket'
    assert model.find('./link[@name="racket"]/inertial/mass').text == '0.18'
    assert not any(
        element.attrib.get('name') == 'racket' and element.attrib.get('type')
        for element in root.iter('model')
    )


def test_all_visual_mesh_uris_resolve_to_packaged_assets():
    root = ET.parse(MODEL / 'model.sdf').getroot()
    for uri in root.findall('.//mesh/uri'):
        assert uri.text.startswith('model://fanuc_lrmate200id/visual/')
        assert (MODEL / 'visual' / Path(uri.text).name).is_file()
    assert len(list((MODEL / 'visual').glob('*.stl'))) == 7
    assert (MODEL / 'LICENSE').is_file()
    assert (MODEL / 'PROVENANCE.txt').is_file()
