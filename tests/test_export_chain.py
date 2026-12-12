"""The exported chain JSON must agree with MuJoCo — exactly (lesson §11).

The web playgrounds (web/03, web/04) do their own forward kinematics from
web/chains/*.json. If that JSON drifted from the real model, the pages would
teach wrong geometry — so here we regenerate the chain in memory and demand
that its FK matches MuJoCo's to machine precision, over random in-limit
poses, for every downloaded robot. ``fk_palm`` is the reference semantics of
the JSON; web/js/chain.js mirrors it line for line.
"""

import json

import numpy as np
import pytest

from teleop.robot import SPECS, Robot
from teleop.tools.export_chain import chain_for_spec, fk_palm, self_check


@pytest.fixture(params=sorted(SPECS))
def spec(request):
    spec = SPECS[request.param]
    if not spec.scene_path().exists():
        pytest.skip(f"{spec.name} model missing — run `uv run setup-assets` first")
    return spec


def test_chain_fk_matches_mujoco_everywhere(spec):
    chain = chain_for_spec(spec)
    assert self_check(spec, chain, samples=10) < 1e-9  # meters


def test_chain_fk_matches_at_the_home_pose(spec):
    """The pose students actually see first: reset() + targets on the palms."""
    chain = chain_for_spec(spec)
    robot = Robot(spec)
    robot.reset()
    for arm in robot.arms.values():
        q_home = robot.data.qpos[arm.qpos_ids]
        assert np.allclose(fk_palm(chain, arm.name, q_home), robot.ee_pose(arm).pos, atol=1e-9)


def test_chain_is_json_serializable_and_self_describing(spec):
    chain = json.loads(json.dumps(chain_for_spec(spec)))  # round-trip like the file
    assert chain["robot"] == spec.name
    for arm_spec in spec.arms:
        joints = chain["arms"][arm_spec.name]["joints"]
        assert [j["name"] for j in joints] == list(arm_spec.joint_names)
        for j in joints:
            assert j["range"][0] < j["range"][1]
            assert j["range"][0] - 1e-9 <= j["home"] <= j["range"][1] + 1e-9


def test_joint_axes_are_exported_in_the_joint_frame(spec):
    """offset_quat must carry ALL fixed rotation so `axis` stays the local
    jnt_axis — if this breaks, the JS jacobian points the wrong way."""
    chain = chain_for_spec(spec)
    robot = Robot(spec)
    for arm_spec in spec.arms:
        for j in chain["arms"][arm_spec.name]["joints"]:
            jid = robot.model.joint(j["name"]).id
            assert np.allclose(j["axis"], robot.model.jnt_axis[jid], atol=1e-12)
