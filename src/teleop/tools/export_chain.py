"""Export each robot's arm kinematics to JSON for the web playgrounds (lesson §11).

The interactive pages in ``web/`` re-implement forward kinematics and
differential IK in a few dozen lines of JavaScript. They need the robot's
geometry — where each arm joint sits, its rotation axis, its limits, the home
pose. Retyping those numbers would let the pages drift away from the real
model, so this tool *measures* them from the actual MuJoCo model and writes
``web/chains/k1.json`` and ``web/chains/t1.json`` (gitignored, like the
models they come from; run after ``uv run setup-assets``).

The exported form is a serial chain of joint frames:

    frame_j = frame_{j-1} · T(offset_pos_j, offset_quat_j) · R(axis_j, q_j)

where frame_0 is the trunk (the floating base at its home height) and each
joint frame has its origin at that joint's anchor point. The palm is a fixed
point ``ee`` in the last joint's frame. This is exactly how MuJoCo composes
body frames — which is why the self-check below can demand agreement to
machine precision, and why ``web/js/chain.js`` is a faithful 40-line mirror.
"""

from __future__ import annotations

import argparse
import json

import mujoco
import numpy as np

from teleop import REPO_ROOT, quat
from teleop.robot import SPECS, Robot, RobotSpec

CHAINS_DIR = REPO_ROOT / "web" / "chains"


def chain_for_spec(spec: RobotSpec) -> dict:
    """Measure one robot's arm chains from its MuJoCo model (see module doc)."""
    robot = Robot(spec)
    model, data = robot.model, robot.data

    # Reference configuration: base at its home height, EVERY joint at zero.
    # (Not the home *pose* — offsets between joint frames must be measured
    # with the joint angles themselves zeroed out.)
    mujoco.mj_resetData(model, data)
    base_body_id = model.jnt_bodyid[model.joint(spec.base_joint).id]
    base_adr = model.jnt_qposadr[model.joint(spec.base_joint).id]
    data.qpos[base_adr + 2] = spec.home_base_height
    mujoco.mj_forward(model, data)

    base_pos = data.body(base_body_id).xpos.copy()
    base_mat = data.body(base_body_id).xmat.reshape(3, 3).copy()

    arms: dict[str, dict] = {}
    for arm_spec in spec.arms:
        home = dict(spec.home_joint_angles)
        prev_pos, prev_mat = base_pos, base_mat
        joints = []
        for name in arm_spec.joint_names:
            jid = model.joint(name).id
            body = data.body(model.jnt_bodyid[jid])
            anchor = data.xanchor[jid].copy()  # joint anchor, world frame
            mat = body.xmat.reshape(3, 3).copy()  # joint frame orientation = body's
            joints.append({
                "name": name,
                # Fixed transform from the previous joint frame to this one:
                "offset_pos": (prev_mat.T @ (anchor - prev_pos)).tolist(),
                "offset_quat": quat.from_matrix(prev_mat.T @ mat).tolist(),
                "axis": model.jnt_axis[jid].tolist(),  # in this joint's frame
                "range": model.jnt_range[jid].tolist(),  # [min, max] rad
                "home": home.get(name, 0.0),  # authored home angle
            })
            prev_pos, prev_mat = anchor, mat
        # The palm, expressed in the last joint's frame (same orientation as
        # the ee body; origin moved from the body origin to the joint anchor).
        ee_body = data.body(robot.arms[arm_spec.name].ee_body_id)
        palm_world = ee_body.xpos + ee_body.xmat.reshape(3, 3) @ np.array(arm_spec.ee_offset)
        arms[arm_spec.name] = {
            "joints": joints,
            "ee": (prev_mat.T @ (palm_world - prev_pos)).tolist(),
        }

    return {
        "robot": spec.name,
        "source": f"measured from {spec.model_file} by `uv run export-chain`",
        "base": {"pos": base_pos.tolist(), "quat": quat.from_matrix(base_mat).tolist()},
        "arms": arms,
    }


def visual_for_spec(spec: RobotSpec, chain: dict) -> tuple[dict, bytes]:
    """Measure the robot's *visual* mesh geoms for the web pages.

    Returns (manifest, mesh_bytes): the manifest lists every visual part with
    its attachment — ``static`` (torso/legs/head at the reference pose) or an
    (arm, joint-index) pair with the part's pose relative to that joint frame
    — and byte ranges into one binary blob of float32 vertices + uint32 faces
    per unique mesh. The web viewer re-poses arm parts from the same joint
    frames web/js/chain.js computes, so the browser shows the real robot.
    """
    robot = Robot(spec)
    model, data = robot.model, robot.data

    # Same reference configuration as chain_for_spec: base at home height,
    # every joint angle zero — chain frame j at q=0 equals the measured frame.
    mujoco.mj_resetData(model, data)
    base_adr = model.jnt_qposadr[model.joint(spec.base_joint).id]
    data.qpos[base_adr + 2] = spec.home_base_height
    mujoco.mj_forward(model, data)

    # Joint frames at reference, keyed by joint name (origin at the anchor,
    # orientation of the joint's body) — identical to the chain export.
    ref_frame: dict[tuple[str, int], tuple[np.ndarray, np.ndarray]] = {}
    arm_of_joint: dict[int, tuple[str, int]] = {}
    for arm_spec in spec.arms:
        for idx, name in enumerate(arm_spec.joint_names):
            jid = model.joint(name).id
            body = data.body(model.jnt_bodyid[jid])
            ref_frame[(arm_spec.name, idx)] = (data.xanchor[jid].copy(),
                                               body.xmat.reshape(3, 3).copy())
            arm_of_joint[jid] = (arm_spec.name, idx)

    def deepest_arm_joint(body_id: int) -> tuple[str, int] | None:
        """Walk ancestors from the geom's body up: the first arm joint met is
        the deepest one, i.e. the last chain frame that moves this body."""
        b = body_id
        while b != 0:
            adr, num = model.body_jntadr[b], model.body_jntnum[b]
            for j in range(adr + num - 1, adr - 1, -1):
                if j in arm_of_joint:
                    return arm_of_joint[j]
            b = model.body_parentid[b]
        return None

    # Visual geoms: mesh-typed, not used for collision (vendor convention).
    gids = [g for g in range(model.ngeom)
            if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
            and model.geom_contype[g] == 0 and model.geom_conaffinity[g] == 0]
    if not gids:  # fallback: every mesh geom
        gids = [g for g in range(model.ngeom)
                if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]

    blob = bytearray()
    meshes: dict[str, dict] = {}
    parts = []
    for g in gids:
        mid = model.geom_dataid[g]
        name = model.mesh(mid).name
        if name not in meshes:
            va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
            fa, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
            verts = model.mesh_vert[va:va + vn].astype("<f4").tobytes()
            faces = model.mesh_face[fa:fa + fn].astype("<u4").tobytes()
            meshes[name] = {"vOff": len(blob), "vCount": int(vn),
                            "fOff": len(blob) + len(verts), "fCount": int(fn)}
            blob += verts + faces
        rgba = (model.mat_rgba[model.geom_matid[g]]
                if model.geom_matid[g] >= 0 else model.geom_rgba[g])
        gpos = data.geom_xpos[g].copy()
        gmat = data.geom_xmat[g].reshape(3, 3).copy()
        attach = deepest_arm_joint(model.geom_bodyid[g])
        if attach is None:
            parts.append({"mesh": name, "rgba": np.asarray(rgba).tolist(),
                          "attach": "static", "pos": gpos.tolist(),
                          "quat": quat.from_matrix(gmat).tolist()})
        else:
            arm_name, idx = attach
            jpos, jmat = ref_frame[(arm_name, idx)]
            parts.append({"mesh": name, "rgba": np.asarray(rgba).tolist(),
                          "attach": {"arm": arm_name, "joint": idx},
                          "pos": (jmat.T @ (gpos - jpos)).tolist(),
                          "quat": quat.from_matrix(jmat.T @ gmat).tolist()})

    manifest = {
        "robot": spec.name,
        "source": f"measured from {spec.model_file} by `uv run export-chain`",
        "bin": f"{spec.name}_meshes.bin",
        "meshes": meshes,
        "parts": parts,
    }
    return manifest, bytes(blob)


def visual_self_check(spec: RobotSpec, chain: dict, manifest: dict,
                      samples: int = 3) -> float:
    """Worst disagreement [m] between chain-frame-posed arm parts and MuJoCo's
    own geom poses, over random in-limit arm configurations."""
    robot = Robot(spec)
    model, data = robot.model, robot.data
    mujoco.mj_resetData(model, data)
    base_adr = model.jnt_qposadr[model.joint(spec.base_joint).id]
    data.qpos[base_adr + 2] = spec.home_base_height
    geom_by_mesh_arm = {}
    for g in range(model.ngeom):
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            geom_by_mesh_arm.setdefault(model.mesh(model.geom_dataid[g]).name, g)

    rng = np.random.default_rng(1)
    worst = 0.0
    for _ in range(samples):
        qs = {}
        for arm in robot.arms.values():
            qs[arm.name] = rng.uniform(arm.joint_min, arm.joint_max)
            data.qpos[arm.qpos_ids] = qs[arm.name]
        mujoco.mj_forward(model, data)
        frames = {name: fk_frames(chain, name, qs[name]) for name in qs}
        for part in manifest["parts"]:
            if part["attach"] == "static":
                continue
            arm, idx = part["attach"]["arm"], part["attach"]["joint"]
            fpos, fquat = frames[arm][idx]
            pred = fpos + quat.rotate(fquat, np.array(part["pos"]))
            g = geom_by_mesh_arm[part["mesh"]]
            worst = max(worst, float(np.linalg.norm(pred - data.geom_xpos[g])))
    return worst


def fk_frames(chain: dict, arm: str, q: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
    """World (pos, quat) of every joint frame — mirrors web/js/chain.js."""
    pos = np.array(chain["base"]["pos"])
    rot = np.array(chain["base"]["quat"])
    frames = []
    for joint, angle in zip(chain["arms"][arm]["joints"], q, strict=True):
        pos = pos + quat.rotate(rot, np.array(joint["offset_pos"]))
        rot = quat.mul(rot, np.array(joint["offset_quat"]))
        rot = quat.mul(rot, quat.from_axis_angle(np.array(joint["axis"]), angle))
        frames.append((pos, rot))
    return frames


def fk_palm(chain: dict, arm: str, q: np.ndarray) -> np.ndarray:
    """Palm world position from a chain dict — the reference implementation
    of the JSON's semantics; ``web/js/chain.js`` mirrors this line for line."""
    pos = np.array(chain["base"]["pos"])
    rot = np.array(chain["base"]["quat"])
    for joint, angle in zip(chain["arms"][arm]["joints"], q, strict=True):
        pos = pos + quat.rotate(rot, np.array(joint["offset_pos"]))
        rot = quat.mul(rot, np.array(joint["offset_quat"]))
        rot = quat.mul(rot, quat.from_axis_angle(np.array(joint["axis"]), angle))
    return pos + quat.rotate(rot, np.array(chain["arms"][arm]["ee"]))


def self_check(spec: RobotSpec, chain: dict, samples: int = 5) -> float:
    """Worst palm-position disagreement [m] between the chain FK and MuJoCo,
    over random in-limit arm poses. Export is only trusted if this is ~0."""
    robot = Robot(spec)
    robot.reset()
    rng = np.random.default_rng(0)
    worst = 0.0
    for _ in range(samples):
        for arm in robot.arms.values():
            q = rng.uniform(arm.joint_min, arm.joint_max)
            robot.data.qpos[arm.qpos_ids] = q
            mujoco.mj_forward(robot.model, robot.data)
            mine = fk_palm(chain, arm.name, q)
            truth = robot.ee_pose(arm).pos
            worst = max(worst, float(np.linalg.norm(mine - truth)))
    return worst


def main() -> None:
    parser = argparse.ArgumentParser(description="Export arm kinematics JSON for the web pages.")
    parser.add_argument("--robot", choices=sorted(SPECS), default=None,
                        help="export just one robot (default: every downloaded one)")
    args = parser.parse_args()

    names = [args.robot] if args.robot else sorted(SPECS)
    CHAINS_DIR.mkdir(parents=True, exist_ok=True)
    for name in names:
        spec = SPECS[name]
        if not spec.scene_path().exists():
            print(f"{name}: model not downloaded, skipping "
                  f"(get it with `uv run setup-assets --robot {name}`)")
            continue
        chain = chain_for_spec(spec)
        error = self_check(spec, chain)
        if error > 1e-9:
            raise SystemExit(f"{name}: chain FK disagrees with MuJoCo by {error:.2e} m")
        out = CHAINS_DIR / f"{name}.json"
        out.write_text(json.dumps(chain, indent=1), encoding="utf-8")
        print(f"{name}: wrote {out.relative_to(REPO_ROOT)} (self-check error {error:.1e} m)")

        manifest, blob = visual_for_spec(spec, chain)
        verror = visual_self_check(spec, chain, manifest)
        if verror > 1e-9:
            raise SystemExit(f"{name}: visual poses disagree with MuJoCo by {verror:.2e} m")
        (CHAINS_DIR / manifest["bin"]).write_bytes(blob)
        vout = CHAINS_DIR / f"{name}_visual.json"
        vout.write_text(json.dumps(manifest), encoding="utf-8")
        print(f"{name}: wrote {vout.relative_to(REPO_ROOT)} + {manifest['bin']} "
              f"({len(manifest['parts'])} parts, {len(blob) / 1e6:.1f} MB, "
              f"self-check error {verror:.1e} m)")


if __name__ == "__main__":
    main()
