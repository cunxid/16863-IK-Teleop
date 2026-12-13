/* Forward kinematics over the measured chain JSON — the JavaScript mirror of
 * `fk_palm` in src/teleop/tools/export_chain.py.
 *
 * A chain file (web/chains/k1.json, written by `uv run export-chain`)
 * describes each arm as a serial chain of joint frames:
 *
 *     frame_j = frame_{j-1} · T(offset_pos, offset_quat) · R(axis, q_j)
 *
 * All positions are meters in the MuJoCo world frame (x forward, y left,
 * z up); quaternions are wxyz. The numbers are *measured from the real
 * MuJoCo model*, so what you see in these pages is the actual robot geometry,
 * not a cartoon of it.
 */

import * as quat from "./quat.js";

/* Fetch a chain JSON; throws a student-friendly error if it is missing. */
export async function loadChain(robot) {
  const resp = await fetch(`chains/${robot}.json`).catch(() => null);
  if (!resp || !resp.ok) {
    throw new Error(
      `chains/${robot}.json not found — generate it with:  ` +
      `uv run setup-assets && uv run export-chain  (then reload)`);
  }
  return resp.json();
}

/* Forward kinematics for one arm at joint angles q (array, radians).
 * Returns every joint's world position + world axis (needed for drawing and
 * for the jacobian), the palm position, and the palm orientation. */
export function fkArm(chain, armName, q) {
  let pos = chain.base.pos;
  let rot = chain.base.quat;
  const joints = [];
  chain.arms[armName].joints.forEach((joint, i) => {
    pos = add(pos, quat.rotate(rot, joint.offset_pos));          // fixed offset...
    rot = quat.mul(rot, joint.offset_quat);
    rot = quat.mul(rot, quat.fromAxisAngle(joint.axis, q[i]));   // ...then the joint turns
    joints.push({ name: joint.name, pos, rot, axisWorld: quat.rotate(rot, joint.axis) });
  });
  return { joints, palm: add(pos, quat.rotate(rot, chain.arms[armName].ee)), palmQuat: rot };
}

/* Position jacobian (3×n, row-major array of rows): for a revolute joint,
 * column i = axis_i × (palm − anchor_i) — "how the palm moves if only joint i
 * turns". MuJoCo's mj_jac computes exactly this for ik.py. */
export function positionJacobian(fk) {
  const J = [[], [], []];
  for (const joint of fk.joints) {
    const r = sub(fk.palm, joint.pos);
    const c = cross(joint.axisWorld, r);
    J[0].push(c[0]); J[1].push(c[1]); J[2].push(c[2]);
  }
  return J;
}

/* Convenience accessors for one arm's scalars. */
export const homeAngles = (chain, arm) => chain.arms[arm].joints.map((j) => j.home);
export const jointRanges = (chain, arm) => chain.arms[arm].joints.map((j) => j.range);
export const jointNames = (chain, arm) => chain.arms[arm].joints.map((j) => j.name);

export const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const cross = (a, b) => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
