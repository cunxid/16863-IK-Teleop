/* Differential IK in the browser — the JavaScript mirror of src/teleop/ik.py.
 *
 * Same algorithm, same default numbers, same order of steps:
 *   1. pose error → desired twist (gain · error),
 *   2. jacobian restricted to this arm (chain.js computes it),
 *   3. damped least squares:  dq = Jᵀ (J Jᵀ + λ²I)⁻¹ · twist,
 *   4. nullspace posture pull toward the home angles,
 *   5. uniform scale-down to respect the joint speed cap,
 * then the caller integrates: q += dq · dt, clamped to the joint limits.
 *
 * One extra over ik.py: `trackOrientation` can be forced ON for a 4-DoF arm.
 * The Python code refuses to do that (RobotSpec.track_orientation = False,
 * see the DoF-budget note in ik.py) — here it is a demo switch so you can
 * *watch* why: 6 constraint rows into 4 joints corrupts position tracking.
 */

import * as quat from "./quat.js";
import { fkArm, positionJacobian, homeAngles, jointRanges, cross, sub } from "./chain.js";

/* Tuning knobs — identical names and defaults to ik.py's IKSettings. */
export const defaultSettings = () => ({
  posGain: 12.0,     // [1/s] fraction of position error to close per second
  rotGain: 6.0,      // [1/s] same, for orientation (demo switch only here)
  damping: 0.05,     // DLS λ; larger = more stable, slower near targets
  maxJointVel: 4.0,  // [rad/s] per-joint speed cap
  postureGain: 0.5,  // [1/s] nullspace pull toward the home posture
});

/* One arm, one IK step: returns the new q (clamped) and the position error
 * BEFORE the step [m] — mirror of ik.step + ik.solve_arm_velocity. */
export function stepArm(chain, armName, q, targetPos, dt, settings, opts = {}) {
  const fk = fkArm(chain, armName, q);
  const posErr = sub(targetPos, fk.palm);

  // 1+2. Twist and jacobian. Position rows always; orientation rows only for
  // the "what if we ask 4 joints for 6 constraints" demo (target = hold the
  // orientation the palm had at home).
  let twist = posErr.map((e) => settings.posGain * e);
  let J = positionJacobian(fk);
  if (opts.trackOrientation && opts.targetQuat) {
    const rotErr = quat.errorWorld(opts.targetQuat, fk.palmQuat);
    twist = twist.concat(rotErr.map((e) => settings.rotGain * e));
    // Rotation jacobian of a revolute joint is simply its world axis.
    const Jr = [[], [], []];
    for (const joint of fk.joints) {
      Jr[0].push(joint.axisWorld[0]); Jr[1].push(joint.axisWorld[1]); Jr[2].push(joint.axisWorld[2]);
    }
    J = J.concat(Jr);
  }

  // 3. Damped least squares:  dq = Jᵀ (J Jᵀ + λ² I)⁻¹ · twist.
  let dq = dampedLeastSquares(J, twist, settings.damping);

  // 4. Nullspace posture task: drift toward home only in ways the palm can't
  // feel — project through (I − J⁺J) with the (near-)exact pseudo-inverse.
  if (settings.postureGain > 0) {
    const home = homeAngles(chain, armName);
    const dqPosture = q.map((qi, i) => settings.postureGain * (home[i] - qi));
    const leak = dampedLeastSquares(J, matVec(J, dqPosture), 1e-6); // = J⁺ J dqPosture
    dq = dq.map((v, i) => v + dqPosture[i] - leak[i]);
  }

  // 5. Uniform scale-down if any joint would exceed the speed cap.
  const peak = Math.max(...dq.map(Math.abs));
  if (peak > settings.maxJointVel) dq = dq.map((v) => (v * settings.maxJointVel) / peak);

  // Integrate one tick and clamp to the joint limits (as ik.step does).
  const ranges = jointRanges(chain, armName);
  const qNew = q.map((qi, i) =>
    Math.min(Math.max(qi + dq[i] * dt, ranges[i][0]), ranges[i][1]));
  return { q: qNew, posErr: Math.hypot(...posErr), dq };
}

/* dq = Jᵀ (J Jᵀ + λ²I)⁻¹ · b, for a small m×n jacobian (m = 3 or 6). */
export function dampedLeastSquares(J, b, damping) {
  const m = J.length;
  const JJt = [];
  for (let i = 0; i < m; i++) {
    JJt.push([]);
    for (let j = 0; j < m; j++) {
      let s = i === j ? damping * damping : 0;
      for (let k = 0; k < J[0].length; k++) s += J[i][k] * J[j][k];
      JJt[i].push(s);
    }
  }
  const y = solve(JJt, b.slice());
  return J[0].map((_, col) => J.reduce((s, row, i) => s + row[col] * y[i], 0)); // Jᵀ y
}

/* Solve A x = b by Gaussian elimination with partial pivoting (A is tiny:
 * 3×3 or 6×6 — numpy.linalg.solve's job in ik.py). Mutates its arguments. */
export function solve(A, b) {
  const n = A.length;
  for (let col = 0; col < n; col++) {
    let piv = col;
    for (let r = col + 1; r < n; r++) if (Math.abs(A[r][col]) > Math.abs(A[piv][col])) piv = r;
    [A[col], A[piv]] = [A[piv], A[col]];
    [b[col], b[piv]] = [b[piv], b[col]];
    for (let r = col + 1; r < n; r++) {
      const f = A[r][col] / A[col][col];
      for (let c = col; c < n; c++) A[r][c] -= f * A[col][c];
      b[r] -= f * b[col];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = b[r];
    for (let c = r + 1; c < n; c++) s -= A[r][c] * x[c];
    x[r] = s / A[r][r];
  }
  return x;
}

const matVec = (A, v) => A.map((row) => row.reduce((s, a, i) => s + a * v[i], 0));
