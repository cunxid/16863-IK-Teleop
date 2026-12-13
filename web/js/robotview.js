/* A small three.js view of the robot — used by the 3D IK, webcam-teleop and
 * trajectory pages.
 *
 * It draws the *measured* kinematic chain (web/chains/*.json) as spheres at
 * the joint anchors and cylinders for the links, and — when export-chain has
 * also written the visual export ({robot}_visual.json + {robot}_meshes.bin,
 * the real mesh geometry measured out of the MuJoCo model) — the actual robot
 * body, re-posed every frame from the same chain FK the IK uses. Call
 * `view.loadMeshes(robot)`; without the files the skeleton remains.
 *
 * Frames: MuJoCo is z-up, three.js is y-up. Everything robot-related lives in
 * one group (`mjWorld`) rotated −90° about x, so inside it we can use MuJoCo
 * coordinates directly — same trick as mapping.py, one fixed rotation at the
 * boundary and the rest of the code thinks in robot coordinates.
 *
 * Target cubes are red (left) / green (right), like the MuJoCo scene.
 */

import * as THREE from "../vendor/three.module.min.js";
import { fkArm, homeAngles, add } from "./chain.js";
import * as quat from "./quat.js";

export const TARGET_COLORS = { left: 0xe64535, right: 0x33b352 };
const LINK_COLOR = 0x8d96a0, JOINT_COLOR = 0x39414b, PALM_COLOR = 0x2f81f7;

export class RobotView {
  constructor(container, chain, { onTargetMoved = null } = {}) {
    this.chain = chain;
    this.onTargetMoved = onTargetMoved;
    this.q = { left: homeAngles(chain, "left"), right: homeAngles(chain, "right") };

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    container.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xf2f5f9);

    const sun = new THREE.DirectionalLight(0xffffff, 2.2);
    sun.position.set(2, 4, 1.5);
    this.scene.add(sun, new THREE.AmbientLight(0xffffff, 1.1));
    this.scene.add(new THREE.GridHelper(3, 30, 0xb9c2cc, 0xd7dde3));

    /* MuJoCo-coordinates group: children use (x fwd, y left, z up) directly. */
    this.mjWorld = new THREE.Group();
    this.mjWorld.rotation.x = -Math.PI / 2;
    this.scene.add(this.mjWorld);

    this._buildRobot();
    this._buildTargets();

    /* Orbit camera (minimal, no library): drag = orbit, wheel = zoom. */
    const baseZ = chain.base.pos[2];
    this.lookAt = new THREE.Vector3(0, baseZ + 0.25, 0); // three.js coords (y up)
    /* theta = π/2 puts the camera on the robot's +x side: the robot faces
     * you, mirror-style — the natural view for webcam teleop. Drag to orbit. */
    this.orbit = { theta: Math.PI / 2, phi: 1.25, radius: 2.0 };
    this.camera = new THREE.PerspectiveCamera(42, 1, 0.01, 50);
    this._applyOrbit();
    this._wirePointer(container);

    new ResizeObserver(() => this._resize(container)).observe(container);
    this._resize(container);
  }

  /* ------------------------------------------------------------ building -- */

  _segment(radius, color) {
    const mesh = new THREE.Mesh(
      new THREE.CylinderGeometry(radius, radius, 1, 14),
      new THREE.MeshStandardMaterial({ color, roughness: 0.6 }));
    this.mjWorld.add(mesh);
    return mesh;
  }

  _sphere(radius, color) {
    const mesh = new THREE.Mesh(
      new THREE.SphereGeometry(radius, 18, 14),
      new THREE.MeshStandardMaterial({ color, roughness: 0.5 }));
    this.mjWorld.add(mesh);
    return mesh;
  }

  _buildRobot() {
    this.armMeshes = {};
    for (const arm of ["left", "right"]) {
      const n = this.chain.arms[arm].joints.length;
      this.armMeshes[arm] = {
        joints: Array.from({ length: n }, () => this._sphere(0.028, JOINT_COLOR)),
        links: Array.from({ length: n }, () => this._segment(0.02, LINK_COLOR)), // joint i → next
        palm: this._sphere(0.034, PALM_COLOR),
      };
    }
    // Torso: pelvis → neck (both fixed in the base frame), plus a head.
    const fkL = fkArm(this.chain, "left", this.q.left);
    const fkR = fkArm(this.chain, "right", this.q.right);
    const neck = mid(fkL.joints[0].pos, fkR.joints[0].pos);
    const pelvis = [...this.chain.base.pos.slice(0, 2), this.chain.base.pos[2] - 0.12];
    const trunk = this._segment(0.055, LINK_COLOR);
    poseSegment(trunk, pelvis, add(neck, [0, 0, 0.03]));
    const head = this._sphere(0.065, JOINT_COLOR);
    head.position.set(neck[0], neck[1], neck[2] + 0.14);
    this._trunkParts = [trunk, head];
    this.updateArms();
  }

  _buildTargets() {
    this.targets = {};
    for (const arm of ["left", "right"]) {
      const box = new THREE.Mesh(
        new THREE.BoxGeometry(0.06, 0.06, 0.06),
        new THREE.MeshStandardMaterial({
          color: TARGET_COLORS[arm], transparent: true, opacity: 0.75, roughness: 0.4 }));
      box.userData.arm = arm;
      const fk = fkArm(this.chain, arm, this.q[arm]);
      box.position.set(...fk.palm); // targets start ON the palms, like robot.reset()
      this.mjWorld.add(box);
      this.targets[arm] = box;
    }
  }

  /* ------------------------------------------------------------- updates -- */

  /* Re-pose the skeleton from the current joint angles this.q. */
  updateArms() {
    for (const arm of ["left", "right"]) {
      const fk = fkArm(this.chain, arm, this.q[arm]);
      const m = this.armMeshes[arm];
      fk.joints.forEach((joint, i) => {
        m.joints[i].position.set(...joint.pos);
        const next = i + 1 < fk.joints.length ? fk.joints[i + 1].pos : fk.palm;
        poseSegment(m.links[i], joint.pos, next);
      });
      m.palm.position.set(...fk.palm);
      this._lastFk = this._lastFk || {};
      this._lastFk[arm] = fk;

      /* Real-mesh parts: world = joint frame ∘ (fixed relative transform),
       * with the exact frames the chain FK just computed. */
      if (this.visualParts) {
        for (const part of this.visualParts[arm]) {
          const f = fk.joints[part.joint];
          const p = add(f.pos, quat.rotate(f.rot, part.pos));
          const r = quat.mul(f.rot, part.quat);
          part.mesh.position.set(...p);
          part.mesh.quaternion.set(r[1], r[2], r[3], r[0]); // wxyz → three's xyzw
        }
      }
    }
  }

  /* Load the measured mesh export and swap the skeleton for the real robot.
   * Silently keeps the skeleton if the visual files are missing. */
  async loadMeshes(robot) {
    let manifest, buf;
    try {
      const m = await fetch(`chains/${robot}_visual.json`);
      if (!m.ok) return false;
      manifest = await m.json();
      const b = await fetch(`chains/${manifest.bin}`);
      if (!b.ok) return false;
      buf = await b.arrayBuffer();
    } catch { return false; }

    const geometries = {};
    for (const [name, m] of Object.entries(manifest.meshes)) {
      const g = new THREE.BufferGeometry();
      g.setAttribute("position",
        new THREE.BufferAttribute(new Float32Array(buf, m.vOff, m.vCount * 3), 3));
      g.setIndex(new THREE.BufferAttribute(new Uint32Array(buf, m.fOff, m.fCount * 3), 1));
      g.computeVertexNormals();
      geometries[name] = g;
    }

    this.visualParts = { left: [], right: [] };
    for (const part of manifest.parts) {
      const [r, g, b, a] = part.rgba;
      const mesh = new THREE.Mesh(geometries[part.mesh],
        new THREE.MeshStandardMaterial({
          color: new THREE.Color(r, g, b), roughness: 0.55, metalness: 0.15,
          transparent: a < 1, opacity: a }));
      this.mjWorld.add(mesh);
      if (part.attach === "static") {
        mesh.position.set(...part.pos);
        mesh.quaternion.set(part.quat[1], part.quat[2], part.quat[3], part.quat[0]);
      } else {
        this.visualParts[part.attach.arm].push(
          { mesh, joint: part.attach.joint, pos: part.pos, quat: part.quat });
      }
    }

    /* The real body replaces the teaching skeleton (targets stay). */
    for (const arm of ["left", "right"]) {
      const m = this.armMeshes[arm];
      for (const o of [...m.joints, ...m.links, m.palm]) o.visible = false;
    }
    if (this._trunkParts) for (const o of this._trunkParts) o.visible = false;
    this.updateArms();
    return true;
  }

  palm(arm) { return this._lastFk[arm].palm; }
  getTarget(arm) { return this.targets[arm].position.toArray(); }
  setTarget(arm, pos) { this.targets[arm].position.set(...pos); }

  /* Animation loop: cb(dt) runs before each render. */
  start(cb) {
    let last = performance.now();
    const tick = (now) => {
      requestAnimationFrame(tick);
      const dt = Math.min((now - last) / 1000, 0.05); // clamp pauses/tab switches
      last = now;
      cb(dt);
      this.renderer.render(this.scene, this.camera);
    };
    requestAnimationFrame(tick);
  }

  /* ------------------------------------------- camera + target dragging -- */

  _applyOrbit() {
    const { theta, phi, radius } = this.orbit;
    this.camera.position.set(
      this.lookAt.x + radius * Math.sin(phi) * Math.sin(theta),
      this.lookAt.y + radius * Math.cos(phi),
      this.lookAt.z + radius * Math.sin(phi) * Math.cos(theta));
    this.camera.lookAt(this.lookAt);
  }

  _wirePointer(container) {
    const canvas = this.renderer.domElement;
    const raycaster = new THREE.Raycaster();
    const pointer = new THREE.Vector2();
    let drag = null; // {arm, plane} while dragging a target, "orbit" otherwise

    const setPointer = (ev) => {
      const r = canvas.getBoundingClientRect();
      pointer.set(((ev.clientX - r.left) / r.width) * 2 - 1,
                  -((ev.clientY - r.top) / r.height) * 2 + 1);
    };

    canvas.addEventListener("pointerdown", (ev) => {
      canvas.setPointerCapture(ev.pointerId);
      setPointer(ev);
      raycaster.setFromCamera(pointer, this.camera);
      const hit = this.onTargetMoved &&
        raycaster.intersectObjects(Object.values(this.targets))[0];
      if (hit) {
        // Drag in the camera-facing plane through the cube — feels like
        // moving it on glass; orbit the camera to reach the third axis.
        const normal = this.camera.getWorldDirection(new THREE.Vector3());
        const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(normal, hit.point);
        drag = { arm: hit.object.userData.arm, plane };
      } else {
        drag = "orbit";
      }
    });

    canvas.addEventListener("pointermove", (ev) => {
      if (drag === null) return;
      if (drag === "orbit") {
        this.orbit.theta -= ev.movementX * 0.006;
        this.orbit.phi = clamp(this.orbit.phi - ev.movementY * 0.006, 0.15, Math.PI - 0.3);
        this._applyOrbit();
        return;
      }
      setPointer(ev);
      raycaster.setFromCamera(pointer, this.camera);
      const point = new THREE.Vector3();
      if (raycaster.ray.intersectPlane(drag.plane, point)) {
        const local = this.mjWorld.worldToLocal(point); // back to MuJoCo coords
        this.setTarget(drag.arm, [local.x, local.y, local.z]);
        this.onTargetMoved(drag.arm, [local.x, local.y, local.z]);
      }
    });

    const end = () => { drag = null; };
    canvas.addEventListener("pointerup", end);
    canvas.addEventListener("pointercancel", end);
    canvas.addEventListener("wheel", (ev) => {
      ev.preventDefault();
      this.orbit.radius = clamp(this.orbit.radius * Math.exp(ev.deltaY * 0.001), 0.6, 8);
      this._applyOrbit();
    }, { passive: false });
  }

  _resize(container) {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }
}

/* Place a unit cylinder so it spans from point a to point b (MuJoCo coords). */
function poseSegment(mesh, a, b) {
  const av = new THREE.Vector3(...a), bv = new THREE.Vector3(...b);
  const dir = bv.clone().sub(av);
  mesh.position.copy(av).add(bv).multiplyScalar(0.5);
  mesh.scale.y = Math.max(dir.length(), 1e-6);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
}

const mid = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2];
const clamp = (v, lo, hi) => Math.min(Math.max(v, lo), hi);
