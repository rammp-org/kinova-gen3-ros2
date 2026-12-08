// The 3D arm: the URDF in an axScene, joint updates, the URDF collision toggle,
// and cuRobo's spheres (on their links) and world boxes (under the root).
import * as THREE from 'three';
import { axScene } from './vendor/ax/ax-three.js';
import URDFLoader from './vendor/urdf-loader/URDFLoader.js';

const tok = v => getComputedStyle(document.documentElement).getPropertyValue('--ax-' + v).trim();
const col = v => new THREE.Color(tok(v));
const ARM_JOINTS = [1, 2, 3, 4, 5, 6, 7].map(i => `arm_joint_${i}`);
const MM = 1000; // scene units are mm; the URDF is in m
// Tooltips go to innerHTML in ax-three.js; names come from the URDF and cuRobo.
const esc = s => String(s).replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);

export function createView(container, { onPick, onStatus }) {
  const v = axScene(container, { units: 'mm', floor: 700, camera: [1300, 950, 1300], target: [0, 330, 0], triad: false });
  // ROS is Z-up, three is Y-up: x stays, ROS z -> three y, ROS y -> three -z.
  const root = new THREE.Group();
  root.rotation.x = -Math.PI / 2;
  root.scale.setScalar(MM);
  v.scene.add(root);
  triad(v, root);
  budget(v.renderer);

  let robot = null, urdfText = null, knuckle = null, q = null, grip = null;
  let model = null, showColl = false, showCurobo = true;
  const boxes = new THREE.Group();
  root.add(boxes);
  const spheres = [];

  function load(urdf) {
    if (urdf === urdfText) return;
    urdfText = urdf;
    if (robot) { retire(robot); root.remove(robot); robot = null; knuckle = null; }
    if (!urdf) { onStatus('No robot description from the panel node yet.'); return; }
    const manager = new THREE.LoadingManager();
    const loader = new URDFLoader(manager);
    loader.packages = n => '/pkg/' + n; // the node already rewrote mesh URLs; fallback only
    loader.parseCollision = true;
    let started = false, failed = 0;
    manager.onStart = () => { started = true; };
    manager.onError = () => { failed += 1; };
    let r;
    try {
      r = loader.parse(urdf);
    } catch (e) {
      onStatus('The robot description did not parse: ' + e.message);
      return;
    }
    window.axBusy?.(container, true, 'Loading model');
    const done = () => {
      window.axBusy?.(container, false);
      if (urdfText !== urdf) return; // a newer description replaced this one
      style(r);
      robot = r;
      root.add(r);
      knuckle = Object.values(r.joints).find(j => /left_knuckle_joint$/.test(j.name) && !j.isURDFMimicJoint) || null;
      apply();
      placeModel();
      onStatus(failed ? `${failed} mesh files did not load; those links are missing.` : '');
    };
    manager.onLoad = done;
    // No meshes at all (primitives only): the manager never starts.
    setTimeout(() => { if (!started) done(); }, 0);
  }

  function style(r) {
    const base = col('panel').offsetHSL(0, 0, 0.14);
    const edge = new THREE.LineBasicMaterial({ color: col('ink'), transparent: true, opacity: 0.45 });
    const collMat = new THREE.MeshBasicMaterial({ color: col('s5'), transparent: true, opacity: 0.28, depthWrite: false });
    const linkMats = new Map();
    const meshes = [];
    r.traverse(o => { if (o.isMesh) meshes.push(o); });
    for (const m of meshes) {
      let p = m, coll = false, link = null, joint = null;
      for (; p; p = p.parent) {
        if (p.isURDFCollider) coll = true;
        if (!link && p.isURDFLink) link = p;
        if (!joint && p.isURDFJoint && (ARM_JOINTS.includes(p.name) || /knuckle_joint$/.test(p.name))) joint = p;
      }
      if (coll) { m.material = collMat; continue; }
      const key = link ? link.name : '';
      if (!linkMats.has(key)) linkMats.set(key, new THREE.MeshStandardMaterial({ color: base, roughness: 0.6, metalness: 0.2, flatShading: true }));
      m.material = linkMats.get(key);
      const lines = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry, 30), edge.clone());
      m.add(lines);
      m.userData.edges = lines;
      const k = joint ? ARM_JOINTS.indexOf(joint.name) : -1;
      const name = esc(link ? link.name : 'link');
      v.pickable(m, () => k >= 0 && q && q[k] != null
        ? `J${k + 1} · ${name}<br>${(q[k] * 180 / Math.PI).toFixed(1)}°`
        : name, k >= 0 ? () => onPick(k) : () => onPick(-1));
    }
    r.traverse(o => { if (o.isURDFCollider) o.visible = showColl; });
  }

  function apply() {
    if (!robot) return;
    if (q) ARM_JOINTS.forEach((n, i) => { if (q[i] != null && robot.joints[n]) robot.setJointValue(n, q[i]); });
    if (knuckle && grip != null) {
      const lo = knuckle.limit.lower, hi = knuckle.limit.upper;
      knuckle.setJointValue(lo + Math.min(1, Math.max(0, grip)) * (hi - lo));
    }
  }

  function placeModel() {
    spheres.forEach(s => s.parent && s.parent.remove(s));
    spheres.length = 0;
    boxes.children.forEach(retire);
    boxes.clear();
    if (!model) return;
    const frame = robot && model.frame && robot.links[model.frame];
    (frame || root).add(boxes);
    const sMat = new THREE.MeshBasicMaterial({ color: col('s4'), transparent: true, opacity: 0.3, depthWrite: false });
    const sGeo = new THREE.SphereGeometry(1, 14, 10);
    for (const s of model.spheres || []) {
      const link = robot && robot.links[s.link];
      if (!link) continue;
      const m = new THREE.Mesh(sGeo, sMat);
      m.position.set(...s.center);
      m.scale.setScalar(s.radius);
      link.add(m);
      spheres.push(m);
    }
    for (const b of model.world || []) {
      if (!b.dims || !b.pose) continue;
      const m = v.solid(new THREE.BoxGeometry(...b.dims), { color: 'axis' });
      m.material.transparent = true;
      m.material.opacity = 0.55;
      const [x, y, z, qw, qx, qy, qz] = b.pose;
      m.position.set(x, y, z);
      m.quaternion.set(qx, qy, qz, qw);
      v.pickable(m, `${esc(b.name || 'obstacle')} · ${esc(b.layer || 'world')}<br>${esc(b.dims.map(d => (d * MM).toFixed(0)).join(' × '))} mm`);
      boxes.add(m);
    }
    showOverlay();
  }

  function showOverlay() {
    boxes.visible = showCurobo;
    spheres.forEach(s => (s.visible = showCurobo));
  }

  return {
    load,
    setJoints(qNew, gripNew) { q = qNew; grip = gripNew; apply(); },
    showCollision(on) { showColl = on; robot?.traverse(o => { if (o.isURDFCollider) o.visible = on; }); },
    showCurobo(on) { showCurobo = on; showOverlay(); },
    setCollisionModel(m) { model = m; placeModel(); },
  };
}

// On a slow GPU (or software GL) drawing every frame starves the page's timers,
// including the 50 ms jog-hold timer. The GPU work does not show in render()'s
// own time, so watch the frame that follows a draw: if it comes late, draw at
// most 10 times a second.
function budget(renderer) {
  const draw = renderer.render.bind(renderer);
  let drewAt = 0, cost = 0, next = 0;
  renderer.render = (scene, camera) => {
    const t = performance.now();
    if (drewAt) cost = 0.8 * cost + 0.2 * (t - drewAt);
    drewAt = 0;
    if (t < next) return;
    draw(scene, camera);
    drewAt = t;
    next = cost > 30 ? t + 100 : 0;
  };
}

// axScene keeps every pickable; a removed object must stop answering the ray.
function retire(obj) { obj.traverse(o => o.layers.disableAll()); }

// X/Y/Z triad in the arm_mount frame (ROS axes), in a floor corner clear of the arm.
function triad(v, root) {
  const corner = new THREE.Vector3(0.45, 0.45, 0.001);
  [['X', [1, 0, 0], 's2'], ['Y', [0, 1, 0], 's3'], ['Z', [0, 0, 1], 's1']].forEach(([name, d, c]) => {
    const dir = new THREE.Vector3(...d);
    root.add(new THREE.ArrowHelper(dir, corner, 0.14, col(c), 0.025, 0.015));
    const tip = new THREE.Object3D();
    tip.position.copy(dir.clone().multiplyScalar(0.17).add(corner));
    root.add(tip);
    v.label(tip, `${name}, mm`);
  });
}
