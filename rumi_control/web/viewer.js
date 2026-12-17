// 3-D URDF viewer for the Rumi dashboard (three.js). Loads the URDF and its STL meshes from /urdf/.
// Solid robot = measured joint angles, ghost = command / reference pose, floating labels = motor IDs.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

const nums = (s, n = 3, d = 0) => (s && s.trim() ? s.trim().split(/\s+/).map(Number) : new Array(n).fill(d));
const FOOT_RADIUS = 0.02;

function parseURDF(text) {
  const doc = new DOMParser().parseFromString(text, 'application/xml');
  const root = doc.documentElement;
  if (root.nodeName !== 'robot') throw new Error('not a URDF');
  const links = {}, joints = {};
  for (const el of root.children) {
    if (el.nodeName === 'link') {
      const visuals = [];
      for (const v of el.getElementsByTagName('visual')) {
        const mesh = v.getElementsByTagName('mesh')[0];
        if (!mesh) continue;
        const o = v.getElementsByTagName('origin')[0];
        const c = v.getElementsByTagName('color')[0];
        visuals.push({
          xyz: nums(o && o.getAttribute('xyz')), rpy: nums(o && o.getAttribute('rpy')),
          file: mesh.getAttribute('filename'), scale: nums(mesh.getAttribute('scale'), 3, 1),
          rgba: c ? nums(c.getAttribute('rgba'), 4, 1) : [0.75, 0.75, 0.78, 1],
        });
      }
      links[el.getAttribute('name')] = { name: el.getAttribute('name'), visuals };
    } else if (el.nodeName === 'joint') {
      const o = el.getElementsByTagName('origin')[0];
      const a = el.getElementsByTagName('axis')[0];
      joints[el.getAttribute('name')] = {
        name: el.getAttribute('name'), type: el.getAttribute('type'),
        parent: el.getElementsByTagName('parent')[0].getAttribute('link'),
        child: el.getElementsByTagName('child')[0].getAttribute('link'),
        xyz: nums(o && o.getAttribute('xyz')), rpy: nums(o && o.getAttribute('rpy')),
        axis: a ? nums(a.getAttribute('xyz')) : [1, 0, 0],
      };
    }
  }
  const children = new Set(Object.values(joints).map((j) => j.child));
  const rootLink = Object.keys(links).find((l) => !children.has(l));
  return { links, joints, root: rootLink };
}

const geometryCache = new Map();
function loadGeometry(url) {
  if (!geometryCache.has(url)) {
    geometryCache.set(url, new STLLoader().loadAsync(url).then((g) => { g.computeBoundingSphere(); return g; }));
  }
  return geometryCache.get(url);
}

function meshUrl(base, file) {
  if (file.startsWith('package://')) file = file.replace(/^package:\/\/[^/]+\//, '');
  return /^(https?:)?\//.test(file) ? file : base + file;
}

function buildRobot(model, base, makeMaterial, onMeshesLoaded) {
  const linkObj = {}, jointObj = {};
  const pending = [];
  for (const [name, link] of Object.entries(model.links)) {
    const g = new THREE.Group();
    g.name = name;
    linkObj[name] = g;
    for (const v of link.visuals) {
      const holder = new THREE.Group();
      holder.position.set(...v.xyz);
      holder.rotation.set(v.rpy[0], v.rpy[1], v.rpy[2], 'ZYX');
      holder.scale.set(...v.scale);
      g.add(holder);
      pending.push(loadGeometry(meshUrl(base, v.file)).then((geom) => {
        const mesh = new THREE.Mesh(geom, makeMaterial(v, name));
        mesh.userData.link = name;
        holder.add(mesh);
      }).catch((e) => console.warn('mesh', v.file, e)));
    }
  }
  for (const j of Object.values(model.joints)) {
    const origin = new THREE.Group();
    origin.position.set(...j.xyz);
    origin.rotation.set(j.rpy[0], j.rpy[1], j.rpy[2], 'ZYX');
    const motion = new THREE.Group();
    origin.add(motion);
    motion.add(linkObj[j.child]);
    linkObj[j.parent].add(origin);
    jointObj[j.name] = { origin, motion, axis: new THREE.Vector3(...j.axis).normalize(), def: j };
  }
  Promise.all(pending).then(() => onMeshesLoaded && onMeshesLoaded());
  return { root: linkObj[model.root], linkObj, jointObj };
}

export async function createViewer(container, urdfUrl, opts = {}) {
  const model = parseURDF(await (await fetch(urdfUrl)).text());
  const base = urdfUrl.slice(0, urdfUrl.lastIndexOf('/') + 1);
  const footPoint = new THREE.Vector3(...(opts.footPoint || [0.20216, 0, -0.04446]));
  const linkToJoint = {};
  for (const j of Object.values(model.joints)) linkToJoint[j.child] = j.name;

  const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  container.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0e1117);
  const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 50);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  const home = () => { camera.position.set(0.62, 0.42, 0.62); controls.target.set(0, 0.13, 0); controls.update(); };
  home();
  scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x1a1d24, 1.1));
  const sun = new THREE.DirectionalLight(0xffffff, 1.8);
  sun.position.set(1.2, 2.0, 1.4);
  scene.add(sun);
  const rim = new THREE.DirectionalLight(0x9fc3ff, 0.6);
  rim.position.set(-1.5, 1.0, -1.2);
  scene.add(rim);
  const grid = new THREE.GridHelper(2, 40, 0x2b3242, 0x1b2029);
  scene.add(grid);

  // solid robot (measured) and ghost (command / reference)
  const materials = {};
  let loaded = false;
  const solid = buildRobot(model, base, (v, link) => {
    const m = new THREE.MeshStandardMaterial({ color: new THREE.Color(v.rgba[0], v.rgba[1], v.rgba[2]),
      roughness: 0.62, metalness: 0.12 });
    (materials[link] = materials[link] || []).push(m);
    return m;
  }, () => { loaded = true; opts.onLoaded && opts.onLoaded(); });
  const ghostMat = new THREE.MeshBasicMaterial({ color: 0x5ad1ff, transparent: true, opacity: 0.17, depthWrite: false });
  const ghost = buildRobot(model, base, () => ghostMat);
  const worldSolid = new THREE.Group(), worldGhost = new THREE.Group();
  for (const w of [worldSolid, worldGhost]) { w.rotation.x = -Math.PI / 2; scene.add(w); }   // URDF z-up
  worldSolid.add(solid.root);
  worldGhost.add(ghost.root);
  worldGhost.visible = false;

  const feet = (robot) => Object.keys(model.links).filter((l) => /_calf$/.test(l)).map((l) => {
    const o = new THREE.Object3D();
    o.position.copy(footPoint);
    robot.linkObj[l].add(o);
    return o;
  });
  const solidFeet = feet(solid), ghostFeet = feet(ghost);
  const center = opts.center || [-0.1403, -0.0548];

  function applyPose(robot, world, footObjs, q) {
    for (const [name, j] of Object.entries(robot.jointObj)) {
      const v = q && Number.isFinite(q[name]) ? q[name] : 0;
      j.motion.quaternion.setFromAxisAngle(j.axis, v);
    }
    world.position.set(0, 0, 0);
    world.updateMatrixWorld(true);
    let minY = Infinity;
    const p = new THREE.Vector3();
    for (const f of footObjs) minY = Math.min(minY, f.getWorldPosition(p).y);
    world.position.set(-center[0], Number.isFinite(minY) ? FOOT_RADIUS - minY : 0.1, center[1]);
  }

  // labels (motor IDs)
  const labelLayer = document.createElement('div');
  labelLayer.className = 'labels';
  container.appendChild(labelLayer);
  const labels = {};
  for (const name of Object.keys(model.joints)) {
    const el = document.createElement('div');
    el.className = 'jl';
    el.dataset.joint = name;
    el.addEventListener('click', (e) => { e.stopPropagation(); opts.onSelect && opts.onSelect(name); });
    labelLayer.appendChild(el);
    labels[name] = el;
  }
  let showLabels = true;

  // selected joint: highlight + axis arrow (+ rotation = counter-clockwise seen from the arrow tip)
  let selected = null;
  const arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.09, 0xffd166, 0.025, 0.016);
  arrow.visible = false;
  function select(name) {
    if (selected && solid.jointObj[selected]) tint(selected, 0x000000);
    selected = name && solid.jointObj[name] ? name : null;
    if (selected) {
      tint(selected, 0x3a2a00);
      const j = solid.jointObj[selected];
      j.origin.add(arrow);
      arrow.setDirection(j.axis);
      arrow.visible = true;
    } else arrow.visible = false;
    for (const [n, el] of Object.entries(labels)) el.classList.toggle('sel', n === selected);
  }
  function tint(jointName, hex) {
    const link = model.joints[jointName].child;
    for (const m of materials[link] || []) m.emissive.setHex(hex);
  }

  const raycaster = new THREE.Raycaster(), mouse = new THREE.Vector2();
  let downAt = null;
  renderer.domElement.addEventListener('pointerdown', (e) => { downAt = [e.clientX, e.clientY]; });
  renderer.domElement.addEventListener('pointerup', (e) => {
    if (!downAt || Math.hypot(e.clientX - downAt[0], e.clientY - downAt[1]) > 4) return;
    const r = renderer.domElement.getBoundingClientRect();
    mouse.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    raycaster.setFromCamera(mouse, camera);
    const hit = raycaster.intersectObject(worldSolid, true).find((h) => h.object.userData.link);
    const joint = hit ? linkToJoint[hit.object.userData.link] : null;
    opts.onSelect && opts.onSelect(joint || null);
  });

  function resize() {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    renderer.setSize(w, h, false);
    renderer.domElement.style.width = w + 'px';
    renderer.domElement.style.height = h + 'px';
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(container);
  resize();

  const tmp = new THREE.Vector3();
  function updateLabels() {
    labelLayer.style.display = showLabels ? '' : 'none';
    if (!showLabels) return;
    const w = container.clientWidth, h = container.clientHeight;
    for (const [name, el] of Object.entries(labels)) {
      const j = solid.jointObj[name];
      j.origin.getWorldPosition(tmp);
      tmp.project(camera);
      const vis = tmp.z < 1 && Math.abs(tmp.x) < 1.05 && Math.abs(tmp.y) < 1.05;
      el.style.display = vis && el.textContent ? '' : 'none';
      el.style.transform = `translate(${((tmp.x + 1) / 2) * w}px, ${((1 - tmp.y) / 2) * h}px) translate(-50%, -50%)`;
    }
  }

  applyPose(solid, worldSolid, solidFeet, {});
  (function frame() {
    controls.update();
    renderer.render(scene, camera);
    updateLabels();
    requestAnimationFrame(frame);
  })();

  return {
    model,
    get loaded() { return loaded; },
    setPose: (q) => applyPose(solid, worldSolid, solidFeet, q),
    setGhost: (q) => {
      worldGhost.visible = !!q;
      if (q) applyPose(ghost, worldGhost, ghostFeet, q);
    },
    setLabels: (map) => {             // {joint: {text, cls}}
      for (const [name, el] of Object.entries(labels)) {
        const v = map[name];
        el.textContent = v ? v.text : '';
        el.className = 'jl' + (v && v.cls ? ' ' + v.cls : '') + (name === selected ? ' sel' : '');
      }
    },
    showLabels: (on) => { showLabels = on; },
    select,
    resetView: home,
  };
}
