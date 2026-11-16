// 3D view of the site and the live state (Three.js). Map frame is ENU (x east, y north, z up);
// Three.js is y-up, so ENU (x, y, z) is drawn at (x, z, -y), a proper rotation.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { CSS2DRenderer, CSS2DObject } from 'three/addons/CSS2DRenderer.js';

const COL = {
  master: 0xf0b429, slave: 0x3d9bff, failed: 0x7a828c, target: 0xff4d4d,
  fix: 0xff8c1a, radar: 0xff6b6b, asset: 0xffd54a, dock: 0x4cd07d, ground: 0x1f2a1e,
};
const ROLE_CSS = { master: '#f0b429', slave: '#3d9bff', failed: '#7a828c' };
const TRAIL_MAX = 3000;

const v3 = (p) => new THREE.Vector3(p[0], p[2], -p[1]);
const q4 = (q) => new THREE.Quaternion(q[0], q[2], -q[1], q[3]);   // xyzw, ENU -> three

function label(text, color, cls = 'lbl') {
  const div = document.createElement('div');
  div.className = cls;
  div.style.setProperty('--c', color);
  div.innerHTML = text;
  return new CSS2DObject(div);
}

function line(points, color, opacity = 1, dashed = false) {
  const g = new THREE.BufferGeometry().setFromPoints(points);
  const m = dashed
    ? new THREE.LineDashedMaterial({ color, transparent: true, opacity, dashSize: 6, gapSize: 5 })
    : new THREE.LineBasicMaterial({ color, transparent: opacity < 1, opacity });
  const l = new THREE.Line(g, m);
  if (dashed) l.computeLineDistances();
  l.frustumCulled = false;   // moving lines keep their first bounding sphere
  return l;
}

function ring(center, radius, color, opacity = 0.8, dashed = false, z = 0.4) {
  const n = Math.max(96, Math.round(radius / 8));
  const pts = [];
  for (let k = 0; k <= n; k++) {
    const a = (2 * Math.PI * k) / n;
    pts.push(v3([center[0] + radius * Math.cos(a), center[1] + radius * Math.sin(a), z]));
  }
  return line(pts, color, opacity, dashed);
}

// a quadrotor, ~0.5 m across, built in body FLU and drawn in three coordinates
function quad(color, span = 0.5) {
  const g = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({ color: 0x2b2f36, roughness: 0.6, metalness: 0.2 });
  const acc = new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.6 });
  g.add(new THREE.Mesh(new THREE.BoxGeometry(span * 0.3, span * 0.12, span * 0.3), mat));
  const arm = new THREE.BoxGeometry(span * 0.72, span * 0.04, span * 0.05);
  for (const a of [Math.PI / 4, -Math.PI / 4]) {
    const m = new THREE.Mesh(arm, mat);
    m.rotation.y = a;
    g.add(m);
  }
  const rotor = new THREE.CylinderGeometry(span * 0.16, span * 0.16, span * 0.01, 20);
  for (const [x, z] of [[1, 1], [1, -1], [-1, 1], [-1, -1]]) {
    const m = new THREE.Mesh(rotor, x > 0 ? acc : mat);   // front rotors coloured
    m.position.set(x * span * 0.255, span * 0.05, z * span * 0.255);
    g.add(m);
  }
  return g;
}

class Trail {
  constructor(scene, color, opacity = 0.85) {
    this.pos = new Float32Array(TRAIL_MAX * 3);
    this.n = 0;
    this.geom = new THREE.BufferGeometry();
    this.geom.setAttribute('position', new THREE.BufferAttribute(this.pos, 3));
    this.geom.setDrawRange(0, 0);
    this.line = new THREE.Line(this.geom, new THREE.LineBasicMaterial({ color, transparent: true, opacity }));
    this.line.frustumCulled = false;
    this.last = null;
    scene.add(this.line);
  }
  push(p, step = 1.0) {
    if (this.last && this.last.distanceTo(p) < step) return;
    if (this.n === TRAIL_MAX) {   // drop the oldest half
      this.pos.copyWithin(0, (TRAIL_MAX / 2) * 3);
      this.n = TRAIL_MAX / 2;
    }
    this.pos.set([p.x, p.y, p.z], this.n * 3);
    this.n++;
    this.last = p.clone();
    this.geom.setDrawRange(0, this.n);
    this.geom.attributes.position.needsUpdate = true;
    this.geom.computeBoundingSphere();
  }
  clear() { this.n = 0; this.last = null; this.geom.setDrawRange(0, 0); }
}

// camera footprint: a pyramid with apex at the origin looking along +z, base corners at (±1, ±1, 1)
function frustum(color) {
  const g = new THREE.BufferGeometry();
  const c = [[1, 1], [-1, 1], [-1, -1], [1, -1]];
  const tri = [];
  for (let k = 0; k < 4; k++) {
    const [a, b] = [c[k], c[(k + 1) % 4]];
    tri.push(0, 0, 0, a[0], a[1], 1, b[0], b[1], 1);
  }
  g.setAttribute('position', new THREE.Float32BufferAttribute(tri, 3));
  const faces = new THREE.Mesh(g, new THREE.MeshBasicMaterial({
    color, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false }));
  const edges = [];
  for (let k = 0; k < 4; k++) {
    const [a, b] = [c[k], c[(k + 1) % 4]];
    edges.push(0, 0, 0, a[0], a[1], 1, a[0], a[1], 1, b[0], b[1], 1);
  }
  const eg = new THREE.BufferGeometry();
  eg.setAttribute('position', new THREE.Float32BufferAttribute(edges, 3));
  const lines = new THREE.LineSegments(eg, new THREE.LineBasicMaterial({ color, transparent: true, opacity: 0.35 }));
  const grp = new THREE.Group();
  grp.add(faces, lines);
  return grp;
}

function ellipsoidMesh(color, opacity, wire = false) {
  const m = new THREE.Mesh(new THREE.SphereGeometry(1, 32, 16), new THREE.MeshBasicMaterial({
    color, transparent: true, opacity, depthWrite: false, wireframe: wire }));
  m.visible = false;
  return m;
}

function setEllipsoid(mesh, center, ell) {
  const [a, b, c] = ell.axes.map(v3);
  const basis = new THREE.Matrix4().makeBasis(a, b, c);
  mesh.quaternion.setFromRotationMatrix(basis);
  mesh.scale.set(...ell.radii.map((r) => Math.max(r, 0.05)));
  mesh.position.copy(center);
  mesh.visible = true;
}

export function createScene(container, config) {
  const site = config.site;
  const cam = config.camera;
  const renderer = new THREE.WebGLRenderer({ antialias: true, logarithmicDepthBuffer: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  container.appendChild(renderer.domElement);
  const css = new CSS2DRenderer();
  css.domElement.style.position = 'absolute';
  css.domElement.style.top = '0';
  css.domElement.style.pointerEvents = 'none';
  container.appendChild(css.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0b0e12);
  scene.fog = new THREE.Fog(0x0b0e12, 3500, 9000);
  const camera = new THREE.PerspectiveCamera(50, 1, 0.3, 30000);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI * 0.495;
  controls.screenSpacePanning = false;
  controls.maxDistance = 9000;

  scene.add(new THREE.HemisphereLight(0xdfe8ff, 0x2a3324, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.4);
  sun.position.set(-800, 1500, 600);
  scene.add(sun);

  // -- static site ------------------------------------------------------------------------------
  const siteGroup = new THREE.Group();
  scene.add(siteGroup);
  const gs = site.ground_size || 6000;
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(gs, gs), new THREE.MeshStandardMaterial({ color: COL.ground, roughness: 1 }));
  ground.rotation.x = -Math.PI / 2;
  siteGroup.add(ground);
  const grid = new THREE.GridHelper(4000, 40, 0x3c4a3a, 0x2b3729);
  grid.position.y = 0.05;
  siteGroup.add(grid);

  const grey = new THREE.MeshStandardMaterial({ color: 0x9a9890, roughness: 0.8 });
  const a = site.asset;
  const pad = new THREE.Mesh(new THREE.BoxGeometry(a.pad[0], 0.1, a.pad[1]), new THREE.MeshStandardMaterial({ color: 0x5a5c5e }));
  pad.position.y = 0.05;
  siteGroup.add(pad);
  const [fx, fy, fh] = a.fence;
  siteGroup.add(line([[1, 1], [-1, 1], [-1, -1], [1, -1], [1, 1]].map(([x, y]) => v3([x * fx / 2, y * fy / 2, fh])), COL.asset));
  for (const [x, y, sx, sy, h] of a.buildings) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(sx, h, sy), grey);
    m.position.copy(v3([x, y, h / 2]));
    siteGroup.add(m);
  }
  for (const [x, y, r, h] of a.tanks) {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, h, 24), grey);
    m.position.copy(v3([x, y, h / 2]));
    siteGroup.add(m);
  }
  {
    const [x, y, h] = a.mast;
    const m = new THREE.Mesh(new THREE.CylinderGeometry(0.4, 0.4, h, 8), grey);
    m.position.copy(v3([x, y, h / 2]));
    siteGroup.add(m);
  }
  const assetLbl = label(a.label, '#ffd54a', 'lbl site');
  assetLbl.position.copy(v3([0, 0, 30]));
  siteGroup.add(assetLbl);
  siteGroup.add(ring([0, 0], site.dock_ring, COL.dock, 0.55, true));
  siteGroup.add(ring([0, 0], 30, COL.target, 0.5, true, 0.6));

  const rd = site.radar;
  const radarPos = [rd.position[0], rd.position[1], rd.mast_height];
  const mast = new THREE.Mesh(new THREE.CylinderGeometry(0.35, 0.35, rd.mast_height, 8), new THREE.MeshStandardMaterial({ color: COL.radar }));
  mast.position.copy(v3([rd.position[0], rd.position[1], rd.mast_height / 2]));
  siteGroup.add(mast);
  const antenna = new THREE.Mesh(new THREE.BoxGeometry(0.3, 1.4, 4), new THREE.MeshStandardMaterial({ color: COL.radar }));
  antenna.position.copy(v3(radarPos)).add(new THREE.Vector3(0, 0.8, 0));
  siteGroup.add(antenna);
  const radarLbl = label(rd.label, '#ff6b6b', 'lbl site');
  radarLbl.position.copy(v3([rd.position[0], rd.position[1], rd.mast_height + 14]));
  siteGroup.add(radarLbl);
  for (const r of rd.rings) {
    siteGroup.add(ring(rd.position, r, COL.radar, 0.55));
    const l = label(`radar ${r / 1000} km`, '#ff6b6b', 'lbl site');
    l.position.copy(v3([rd.position[0], rd.position[1] + r + 20, 2]));
    siteGroup.add(l);
  }

  site.docks.forEach((d) => {
    const [x, y] = d.position;
    const m = new THREE.Mesh(new THREE.BoxGeometry(5, 0.12, 5), new THREE.MeshStandardMaterial({ color: COL.dock }));
    m.position.copy(v3([x, y, 0.06]));
    m.rotation.y = Math.atan2(y, x);
    siteGroup.add(m);
    const l = label(d.name, '#4cd07d', 'lbl site');
    l.position.copy(v3([x, y - 8, 0.5]));
    siteGroup.add(l);
  });

  const road = new THREE.MeshStandardMaterial({ color: 0x2a2b2d, roughness: 1 });
  for (const [x0, y0, x1, y1, w] of site.roads || []) {
    const len = Math.hypot(x1 - x0, y1 - y0);
    const m = new THREE.Mesh(new THREE.PlaneGeometry(len, w), road);
    m.rotation.x = -Math.PI / 2;
    m.rotation.z = Math.atan2(y1 - y0, x1 - x0);
    m.position.copy(v3([(x0 + x1) / 2, (y0 + y1) / 2, 0.03]));
    siteGroup.add(m);
  }

  const trees = site.trees_list || [];
  if (trees.length) {
    const inst = new THREE.InstancedMesh(new THREE.ConeGeometry(1, 2.4, 7),
      new THREE.MeshStandardMaterial({ color: 0x2f5a2c, roughness: 1 }), trees.length);
    const mtx = new THREE.Matrix4();
    trees.forEach(([x, y, t, c], k) => {
      mtx.compose(v3([x, y, t + c * 0.9]), new THREE.Quaternion(), new THREE.Vector3(c, c * 1.2, c));
      inst.setMatrixAt(k, mtx);
    });
    siteGroup.add(inst);
  }
  const north = label('N ↑', '#dfe5ec', 'lbl site');
  north.position.copy(v3([0, site.dock_ring + 120, 1]));
  siteGroup.add(north);

  const patrol = line((site.patrol_arc || []).map(v3), COL.master, 0.8, true);
  patrol.visible = false;
  scene.add(patrol);

  // -- dynamic objects --------------------------------------------------------------------------
  const layers = { labels: true, rays: true, fov: true, uncertainty: true, radar: true, stations: true,
                   trails: true, truth: true, enlarge: true };
  let k = site.marker_scale || 4;

  const drones = new Map();
  function drone(id) {
    if (drones.has(id)) return drones.get(id);
    const g = new THREE.Group();
    const body = quad(COL.slave);
    const halo = new THREE.Mesh(new THREE.SphereGeometry(0.8, 20, 12),
      new THREE.MeshBasicMaterial({ color: COL.slave, transparent: true, opacity: 0.28, depthWrite: false }));
    const lbl = label('', ROLE_CSS.slave);
    lbl.position.set(0, 3, 0);
    g.add(body, halo, lbl);
    scene.add(g);
    const stalk = line([new THREE.Vector3(), new THREE.Vector3()], 0xbfc6cf, 0.35);
    scene.add(stalk);
    const fov = frustum(COL.slave);
    fov.visible = false;
    scene.add(fov);
    const station = new THREE.Mesh(new THREE.OctahedronGeometry(1.5),
      new THREE.MeshBasicMaterial({ color: COL.slave, wireframe: true }));
    station.visible = false;
    scene.add(station);
    const toStation = line([new THREE.Vector3(), new THREE.Vector3()], COL.slave, 0.6, true);
    toStation.visible = false;
    scene.add(toStation);
    const ray = line([new THREE.Vector3(), new THREE.Vector3()], COL.slave, 0.95);
    ray.visible = false;
    scene.add(ray);
    const d = { id, g, body, halo, lbl, stalk, fov, station, toStation, ray, role: null,
                trail: new Trail(scene, COL.slave, 0.7), target: null, seen: 0 };
    drones.set(id, d);
    return d;
  }

  function setRole(d, role) {
    if (d.role === role) return;
    d.role = role;
    const c = COL[role] ?? COL.slave;
    d.halo.material.color.setHex(c);
    d.body.children.slice(3).forEach((m, i) => { if (i < 2) { m.material.color.setHex(c); m.material.emissive.setHex(c); } });
    d.trail.line.material.color.setHex(c);
    d.ray.material.color.setHex(c);
    d.station.material.color.setHex(c);
    d.toStation.material.color.setHex(c);
    d.fov.children.forEach((m) => m.material.color.setHex(c));
    d.lbl.element.style.setProperty('--c', ROLE_CSS[role] ?? ROLE_CSS.slave);
  }

  const tgt = { g: new THREE.Group(), body: quad(COL.target, 0.35), target: null, seen: 0 };
  tgt.halo = new THREE.Mesh(new THREE.SphereGeometry(1.0, 20, 12),
    new THREE.MeshBasicMaterial({ color: COL.target, transparent: true, opacity: 0.3, depthWrite: false }));
  tgt.lbl = label('', '#ff4d4d');
  tgt.lbl.position.set(0, 4, 0);
  tgt.g.add(tgt.body, tgt.halo, tgt.lbl);
  tgt.g.visible = false;
  scene.add(tgt.g);
  tgt.trail = new Trail(scene, COL.target, 0.8);
  tgt.arrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 10, COL.target, 3, 1.6);
  tgt.arrow.visible = false;
  scene.add(tgt.arrow);

  const fix = {
    r95: new THREE.Mesh(new THREE.SphereGeometry(1, 32, 16), new THREE.MeshBasicMaterial({ color: COL.fix, transparent: true, opacity: 0.16, depthWrite: false })),
    r50: new THREE.Mesh(new THREE.SphereGeometry(1, 32, 16), new THREE.MeshBasicMaterial({ color: COL.fix, transparent: true, opacity: 0.4, depthWrite: false })),
    err: line([new THREE.Vector3(), new THREE.Vector3()], 0xffffff, 0.9),
    dot: new THREE.Mesh(new THREE.SphereGeometry(0.25, 12, 8), new THREE.MeshBasicMaterial({ color: COL.fix })),
    track: ellipsoidMesh(COL.fix, 0.22, true),
    lbl: label('', '#ff8c1a', 'lbl below'),
  };
  fix.lbl.position.set(0, 0, 0);
  const fixAnchor = new THREE.Object3D();
  fixAnchor.add(fix.lbl);
  scene.add(fix.r95, fix.r50, fix.err, fix.dot, fix.track, fixAnchor);
  for (const o of [fix.r95, fix.r50, fix.err, fix.dot]) o.visible = false;

  const radar = {
    line: line([v3(radarPos), v3(radarPos)], COL.radar, 0.6),
    ell: ellipsoidMesh(COL.radar, 0.13),
    lbl: label('', '#ff6b6b'),
    anchor: new THREE.Object3D(),
  };
  radar.anchor.add(radar.lbl);
  radar.line.visible = false;
  scene.add(radar.line, radar.ell, radar.anchor);

  // -- views ------------------------------------------------------------------------------------
  let follow = null;
  let followLast = null;
  const VIEWS = {
    overview: { eye: [-560, -700, 430], at: [170, 110, 20] },
    asset: { eye: [-260, -300, 170], at: [20, 10, 25] },
    top: { eye: [0, -1, 2600], at: [0, 0, 0] },
  };
  function setView(name) {
    follow = null;
    followLast = null;
    if (VIEWS[name]) {
      camera.position.copy(v3(VIEWS[name].eye));
      controls.target.copy(v3(VIEWS[name].at));
    } else {
      follow = name;   // 'target' | 'master': placed on the next update
    }
  }
  setView('overview');

  function followPos() {
    if (follow === 'target') return tgt.g.visible ? tgt.g.position : (fix.dot.visible ? fix.dot.position : null);
    if (follow === 'master') {
      for (const d of drones.values()) if (d.role === 'master' && d.g.visible) return d.g.position;
    }
    return null;
  }

  // -- update from the live state ---------------------------------------------------------------
  let lastState = null;
  function update(s) {
    lastState = s;
    const mission = s.mission;
    const roles = {};
    (mission?.drones || []).forEach((d) => { roles[d.id] = d; });
    patrol.visible = !!mission?.patrol;

    const seen = new Set();
    for (const st of s.drones) {
      const d = drone(st.id);
      seen.add(st.id);
      const info = roles[st.id];
      const role = s.failed?.includes(st.id) ? 'failed' : info?.role ?? (st.id === (s.estimate?.host ?? 0) ? 'master' : 'slave');
      setRole(d, role);
      d.target = v3(st.pos);
      if (!d.g.visible || d.g.position.distanceTo(d.target) > 200) d.g.position.copy(d.target);
      d.g.visible = true;
      d.body.quaternion.copy(q4(st.q));
      d.trail.push(d.target, 0.8);
      const tag = role === 'master' ? 'M' : role === 'failed' ? '✕' : 'S';
      d.lbl.element.innerHTML = `${tag} drone${st.id}<div class="d">${info?.phase ?? ''} · ${st.pos[2].toFixed(0)} m</div>`;
      // station
      const stn = info?.station;
      d.station.visible = d.toStation.visible = layers.stations && !!stn;
      if (stn) {
        d.station.position.copy(v3(stn));
        d.toStation.geometry.setFromPoints([d.target, v3(stn)]);
        d.toStation.computeLineDistances();
      }
      // camera footprint towards the aim point
      const aim = s.aims?.[st.id];
      d.fov.visible = layers.fov && !!aim && role !== 'failed';
      if (aim) {
        const to = v3(aim);
        const dist = to.distanceTo(d.target);
        const mid = dist > cam.zoom_range;
        const ifov = mid ? cam.modes.mid.ifov : cam.modes.wide.ifov;
        const L = Math.min(Math.max(dist, 60), 400);
        d.fov.position.copy(d.target);
        d.fov.lookAt(to);
        d.fov.scale.set(L * Math.tan(cam.pixels[0] / 2 * ifov), L * Math.tan(cam.pixels[1] / 2 * ifov), L);
      }
    }
    for (const d of drones.values()) {
      if (!seen.has(d.id)) {
        d.g.visible = d.fov.visible = d.station.visible = d.toStation.visible = d.ray.visible = false;
        d.stalk.visible = false;
      }
    }

    // target truth (simulation only)
    const t = s.target;
    tgt.g.visible = layers.truth && !!t;
    tgt.arrow.visible = tgt.g.visible;
    if (t) {
      tgt.target = v3(t.pos);
      if (tgt.position0 === undefined || tgt.g.position.distanceTo(tgt.target) > 200) tgt.g.position.copy(tgt.target);
      tgt.position0 = true;
      const q = q4(t.q);
      tgt.body.quaternion.copy(q);
      tgt.trail.push(tgt.target, 1.0);
      const vb = t.v_body;
      const vel = new THREE.Vector3(vb[0], vb[2], -vb[1]).applyQuaternion(q);
      const speed = vel.length();
      tgt.lbl.element.innerHTML = `TARGET <span class="d">(truth)</span><div class="d">${speed.toFixed(1)} m/s · ${t.pos[2].toFixed(0)} m</div>`;
      if (speed > 0.5) {
        tgt.arrow.setDirection(vel.clone().normalize());
        tgt.arrow.setLength(Math.max(speed, 4), 3 * k / 2, 1.6 * k / 2);
      } else tgt.arrow.visible = false;
    }

    // estimate: rays, fix spheres, track ellipsoid
    const e = s.estimate;
    const pEst = e?.valid ? v3(e.position) : null;
    const rayIds = new Set();
    for (const r of s.rays) {
      const d = drone(r.id);
      rayIds.add(r.id);
      const o = v3(r.o);
      const u = v3(r.u);
      const along = pEst ? pEst.clone().sub(o).dot(u) : 300;
      d.ray.geometry.setFromPoints([o, o.clone().addScaledVector(u, 1.15 * Math.max(along, 20))]);
      d.ray.visible = layers.rays;
    }
    for (const d of drones.values()) if (!rayIds.has(d.id)) d.ray.visible = false;

    const showU = layers.uncertainty;
    if (e?.fix_position && e.r95) {
      const fp = v3(e.fix_position);
      fix.r95.position.copy(fp);
      fix.r95.scale.setScalar(e.r95);
      fix.r50.position.copy(fp);
      fix.r50.scale.setScalar(e.r50 || e.r95 / 1.8);
      fix.r95.visible = fix.r50.visible = showU;
      fixAnchor.position.copy(fp).add(new THREE.Vector3(0, -Math.max(e.r95, 4 * k) - 4, 0));
      const err = s.metrics?.error_fix;
      fix.lbl.element.innerHTML = `fix · ${e.source}<div class="d">r95 ${e.r95.toFixed(1)} m${err != null ? ` · err ${err.toFixed(1)} m` : ''} · n=${e.n_observers}</div>`;
      fix.lbl.visible = layers.labels;
      if (t && layers.truth) {
        fix.err.geometry.setFromPoints([fp, v3(t.pos)]);
        fix.err.visible = true;
      } else fix.err.visible = false;
    } else {
      fix.r95.visible = fix.r50.visible = fix.err.visible = false;
      fix.lbl.visible = false;
    }
    fix.dot.visible = !!pEst;
    if (pEst) {
      fix.dot.position.copy(pEst);
      fix.dot.scale.setScalar(k);
      if (showU && e.track_ellipsoid) setEllipsoid(fix.track, pEst, e.track_ellipsoid);
      else fix.track.visible = false;
      if (!e.fix_position) {   // a track without a fix (one bearing): label the track
        fixAnchor.position.copy(pEst).add(new THREE.Vector3(0, -4 * k, 0));
        const rmax = Math.max(...e.track_ellipsoid.radii);
        fix.lbl.element.innerHTML = `track · no fix yet<div class="d">95 % up to ${rmax.toFixed(0)} m along the ray</div>`;
        fix.lbl.visible = layers.labels;
      }
    } else fix.track.visible = false;

    const r = s.radar;
    const showR = layers.radar && !!r;
    radar.line.visible = showR;
    radar.lbl.visible = showR && layers.labels;
    if (r) {
      const p = v3(r.pos);
      radar.line.geometry.setFromPoints([v3(radarPos), p]);
      if (showR) setEllipsoid(radar.ell, p, r.ellipsoid); else radar.ell.visible = false;
      radar.anchor.position.copy(v3(radarPos)).lerp(p, 0.5);
      radar.lbl.element.innerHTML = `radar<div class="d">r95 ${r.r95.toFixed(0)} m · ${r.range.toFixed(0)} m</div>`;
    } else radar.ell.visible = false;

    for (const d of drones.values()) d.trail.line.visible = layers.trails && d.g.visible;
    tgt.trail.line.visible = layers.trails && layers.truth;
  }

  function reset() {
    for (const d of drones.values()) d.trail.clear();
    tgt.trail.clear();
  }

  function setLayer(name, on) {
    layers[name] = on;
    if (name === 'enlarge') k = on ? (site.marker_scale || 4) : 1;
    if (name === 'labels') container.classList.toggle('hide-labels', !on);
    if (lastState) update(lastState);
  }

  // -- render loop ------------------------------------------------------------------------------
  function resize() {
    const w = container.clientWidth, h = container.clientHeight;
    renderer.setSize(w, h);
    css.setSize(w, h);
    camera.aspect = w / Math.max(h, 1);
    camera.updateProjectionMatrix();
  }
  new ResizeObserver(resize).observe(container);
  resize();

  const clock = new THREE.Clock();
  function frame() {
    const dt = Math.min(clock.getDelta(), 0.1);
    const blend = 1 - Math.exp(-dt / 0.09);   // smooth the 10 Hz state
    for (const d of drones.values()) {
      if (!d.target || !d.g.visible) continue;
      d.g.position.lerp(d.target, blend);
      d.body.scale.setScalar(k);
      d.halo.scale.setScalar(k);
      d.lbl.position.y = 2.2 * k;
      d.stalk.geometry.setFromPoints([d.g.position, new THREE.Vector3(d.g.position.x, 0, d.g.position.z)]);
      d.stalk.visible = true;
    }
    if (tgt.target) {
      tgt.g.position.lerp(tgt.target, blend);
      tgt.body.scale.setScalar(k);
      tgt.halo.scale.setScalar(k);
      tgt.lbl.position.y = 2.5 * k;
      tgt.arrow.position.copy(tgt.g.position);
    }
    antenna.rotation.y += dt * 2 * Math.PI / (rd.rotation_period || 2);

    const fp = follow && followPos();
    if (fp) {
      if (!followLast) {
        // start beyond the followed object, looking back toward the asset (three origin)
        const away = new THREE.Vector3(fp.x, 0, fp.z);
        if (away.length() < 1) away.set(-1, 0, 1);
        away.normalize().applyAxisAngle(new THREE.Vector3(0, 1, 0), 0.5).multiplyScalar(190);
        controls.target.copy(fp);
        camera.position.copy(fp).add(away).add(new THREE.Vector3(0, 95, 0));
      } else {
        const delta = fp.clone().sub(followLast);
        controls.target.add(delta);
        camera.position.add(delta);
      }
      followLast = fp.clone();
    }
    controls.update();
    renderer.render(scene, camera);
    css.render(scene, camera);
    requestAnimationFrame(frame);
  }
  frame();

  return { update, setView, setLayer, reset };
}
