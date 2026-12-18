// Rendering, input and HUD for the kite simulator. Physics lives in physics.js.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);   // physics frame: z up, x downwind
const DATA = globalThis.KITE_DATA;
// The kite (web/kites/): the LEI-V3 (default), or with ?kite=ap2 | megawes a rigid-wing
// aircraft (experimental) with its own tether and ground station for the HUD, the plots
// and the limits; the V3's optimum (and its ghost) does not apply. The menu reloads the
// page with the kite chosen there.
const KITES = { v3: DATA, ap2: globalThis.AP2_DATA, megawes: globalThis.MEGAWES_DATA };
const KITE = (() => { const k = new URLSearchParams(location.search).get("kite"); return k && KITES[k] ? k : "v3"; })();
const PLANE = KITE === "v3" ? null : KITES[KITE];
if (PLANE) {
  const { linear_density, ...teth } = PLANE.tether;
  DATA.tether = { ...teth, density: linear_density / (Math.PI * (teth.diameter / 2) ** 2) };
  DATA.winch = { ...PLANE.winch };
  delete DATA.optimum;
}
// every kite in the same words, from its data: name, type, span, area, mass
function kiteFacts(k) {
  const d = KITES[k];
  if (!d) return null;
  if (k === "v3") {
    const ref = (d.coeffs6dof || {}).reference, rb = (d.coeffs6dof || {}).rigid_body;
    return { name: "LEI-V3", type: "soft kite", b: ref ? ref.b_ref : null, S: ref ? ref.S_ref : null, m: rb ? rb.mass : d.mass, extra: " with its KCU" };
  }
  return { name: k === "ap2" ? "Ampyx AP2" : "MegAWES", type: "rigid wing", b: d.b, S: d.S, m: d.mass, extra: "" };
}
const factsText = (f) => [f.b && `${f.b.toFixed(1)} m span`, f.S && `${f.S.toFixed(f.S < 100 ? 1 : 0)} m²`].filter(Boolean).join(", ");
const massText = (m) => m >= 1000 ? `${(m / 1000).toFixed(1)} t` : `${m.toFixed(1)} kg`;
// the aircraft's texts: menu, help, the tether span shown
const PLANE_TEXT = {
  ap2: { short: "AP2", span: "flown", spanNote: "Malz 2019's flown cycle, est.", windDefault: 8,
         sub: "Aerodynamics, mass, inertia and tether from the published reference model of Malz et al. 2019, a rigid-body aircraft on the dynamic tether. The ground station is read off the paper's flown pumping cycle; parts are estimates. No optimum is known for the AP2.",
         winch: "Automatic winch (reel-out on the paper's flown force–speed line, reel-in at 8 m/s)",
         hard: "Hands off it flies trimmed for a few seconds, then spirals." },
  megawes: { short: "MegAWES", span: "MegAWES", spanNote: "MegAWES's reel-out end and retraction target", windDefault: 12,
         sub: "TU Delft's reference aircraft for a 3 MW system. Aerodynamics, mass, inertia, tether, winch and shape from the open-source MegAWES simulator (Apache-2.0), a rigid-body aircraft on the dynamic tether; parts are estimates. No optimum in AWESim yet.",
         winch: "Automatic winch as in MegAWES (reel-out T = 4C v², 0.5–1 MN; reel-in at 470 kN)",
         hard: "It is heavy and slow to answer: plan the turns early; the ailerons alone barely roll it." },
}[KITE] || null;
const { KiteSim, vec } = globalThis.KitePhysics;

// ---------------- scene ----------------
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
// the 3D view: the whole window, or at layer 3 the part left of the sidebar (layoutView)
const SIDE_W = 380;                                    // [CSS px] the layer-3 sidebar
const viewW = () => window.innerWidth - (document.body.classList.contains("l3") ? SIDE_W : 0);
renderer.setSize(window.innerWidth, window.innerHeight);
document.body.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x9cc4e4);
scene.fog = new THREE.Fog(0x9cc4e4, 600, 2500);
const camera = new THREE.PerspectiveCamera(50, window.innerWidth / window.innerHeight, 0.5, 5000);
camera.position.set(-20, 0, 2);
const orbit = new OrbitControls(camera, renderer.domElement);
orbit.enabled = false;

scene.add(new THREE.HemisphereLight(0xeaf4ff, 0xb8c8a8, 1.3));
const camLight = new THREE.DirectionalLight(0xffffff, 0.9);
scene.add(camLight);
const sun = new THREE.DirectionalLight(0xffffff, 1.6);
sun.position.set(-300, -200, 500);
scene.add(sun);

const ground = new THREE.Mesh(new THREE.PlaneGeometry(6000, 6000), new THREE.MeshLambertMaterial({ color: 0x6f9a52 }));
scene.add(ground);
const grid = new THREE.GridHelper(2000, 80, 0x557a40, 0x5f8848);
grid.rotation.x = Math.PI / 2; grid.position.z = 0.05;
scene.add(grid);

// ground station, after Kitepower's GS2: base frame and tarp housing, open on the kite side (+x).
// One group, so it can swivel. Sizes are estimates.
const GS_LEN = 6.0, GS_WID = 2.6, BASE_H = 0.3;              // base frame [m]: along the drum axis (y), across (x), height
const HOUSE_LEN = 4.6, HOUSE_WID = 2.4, HOUSE_H = 2.2;       // tarp housing [m]
const HOUSE_WALL_H = 1.4, HOUSE_CHAMF = 0.9, HOUSE_OPEN = 2.6;   // kite-side wall height, slope depth, window length [m]
const TETHER_COLOR = 0x33383d;                                // flying tether, drum piece and wound turns
const TARP_COLOR = 0x1f4fbf, TARP_EDGE = 0x0d2458;           // tarp blue
const TARP_OPACITY = 0.3;                                    // lower = drum easier to see
const DRUM_R = 0.5, DRUM_LEN = 1.8;                          // drum [m]
const groundStation = new THREE.Group(); scene.add(groundStation);
const gsBase = new THREE.Mesh(new THREE.BoxGeometry(GS_WID, GS_LEN, BASE_H), new THREE.MeshLambertMaterial({ color: 0x234a9a }));
gsBase.position.z = BASE_H / 2; groundStation.add(gsBase);
const tarpMat = new THREE.MeshLambertMaterial({ color: TARP_COLOR, transparent: true, opacity: TARP_OPACITY, side: THREE.DoubleSide, depthWrite: false });
const tarpEdgeMat = new THREE.LineBasicMaterial({ color: TARP_EDGE });
{
  const z0 = BASE_H, T = 0.04, L2 = HOUSE_LEN / 2, O2 = HOUSE_OPEN / 2;
  // cross-section (x, z): full-height upwind wall, sloped kite side
  const xs = [[-HOUSE_WID / 2, 0], [HOUSE_WID / 2, 0], [HOUSE_WID / 2, HOUSE_WALL_H], [HOUSE_WID / 2 - HOUSE_CHAMF, HOUSE_H], [-HOUSE_WID / 2, HOUSE_H]];
  const P = (c, y) => new THREE.Vector3(c[0], y, z0 + c[1]);
  const edge = (a, b) => groundStation.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([a, b]), tarpEdgeMat));
  const strip = (a, b, y0, y1) => {                          // tarp panel between two corners
    const w = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, y1 - y0, T), tarpMat);
    m.position.set((a[0] + b[0]) / 2, (y0 + y1) / 2, z0 + (a[1] + b[1]) / 2);
    m.rotation.y = -Math.atan2(b[1] - a[1], b[0] - a[0]);
    groundStation.add(m);
  };
  const endShape = new THREE.Shape(xs.map(([x, z]) => new THREE.Vector2(x, z)));
  for (const y of [-L2, L2]) {                               // end panels
    const e = new THREE.Mesh(new THREE.ShapeGeometry(endShape), tarpMat);
    e.rotation.x = Math.PI / 2; e.position.set(0, y, z0); groundStation.add(e);
    xs.forEach((c, i) => edge(P(c, y), P(xs[(i + 1) % xs.length], y)));
  }
  strip(xs[4], xs[0], -L2, L2);                              // upwind wall
  strip(xs[3], xs[4], -L2, L2);                              // roof
  for (const [y0, y1] of [[-L2, -O2], [O2, L2]]) { strip(xs[1], xs[2], y0, y1); strip(xs[2], xs[3], y0, y1); }   // kite side, beside the window
  for (const i of [0, 2, 3, 4]) edge(P(xs[i], -L2), P(xs[i], L2));
  for (const y of [-O2, O2]) { edge(P(xs[1], y), P(xs[2], y)); edge(P(xs[2], y), P(xs[3], y)); }
}
const DRUM_Z = BASE_H + 1.0, DRUM_X = 0.1;                 // drum axis height and offset toward the kite [m]
const drum = new THREE.Mesh(new THREE.CylinderGeometry(DRUM_R, DRUM_R, DRUM_LEN, 32), new THREE.MeshLambertMaterial({ color: 0xc8ccd0 }));
drum.position.set(DRUM_X, 0, DRUM_Z); groundStation.add(drum);   // axis along y (crosswind)
// wound tether: one layer, turns side by side from the -y flange.
// width = turns * d, with turns = L_drum / (2 pi r_turn)
const TETHER_RESERVE = 25;   // [m] always left on the drum (visual only)
const BAND_T = 0.02;         // [m] drawn thickness (thicker than d so it shows)
// texture of one turn (dark edges, light middle), repeated once per turn
const turnTex = (() => {
  const c = document.createElement("canvas"); c.width = 4; c.height = 16;
  const g = c.getContext("2d"), grad = g.createLinearGradient(0, 0, 0, 16);
  grad.addColorStop(0, "#1a1d20"); grad.addColorStop(0.5, "#4c535b"); grad.addColorStop(1, "#1a1d20");   // shades of TETHER_COLOR
  g.fillStyle = grad; g.fillRect(0, 0, 4, 16);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = renderer.capabilities.getMaxAnisotropy();
  return t;
})();
const wound = new THREE.Mesh(new THREE.CylinderGeometry(1, 1, 1, 48, 1, true), new THREE.MeshLambertMaterial({ map: turnTex }));
wound.scale.set(DRUM_R + BAND_T, 0.001, DRUM_R + BAND_T); drum.add(wound);
// spin marks on each flange (one orange), children of the drum so they turn with it
for (const side of [-1, 1]) {
  for (let i = 0; i < 4; i++) {
    const angle = i * Math.PI / 2, r = DRUM_R - 0.01;   // bar centre radius
    const m = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.01, 0.06), new THREE.MeshLambertMaterial({ color: i === 0 ? 0xff6a1a : 0xf0f0f0 }));
    m.position.set(r * Math.cos(angle), side * (DRUM_LEN / 2 + 0.03), r * Math.sin(angle)); m.rotation.y = -angle; drum.add(m);
  }
}
function woundBand(L) {
  const d = DATA.tether.diameter, rTurn = DRUM_R + d / 2;          // tether centre-line radius
  const onDrum = Math.max(DATA.tether.length_max + TETHER_RESERVE - L, 0);
  const width = Math.min(onDrum / (2 * Math.PI * rTurn) * d, DRUM_LEN);   // clamped to the drum length
  return { rTurn, width, edgeY: -DRUM_LEN / 2 + width };           // edgeY: band edge, drum-local
}
function updateDrum(o, dt) {
  const b = woundBand(o.L);
  wound.visible = b.width > 0.005;
  wound.scale.y = Math.max(b.width, 0.001); wound.position.y = -DRUM_LEN / 2 + b.width / 2;
  turnTex.repeat.set(1, b.width / DATA.tether.diameter);   // one texture repeat per turn
  runner.position.y = b.edgeY;
  const dp = drumPiece.geometry.attributes.position;
  dp.setXYZ(0, DRUM_X, b.edgeY, DRUM_Z - b.rTurn);                 // off the drum's underside
  dp.setXYZ(1, SHEAVE_X, b.edgeY, SHEAVE_Z - SHEAVE_R);            // under the sheave
  dp.setXYZ(2, SHEAVE_X + SHEAVE_R, b.edgeY, SHEAVE_Z);            // round its far side
  dp.setXYZ(3, GUIDE_X, b.edgeY, GUIDE_Z);                         // through the guide rollers
  drumPiece.geometry.attributes.position.needsUpdate = true;
  drum.rotation.y -= o.vWinch / b.rTurn * dt;   // rim speed = tether speed; the tether leaves from the bottom
}

// level-wind runner: carriage on a beam, sheave under the drum, two guide rollers; follows the band edge.
// Tether: drum -> under the sheave -> guide rollers -> kite. Drawn only: the physics anchor stays at the origin.
const RUNNER_X = DRUM_X + DRUM_R + 0.18, RAIL_Z = BASE_H + 0.32;  // [m] beam
const SHEAVE_R = 0.2, SHEAVE_X = RUNNER_X, SHEAVE_Z = DRUM_Z - DRUM_R + 0.02;   // [m] sheave
const GUIDE_X = RUNNER_X + 0.24, GUIDE_Z = SHEAVE_Z + 0.2;       // [m] guide rollers
const runner = new THREE.Group(); groundStation.add(runner);
{
  const blue = new THREE.MeshLambertMaterial({ color: 0x2f5fd0 }), dark = new THREE.MeshLambertMaterial({ color: 0x1b3c8c });
  const black = new THREE.MeshLambertMaterial({ color: 0x151515 }), rubber = new THREE.MeshLambertMaterial({ color: 0x2a2a2a });
  const steel = new THREE.MeshLambertMaterial({ color: 0xb8bec4 }), white = new THREE.MeshLambertMaterial({ color: 0xeeeeee });
  const add = (parent, geo, mat, x, y, z) => { const m = new THREE.Mesh(geo, mat); m.position.set(x, y, z); parent.add(m); return m; };
  const bar = (parent, x0, z0, x1, z1, w, t, mat) => {             // plate between two x-z points
    const m = add(parent, new THREE.BoxGeometry(Math.hypot(x1 - x0, z1 - z0), t, w), mat, (x0 + x1) / 2, 0, (z0 + z1) / 2);
    m.rotation.y = -Math.atan2(z1 - z0, x1 - x0); return m;
  };
  // beam with end brackets
  add(groundStation, new THREE.BoxGeometry(0.14, DRUM_LEN + 0.3, 0.14), blue, RUNNER_X, 0, RAIL_Z);
  for (const s of [-1, 1]) add(groundStation, new THREE.BoxGeometry(0.2, 0.06, RAIL_Z - BASE_H + 0.07), dark, RUNNER_X, s * (DRUM_LEN / 2 + 0.12), (RAIL_Z + BASE_H) / 2 + 0.035);
  // carriage with slide pads
  add(runner, new THREE.BoxGeometry(0.24, 0.3, 0.22), blue, 0, 0, RAIL_Z);
  for (const s of [-1, 1]) add(runner, new THREE.BoxGeometry(0.25, 0.04, 0.23), dark, 0, s * 0.15, RAIL_Z);
  // forked arm up to the sheave axle
  const sx = SHEAVE_X - RUNNER_X;
  for (const s of [-1, 1]) {
    const plate = bar(runner, 0, RAIL_Z + 0.08, sx, SHEAVE_Z, 0.07, 0.015, blue); plate.position.y = s * 0.05;
  }
  // sheave with rim, hub and guard
  add(runner, new THREE.CylinderGeometry(SHEAVE_R, SHEAVE_R, 0.06, 32), black, sx, 0, SHEAVE_Z);
  const rim = add(runner, new THREE.TorusGeometry(SHEAVE_R - 0.01, 0.018, 8, 32), rubber, sx, 0, SHEAVE_Z); rim.rotation.x = Math.PI / 2;
  add(runner, new THREE.CylinderGeometry(0.045, 0.045, 0.14, 16), steel, sx, 0, SHEAVE_Z);
  const guard = add(runner, new THREE.CylinderGeometry(SHEAVE_R + 0.02, SHEAVE_R + 0.02, 0.012, 24, 1, false, 0, Math.PI / 2), blue, sx, -0.045, SHEAVE_Z);
  guard.rotation.y = Math.PI / 4;
  // bracket with guide rollers and sensor box
  const gx = GUIDE_X - RUNNER_X;
  for (const s of [-1, 1]) { const p = bar(runner, sx, SHEAVE_Z, gx, GUIDE_Z, 0.04, 0.012, blue); p.position.y = s * 0.05; }
  for (const dz of [-0.033, 0.033]) add(runner, new THREE.CylinderGeometry(0.028, 0.028, 0.085, 16), rubber, gx, 0, GUIDE_Z + dz);
  add(runner, new THREE.BoxGeometry(0.06, 0.07, 0.05), white, gx - 0.08, 0.08, GUIDE_Z + 0.05);   // sensor box
  const enc = add(runner, new THREE.CylinderGeometry(0.035, 0.035, 0.12, 12), steel, sx, -0.11, SHEAVE_Z);   // encoder on the axle
  runner.position.x = RUNNER_X;
}
const drumPiece = new THREE.Line(new THREE.BufferGeometry().setFromPoints([0, 1, 2, 3].map(() => new THREE.Vector3())), new THREE.LineBasicMaterial({ color: TETHER_COLOR }));
drumPiece.frustumCulled = false; groundStation.add(drumPiece);
// guide-roller point in world coordinates: where the drawn tether starts
function tetherExit(L) {
  const v = groundStation.localToWorld(new THREE.Vector3(GUIDE_X, woundBand(L).edgeY, GUIDE_Z));
  return [v.x, v.y, v.z];
}

// drive train: per drum end a flange, bearing pedestal, gearbox and motor
{
  const blue = new THREE.MeshLambertMaterial({ color: 0x2f5fd0 }), dark = new THREE.MeshLambertMaterial({ color: 0x1b3c8c });
  const box = (sx, sy, sz, x, y, z, mat) => { const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat); m.position.set(x, y, z); groundStation.add(m); return m; };
  const cyl = (r, len, x, y, z, mat) => { const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, len, 24), mat); m.position.set(x, y, z); groundStation.add(m); return m; };
  const MOTOR_R = 0.28, MOTOR_LEN = 0.7, MOTOR_Z = BASE_H + 0.75, GAP = 0.65;   // motor [m]; GAP: flange to motor
  const yOut = DRUM_LEN / 2 + GAP + MOTOR_LEN;            // drum centre to the outer end of a motor
  box(0.9, 2 * yOut, 0.25, DRUM_X - 0.1, 0, BASE_H + 0.125, dark);                // subframe under the drive train
  for (const s of [-1, 1]) {
    const yEnd = s * DRUM_LEN / 2, yMotor = yEnd + s * (GAP + MOTOR_LEN / 2);
    cyl(DRUM_R + 0.12, 0.05, DRUM_X, yEnd, DRUM_Z, blue);                         // flange
    box(0.5, 0.2, DRUM_Z - BASE_H - 0.25, DRUM_X, yEnd + s * 0.15, (DRUM_Z + BASE_H + 0.25) / 2, blue);   // bearing pedestal
    box(0.5, 0.4, 0.6, DRUM_X, yEnd + s * 0.45, DRUM_Z - 0.1, blue);              // gearbox
    cyl(MOTOR_R, MOTOR_LEN, DRUM_X - 0.1, yMotor, MOTOR_Z, blue);                 // motor
    box(0.6, MOTOR_LEN * 0.8, MOTOR_Z - MOTOR_R - BASE_H - 0.25, DRUM_X - 0.1, yMotor, (MOTOR_Z - MOTOR_R + BASE_H + 0.25) / 2, dark);   // motor stand
  }
}

// windsock ahead-left of the pilot, in the default view: points downwind (+x).
// Like a real one it inflates stripe by stripe, after the aviation standard:
// five stripes (orange at both ends), stripe n full at 3n kt, straight out at
// 15 kt, so the number of stripes up reads the wind. The sock sees the profile's
// wind at its height (the V3's wind is set at 6 m, so there it is the set wind).
// Built like a real one: a rigid hoop at the mouth, hung from a swivel at the
// pole top by four strings, and a fabric tube behind it (one mesh, bent along a
// smooth curve each frame, so it never kinks; limp fabric flattens and wrinkles).
const SOCK_POLE = 6, SOCK_LEN = 2.4, SOCK_BANDS = 5;        // [m] pole height, fabric length; stripes
const SOCK_R = 0.42, SOCK_R_TIP = 0.14, POLE_R = 0.06;      // [m] hoop (mouth), tip, pole radius
const SOCK_LINE = 0.55;                                     // [m] swivel to the hoop's centre (the strings' reach)
const KNOT = 0.5144;                                        // [m/s]
const SOCK_U0 = 0, SOCK_FULL_WIND = 15 * KNOT;              // [m/s] the first stripe starts to lift; all up (15 kt = 7.7 m/s)
const SOCK_HANG = 1.45, SOCK_UP = 0.04;                     // [rad] below level: limp fabric, lifted fabric
const SOCK_EASE = 0.5;                                      // [s] time constant: the bands ease to a new wind
// limp, the hoop hangs until its rim rests on the pole: SOCK_LINE cos p - SOCK_R sin p = POLE_R
const SOCK_HOOP_HANG = (() => { let lo = 0, hi = Math.PI / 2;
  for (let i = 0; i < 40; i++) { const p = (lo + hi) / 2; if (SOCK_LINE * Math.cos(p) - SOCK_R * Math.sin(p) > POLE_R + 0.005) lo = p; else hi = p; }
  return lo; })();
const sockPole = new THREE.Mesh(new THREE.CylinderGeometry(POLE_R, 0.08, SOCK_POLE, 8), new THREE.MeshLambertMaterial({ color: 0xb8bec4 }));
sockPole.rotation.x = Math.PI / 2; sockPole.position.set(3, 6, SOCK_POLE / 2); scene.add(sockPole);
const windsock = new THREE.Group();                         // the swivel at the pole top; world-aligned axes
windsock.position.set(3, 6, SOCK_POLE); scene.add(windsock);
const sockSwivel = new THREE.Mesh(new THREE.CylinderGeometry(0.075, 0.075, 0.12, 12), new THREE.MeshLambertMaterial({ color: 0x8a9098 }));
sockSwivel.rotation.x = Math.PI / 2; windsock.add(sockSwivel);
const sockHoop = new THREE.Mesh(new THREE.TorusGeometry(SOCK_R, 0.018, 8, 32), new THREE.MeshLambertMaterial({ color: 0xc8ccd0 }));
windsock.add(sockHoop);
const sockStrings = new THREE.LineSegments(new THREE.BufferGeometry().setAttribute("position", new THREE.BufferAttribute(new Float32Array(8 * 3), 3)),
  new THREE.LineBasicMaterial({ color: 0x30363c }));
sockStrings.frustumCulled = false; windsock.add(sockStrings);
// the fabric: SOCK_RINGS rings of SOCK_SEG + 1 vertices (the seam doubled for the stripes' texture)
const SOCK_RINGS = 25, SOCK_SEG = 16;
const sockTex = (() => {                                    // the stripes along the tube, orange first
  const c = document.createElement("canvas"); c.width = 2; c.height = 8 * SOCK_BANDS;
  const g = c.getContext("2d");
  for (let i = 0; i < SOCK_BANDS; i++) { g.fillStyle = i % 2 ? "#f4f4f4" : "#ff6a1a"; g.fillRect(0, 8 * i, 2, 8); }
  const t = new THREE.CanvasTexture(c); t.magFilter = THREE.NearestFilter;
  t.colorSpace = THREE.SRGBColorSpace;                      // canvas colours are sRGB, like the material colours elsewhere
  return t;
})();
const sockGeom = new THREE.BufferGeometry();
{
  const nv = SOCK_RINGS * (SOCK_SEG + 1), uv = new Float32Array(nv * 2), idx = [];
  for (let k = 0; k < SOCK_RINGS; k++) for (let j = 0; j <= SOCK_SEG; j++) {
    const v = k * (SOCK_SEG + 1) + j; uv[2 * v] = j / SOCK_SEG; uv[2 * v + 1] = 1 - k / (SOCK_RINGS - 1);
    if (k < SOCK_RINGS - 1 && j < SOCK_SEG) { const n = v + SOCK_SEG + 1; idx.push(v, n, v + 1, v + 1, n, n + 1); }
  }
  sockGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(nv * 3), 3));
  sockGeom.setAttribute("normal", new THREE.BufferAttribute(new Float32Array(nv * 3), 3));
  sockGeom.setAttribute("uv", new THREE.BufferAttribute(uv, 2));
  sockGeom.setIndex(idx);
}
const sockFabric = new THREE.Mesh(sockGeom, new THREE.MeshLambertMaterial({ map: sockTex, side: THREE.DoubleSide }));
sockFabric.frustumCulled = false; windsock.add(sockFabric);
const sockLift = new Array(SOCK_BANDS).fill(0);             // per band: 0 limp .. 1 lifted (eased)
let sockTime = 0;                                           // [s] the flutter's clock
// The wind the sock sees [m/s]: the profile's at its height. The one place to
// add gusts and turbulence (#15, #16) later; the sock then follows them by itself.
function sockWind() { return globalThis.KitePhysics.windSpeed(sim.cmd.windRef, SOCK_POLE); }
// the direction at pitch p (below level) and yaw y (to the side), and the two
// axes across it: side (stays near the world's y) and n (up when level, downwind when hanging)
function sockFrame(p, y) {
  const t = new THREE.Vector3(Math.cos(p) * Math.cos(y), Math.cos(p) * Math.sin(y), -Math.sin(p));
  const side = new THREE.Vector3(0, 1, 0).addScaledVector(t, -t.y).normalize();
  return { t, side, n: new THREE.Vector3().crossVectors(t, side) };
}
function updateWindsock(dt) {
  const u = sockWind(), step = (SOCK_FULL_WIND - SOCK_U0) / SOCK_BANDS;
  const k = 1 - Math.exp(-dt / SOCK_EASE);                  // the share of the way to the target this frame
  sockTime += dt;
  // flutter: faster and larger with the wind, a wave running down the sock (each
  // band a little behind the one before), larger at the tail, none on a limp band
  const w = 2 * Math.PI * (0.6 + 0.25 * u), amp = 0.03 + 0.05 * Math.min(u / 12, 1);
  // control points along the fabric (arc length s): the hoop at 0, the band centres
  const cs = [0], cp = [], cy = [], cl = [1];
  for (let i = 0; i < SOCK_BANDS; i++) {
    const x = THREE.MathUtils.clamp((u - SOCK_U0 - i * step) / step, 0, 1);
    sockLift[i] += (x * x * (3 - 2 * x) - sockLift[i]) * k;   // smoothstep: eases in and out of the band's step
    const lift = sockLift[i], a = amp * lift * (0.4 + 0.6 * i / (SOCK_BANDS - 1));
    cs.push((i + 0.5) * SOCK_LEN / SOCK_BANDS); cl.push(lift);
    cp[i + 1] = SOCK_HANG + (SOCK_UP - SOCK_HANG) * lift + a * Math.sin(w * sockTime - 0.9 * i);
    cy[i + 1] = 0.8 * a * Math.sin(1.3 * w * sockTime - 0.9 * i + 1.7);
  }
  // the hoop: the first band's lift and flutter, but limp only down to where its rim meets the pole
  const a0 = amp * sockLift[0] * 0.3;
  cp[0] = SOCK_HOOP_HANG + (SOCK_UP - SOCK_HOOP_HANG) * sockLift[0] + a0 * Math.sin(w * sockTime + 0.9);
  cy[0] = 0.8 * a0 * Math.sin(1.3 * w * sockTime + 2.6);
  const at = (arr, s) => { let i = 0; while (i < cs.length - 2 && s > cs[i + 1]) i++;
    const f = THREE.MathUtils.clamp((s - cs[i]) / (cs[i + 1] - cs[i]), 0, 1); return arr[i] + (arr[i + 1] - arr[i]) * f; };
  const h = sockFrame(cp[0], cy[0]), c = h.t.clone().multiplyScalar(SOCK_LINE);   // the hoop's centre
  sockHoop.position.copy(c); sockHoop.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), h.t);
  const sp = sockStrings.geometry.attributes.position;
  for (let q = 0; q < 4; q++) {                             // four strings: the swivel to the hoop's rim
    const th = Math.PI / 4 + q * Math.PI / 2;
    const r = c.clone().addScaledVector(h.side, SOCK_R * Math.cos(th)).addScaledVector(h.n, SOCK_R * Math.sin(th));
    sp.setXYZ(2 * q, 0, 0, 0); sp.setXYZ(2 * q + 1, r.x, r.y, r.z);
  }
  sp.needsUpdate = true;
  // the fabric: rings along the curve from the hoop; round where full, a flat
  // wrinkled sleeve where limp (it stays open right behind the hoop)
  const pos = sockGeom.attributes.position, nor = sockGeom.attributes.normal, ds = SOCK_LEN / (SOCK_RINGS - 1);
  const p = c.clone();
  for (let kk = 0; kk < SOCK_RINGS; kk++) {
    const s = kk * ds;
    if (kk > 0) { const m = sockFrame(at(cp, s - ds / 2), at(cy, s - ds / 2)); p.addScaledVector(m.t, ds); }
    const fr = sockFrame(at(cp, s), at(cy, s));
    const full = Math.max(at(cl, s), 1 - s / 0.3), r = SOCK_R + (SOCK_R_TIP - SOCK_R) * s / SOCK_LEN;
    const ra = r * (1 + 0.35 * (1 - full)), rb = r * (0.15 + 0.85 * full);   // across: wider and flatter when limp
    for (let j = 0; j <= SOCK_SEG; j++) {
      const th = 2 * Math.PI * j / SOCK_SEG, wr = 1 + 0.12 * (1 - full) * Math.sin(5 * th + 9 * s);   // wrinkles
      const ca = Math.cos(th), sa = Math.sin(th), v = kk * (SOCK_SEG + 1) + j;
      pos.setXYZ(v, p.x + wr * (ra * ca * fr.side.x + rb * sa * fr.n.x), p.y + wr * (ra * ca * fr.side.y + rb * sa * fr.n.y), p.z + wr * (ra * ca * fr.side.z + rb * sa * fr.n.z));
      const nn = fr.side.clone().multiplyScalar(rb * ca).addScaledVector(fr.n, ra * sa).normalize();   // the ellipse's normal
      nor.setXYZ(v, nn.x, nn.y, nn.z);
    }
  }
  pos.needsUpdate = true; nor.needsUpdate = true;
}

// wind window guide on the tether-length sphere: elevation / azimuth lines,
// the downwind meridian (az 0) and the window edge (az +-90) highlighted, labels
const DEG = Math.PI / 180;
const sphereDir = (el, az) => new THREE.Vector3(Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el));
function guideLines(pairs, color, opacity) {
  const pts = [];
  for (const [a, b] of pairs) pts.push(a, b);
  const l = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(pts),
    new THREE.LineBasicMaterial({ color, transparent: true, opacity, depthWrite: false }));
  scene.add(l); return l;
}
const windowGuide = (() => {
  const thin = [], main = [], edge = [];
  for (let el = 15; el <= 75; el += 15) for (let az = -90; az < 90; az += 3)
    thin.push([sphereDir(el * DEG, az * DEG), sphereDir(el * DEG, (az + 3) * DEG)]);
  for (let az = -75; az <= 75; az += 15) for (let el = 0; el < 90; el += 3)
    (az === 0 ? main : thin).push([sphereDir(el * DEG, az * DEG), sphereDir((el + 3) * DEG, az * DEG)]);
  for (const az of [-90, 90]) for (let el = 0; el < 90; el += 3)
    edge.push([sphereDir(el * DEG, az * DEG), sphereDir((el + 3) * DEG, az * DEG)]);
  for (let az = -90; az < 90; az += 3) edge.push([sphereDir(0, az * DEG), sphereDir(0, (az + 3) * DEG)]);
  return [guideLines(thin, 0xffffff, 0.35), guideLines(main, 0xfff27a, 0.8), guideLines(edge, 0xff8a5c, 0.7)];
})();

function makeLabel(text, color = "#ffffff") {
  const c = document.createElement("canvas"); c.width = 256; c.height = 64;
  const g = c.getContext("2d");
  g.font = "bold 34px system-ui, sans-serif"; g.textAlign = "center"; g.textBaseline = "middle";
  g.lineWidth = 6; g.strokeStyle = "rgba(0,0,0,0.6)"; g.strokeText(text, 128, 32);
  g.fillStyle = color; g.fillText(text, 128, 32);
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(c), transparent: true, depthWrite: false, sizeAttenuation: false }));
  scene.add(s); return s;
}
const labels = [];
for (let el = 15; el <= 75; el += 15) labels.push({ dir: sphereDir(el * DEG, 0), s: makeLabel(`el ${el}°`, "#fff27a"), size: 0.07 });
for (let az = -75; az <= 75; az += 15) if (az !== 0)
  labels.push({ dir: sphereDir(4 * DEG, az * DEG), s: makeLabel(`az ${az}°`), size: 0.07 });
labels.push({ dir: sphereDir(4 * DEG, 0), s: makeLabel("az 0° downwind", "#fff27a"), size: 0.1 });
labels.push({ dir: sphereDir(20 * DEG, 90 * DEG), s: makeLabel("window edge", "#ff8a5c"), size: 0.09 });
labels.push({ dir: sphereDir(20 * DEG, -90 * DEG), s: makeLabel("window edge", "#ff8a5c"), size: 0.09 });
function updateGuide(L) {
  for (const l of windowGuide) l.scale.setScalar(L);
  for (const { dir, s, size } of labels) { s.position.copy(dir).multiplyScalar(L * 1.02); s.scale.set(size * 0.6 * 4, size * 0.6, 1); }
}

// wind streaks: short lines all through the wind window, carried downwind at
// the local wind speed; one leaving the volume downwind re-enters upwind, so the
// air is seen moving everywhere and never with the kite
const STREAK_N = 1500;
const STREAK_LO = [-80, -450, 2], STREAK_SIZE = [600, 900, 450];   // [m] the volume: x downwind, y across, z up
const streakGeom = new THREE.BufferGeometry();
streakGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(6 * STREAK_N), 3));
const streakPos = Array.from({ length: STREAK_N }, () => [0, 1, 2].map((c) => STREAK_LO[c] + Math.random() * STREAK_SIZE[c]));
const streaks = new THREE.LineSegments(streakGeom, new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.3, depthWrite: false }));
streaks.frustumCulled = false; scene.add(streaks);
function updateStreaks(dt) {
  const a = streakGeom.attributes.position.array;
  for (let i = 0; i < STREAK_N; i++) {
    const p = streakPos[i];
    const u = globalThis.KitePhysics.windSpeed(sim.cmd.windRef, p[2]);
    p[0] = STREAK_LO[0] + ((p[0] + u * dt - STREAK_LO[0]) % STREAK_SIZE[0] + STREAK_SIZE[0]) % STREAK_SIZE[0];
    const len = Math.min(0.6 * u, 8);
    a.set([p[0], p[1], p[2], p[0] + len, p[1], p[2]], 6 * i);
  }
  streakGeom.attributes.position.needsUpdate = true;
}

// tether (polyline, sags when slack)
// After a break: two pieces, the drum's and the one the kite carries off.
const TETHER_N = 120;   // smooth curve through the physics nodes
const tetherMat = new THREE.LineBasicMaterial({ color: TETHER_COLOR });
function makeTetherLine() {
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * TETHER_N), 3));
  const line = new THREE.Line(g, tetherMat);
  line.frustumCulled = false;   // its points move every frame; never cull it
  scene.add(line);
  return line;
}
const tether = makeTetherLine(), tetherTop = makeTetherLine();
function drawTether(line, nodes, start) {   // start: optional point to draw from instead of nodes[0]
  line.visible = nodes.length >= 2;
  if (!line.visible) return;
  const tp = line.geometry.attributes.position.array;
  const pts = new THREE.CatmullRomCurve3(nodes.map((n) => V(n))).getSpacedPoints(TETHER_N - 1);
  // moving the start: shift each point by (start - first point), fading linearly to zero at the kite,
  // so a straight tether stays straight and the kite end stays put
  const shift = start ? V(start).sub(pts[0]) : null;
  pts.forEach((q, i) => {
    if (shift) q.addScaledVector(shift, 1 - i / (pts.length - 1));   // the points are evenly spaced along the curve
    tp.set([q.x, q.y, q.z], 3 * i);
  });
  line.geometry.attributes.position.needsUpdate = true;
}

// trail
const TRAIL_N = 2400;
const trailGeom = new THREE.BufferGeometry();
trailGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * TRAIL_N), 3));
const trail = new THREE.Line(trailGeom, new THREE.LineBasicMaterial({ color: 0xffee88, transparent: true, opacity: 0.7 }));
scene.add(trail);
let trailCount = 0;

// ---------------- ghost: AWETrim's optimal cycle at the nearest optimised wind ----------------
// The path (reel-out green, reel-in blue) and a ghost KCU that flies it in
// real time, restarted at each of the player's reel-out starts. G toggles.
const GHOSTS = DATA.optimum?.ghost || [];
let ghostOn = GHOSTS.length > 0, ghostIdx = -1, ghostT0 = 0, ghostPhase = null;
const ghostGeom = new THREE.BufferGeometry();
const ghostPath = new THREE.LineSegments(ghostGeom, new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.55, depthWrite: false }));
ghostPath.frustumCulled = false;
scene.add(ghostPath);
const ghostKite = new THREE.Mesh(new THREE.SphereGeometry(2.2, 16, 12),
  new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.6, depthWrite: false }));
scene.add(ghostKite);
function ghostWindIndex(w) {
  let best = -1, dBest = Infinity;
  DATA.optimum.wind.forEach((ww, k) => { if (Math.abs(ww - w) < dBest) { dBest = Math.abs(ww - w); best = k; } });
  return best;
}
function buildGhostPath(k) {
  const g = GHOSTS[k], n = g.out.length, pos = [], col = [];
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n, c = g.out[i] ? [0.36, 0.81, 0.5] : [0.35, 0.63, 1];
    pos.push(...g.xyz.slice(3 * i, 3 * i + 3), ...g.xyz.slice(3 * j, 3 * j + 3)); col.push(...c, ...c);
  }
  ghostGeom.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  ghostGeom.setAttribute("color", new THREE.Float32BufferAttribute(col, 3));
  ghostGeom.computeBoundingSphere();
}
function updateGhost(o) {
  const show = ghostOn && GHOSTS.length > 0 && !inMenu;
  ghostPath.visible = ghostKite.visible = show;
  if (!show) return;
  const k = ghostWindIndex(sim.cmd.windRef);
  if (k !== ghostIdx) { ghostIdx = k; buildGhostPath(k); }
  // restart the ghost when the player's reel-out starts
  const ph = o.launching ? null : o.phase;
  if (ph === "out" && ghostPhase !== "out") ghostT0 = o.t;
  ghostPhase = ph;
  const g = GHOSTS[k], n = g.out.length;
  const f = (((o.t - ghostT0) / g.dt) % n + n) % n, i = Math.floor(f), j = (i + 1) % n, a = f - i;
  ghostKite.position.set(...[0, 1, 2].map((c) => g.xyz[3 * i + c] * (1 - a) + g.xyz[3 * j + c] * a));
}
function ghostInfo() {
  if (!GHOSTS.length) return `ghost        — (${PLANE ? `no optimum known for the ${PLANE_TEXT.short}` : "no optimum table"})`;
  const k = ghostWindIndex(sim.cmd.windRef), g = GHOSTS[k];
  return `ghost        ${ghostOn ? "on" : "off"} (G): optimum at ${DATA.optimum.wind[k]} m/s, ${(DATA.optimum.power[k] / 1000).toFixed(2)} kW, cycle ${g.period.toFixed(0)} s`;
}

// the tether span shown: AWETrim's optimum (V3), the aircraft's reference cycle (no optimum known)
const SPAN = PLANE ? PLANE_TEXT.span : "recommended";
// ---------------- kite model (deformed shapes from the ROM identification sweep) ----------------
// DATA.shapes: the coupled VSM + wireframe states on a (u_p, u_s) grid, every
// node in the kite frame (KCU at the origin, z along the bridle resultant,
// x leading -> trailing edge). Interpolated bilinearly, ribs splined spanwise.
const SH = DATA.shapes;
const NR = SH.ribs.length, SUB = 4, NS = (NR - 1) * SUB + 1, NC = 12, RING = 10;
const NNODE = SH.nodes[0][0].length / 3;
const kite = new THREE.Group();
scene.add(kite);

const canopyGeom = new THREE.BufferGeometry();
canopyGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * NS * NC), 3));
{
  const idx = [];
  for (let i = 0; i < NS - 1; i++) for (let j = 0; j < NC - 1; j++) {
    const a = i * NC + j, b = a + 1, c = a + NC, d = c + 1;
    idx.push(a, c, b, b, c, d);
  }
  canopyGeom.setIndex(idx);
}
const canopy = new THREE.Mesh(canopyGeom, new THREE.MeshStandardMaterial({ color: 0xf6f6f2, side: THREE.DoubleSide, roughness: 0.75, metalness: 0 }));
kite.add(canopy);

const tubeGeom = new THREE.BufferGeometry();
tubeGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * NS * RING), 3));
{
  const idx = [];
  for (let i = 0; i < NS - 1; i++) for (let j = 0; j < RING; j++) {
    const j2 = (j + 1) % RING, a = i * RING + j, b = i * RING + j2, c = a + RING, d = b + RING;
    idx.push(a, c, b, b, c, d);
  }
  tubeGeom.setIndex(idx);
}
const tube = new THREE.Mesh(tubeGeom, new THREE.MeshStandardMaterial({ color: 0x161616, side: THREE.DoubleSide, roughness: 0.45 }));
kite.add(tube);

// struts at the ribs: inflated tubes under the canopy (its pressure side, seen
// from the ground), tapering from the leading edge to the trailing edge
const STRUT_RING = 6;
const strutGeom = new THREE.BufferGeometry();
strutGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * NR * NC * STRUT_RING), 3));
{
  const idx = [];
  for (let r = 0; r < NR; r++) for (let q = 0; q < NC - 1; q++) for (let j = 0; j < STRUT_RING; j++) {
    const j2 = (j + 1) % STRUT_RING, base = (r * NC + q) * STRUT_RING;
    const a = base + j, b = base + j2, c = a + STRUT_RING, d = b + STRUT_RING;
    idx.push(a, c, b, b, c, d);
  }
  strutGeom.setIndex(idx);
}
const strut = new THREE.Mesh(strutGeom, new THREE.MeshStandardMaterial({ color: 0x161616, side: THREE.DoubleSide, roughness: 0.45 }));
strut.frustumCulled = false; kite.add(strut);

// the bridle: the wireframe's lines and tapes, node to node
const bridleGeom = new THREE.BufferGeometry();
bridleGeom.setAttribute("position", new THREE.BufferAttribute(new Float32Array(3 * SH.lines.length * 2), 3));
{ const l = new THREE.LineSegments(bridleGeom, new THREE.LineBasicMaterial({ color: 0x333333, transparent: true, opacity: 0.6 })); l.frustumCulled = false; kite.add(l); }

const kcu = new THREE.Mesh(new THREE.CylinderGeometry(DATA.kcu.diameter / 2, DATA.kcu.diameter / 2, DATA.kcu.length, 16),
  new THREE.MeshStandardMaterial({ color: 0xe0b020 }));
kcu.rotation.x = Math.PI / 2;   // cylinder axis along local z (tether)
kite.add(kcu);

// ---------------- aircraft (body axes FRD: x forward, y starboard, z down) ----------------
// AP2: simple boxes, the surfaces on their hinges; MegAWES: its own mesh (below)
// Visual sizes: span, chord and areas from AP2_DATA, the rest a guess. Surfaces
// turn about their hinges: + = trailing edge down (elevator), the right aileron
// up / left down (+aileron), the rudder trailing edge to port (+rudder).
const plane = new THREE.Group();
const ap2Surf = {};
if (KITE === "ap2") {
  const A = PLANE, white = new THREE.MeshStandardMaterial({ color: 0xf2f2ee, roughness: 0.6 });
  const dark = new THREE.MeshStandardMaterial({ color: 0x30363c, roughness: 0.5 }), accent = new THREE.MeshStandardMaterial({ color: 0xff6a1a, roughness: 0.6 });
  const box = (sx, sy, sz, mat, x = 0, y = 0, z = 0, parent = plane) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat); m.position.set(x, y, z); parent.add(m); return m; };
  // a control surface: hinge at (x, y, z), chord cs behind it
  const surface = (sx, sy, sz, mat, x, y, z) => {
    const g = new THREE.Group(); g.position.set(x, y, z); plane.add(g);
    box(sx, sy, sz, mat, -sx / 2, 0, 0, g); return g; };
  const fus = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.07, 3.2, 16), dark);
  fus.rotation.z = Math.PI / 2; fus.position.set(-0.55, 0, 0); plane.add(fus);
  const nose = new THREE.Mesh(new THREE.SphereGeometry(0.11, 16, 10), dark); nose.position.set(1.05, 0, 0); plane.add(nose);
  const ca = 0.2 * A.c, cw = A.c - ca;                                  // aileron chord, wing box chord
  box(cw, A.b, 0.06, white, 0.15, 0, -0.08);                            // wing
  box(cw, 0.08, 0.07, accent, 0.15, A.b / 2, -0.08);                    // tips
  box(cw, 0.08, 0.07, accent, 0.15, -A.b / 2, -0.08);
  const hinge = 0.15 - cw / 2;
  box(ca, A.b * 0.5, 0.04, white, hinge - ca / 2, 0, -0.08);            // inboard trailing edge (flaps, fixed)
  ap2Surf.ar = surface(ca, A.b * 0.25, 0.04, accent, hinge, A.b * 0.375, -0.08);
  ap2Surf.al = surface(ca, A.b * 0.25, 0.04, accent, hinge, -A.b * 0.375, -0.08);
  box(0.25, 1.6, 0.04, white, -1.95, 0, 0);                             // horizontal tail
  ap2Surf.e = surface(0.15, 1.6, 0.03, accent, -2.075, 0, 0);
  box(0.3, 0.04, 0.55, white, -1.95, 0, -0.3);                          // fin (up: -z)
  ap2Surf.r = surface(0.15, 0.03, 0.55, accent, -2.1, 0, -0.3);
  scene.add(plane);
  kite.visible = false;
} else if (KITE === "megawes") {
  // MegAWES: its mesh (plane_image.mat, scaled to the span), about the CoM; the
  // surfaces are not separate parts of it
  const g = new THREE.BufferGeometry(), v = Float32Array.from(PLANE.mesh.v);
  for (let i = 0; i < v.length; i += 3) for (let k = 0; k < 3; k++) v[i + k] -= PLANE.cog[k];
  g.setAttribute("position", new THREE.BufferAttribute(v, 3)); g.setIndex(PLANE.mesh.f); g.computeVertexNormals();
  plane.add(new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: 0xf2f2ee, roughness: 0.6, side: THREE.DoubleSide, flatShading: true })));
  scene.add(plane);
  kite.visible = false;
}
function updatePlane(o) {
  if (!o.surf || !ap2Surf.ar) return;
  const [da, de, dr] = o.surf;
  ap2Surf.ar.rotation.y = -da; ap2Surf.al.rotation.y = da; ap2Surf.e.rotation.y = de; ap2Surf.r.rotation.z = dr;
}

const V = (a) => new THREE.Vector3(a[0], a[1], a[2]);
// the aileron as the aircraft gives it: in degrees, or normalised (MegAWES, +-1)
const fmtAil = (x) => PLANE && PLANE.surfaces.aileronUnit === "normalised" ? `${x >= 0 ? " " : ""}${x.toFixed(2)} ` : `${(x * 57.3).toFixed(1).padStart(5)}°`;
// bracket of x in a sorted grid: index i and weight f of g[i + 1], clamped to the grid
function bracket(g, x) {
  if (x <= g[0]) return [0, 0];
  if (x >= g[g.length - 1]) return [g.length - 2, 1];
  let i = 0; while (x > g[i + 1]) i++;
  return [i, (x - g[i]) / (g[i + 1] - g[i])];
}
const shapeNodes = new Float32Array(3 * NNODE);
const leCurve = new THREE.CatmullRomCurve3(Array.from({ length: NR }, () => new THREE.Vector3()), false, "centripetal");
const teCurve = new THREE.CatmullRomCurve3(Array.from({ length: NR }, () => new THREE.Vector3()), false, "centripetal");
let shapeKey = "";
function updateKiteShape(up, us) {
  const key = up.toFixed(3) + "/" + us.toFixed(3);
  if (key === shapeKey) return;
  shapeKey = key;
  const [i, fi] = bracket(SH.u_p, up), [j, fj] = bracket(SH.u_s, us);
  const a = SH.nodes[i][j], b = SH.nodes[i][j + 1], c = SH.nodes[i + 1][j], d = SH.nodes[i + 1][j + 1];
  const wa = (1 - fi) * (1 - fj), wb = (1 - fi) * fj, wc = fi * (1 - fj), wd = fi * fj;
  for (let k = 0; k < shapeNodes.length; k++) shapeNodes[k] = wa * a[k] + wb * b[k] + wc * c[k] + wd * d[k];
  const node = (n, out) => out.set(shapeNodes[3 * n], shapeNodes[3 * n + 1], shapeNodes[3 * n + 2]);
  SH.ribs.forEach(([le, te], r) => { node(le, leCurve.points[r]); node(te, teCurve.points[r]); });
  const LE = [], TE = [];
  for (let s = 0; s < NS; s++) { const t = s / (NS - 1); LE.push(leCurve.getPoint(t)); TE.push(teCurve.getPoint(t)); }

  const cp = canopyGeom.attributes.position.array, tp = tubeGeom.attributes.position.array, sp = strutGeom.attributes.position.array;
  const ring = new THREE.Vector3(), tmp = new THREE.Vector3(), chord = new THREE.Vector3(), span = new THREE.Vector3(), nrm = new THREE.Vector3(), bin = new THREE.Vector3();
  for (let s = 0; s < NS; s++) {
    chord.subVectors(TE[s], LE[s]);
    const c = chord.length(); chord.normalize();
    span.subVectors(LE[Math.min(s + 1, NS - 1)], LE[Math.max(s - 1, 0)]).normalize();
    nrm.crossVectors(chord, span).normalize();
    if (nrm.dot(LE[s]) < 0) nrm.negate();             // away from the KCU
    const rTube = 0.05 * c;
    // canopy: the wireframe carries no airfoil, so a fixed camber line (visual)
    for (let q = 0; q < NC; q++) {
      const t = q / (NC - 1);
      const camber = 0.09 * c * Math.sin(Math.PI * Math.pow(t, 0.75));
      tmp.copy(LE[s]).addScaledVector(chord, t * c + (q === 0 ? rTube : 0)).addScaledVector(nrm, camber + (q === 0 ? rTube : 0));
      cp.set([tmp.x, tmp.y, tmp.z], 3 * (s * NC + q));
      if (s % SUB === 0) {
        // strut ring around the chordwise line, under the canopy (towards the KCU)
        const rS = 0.6 * rTube * (1 - 0.7 * t);
        for (let k = 0; k < STRUT_RING; k++) {
          const ang = 2 * Math.PI * k / STRUT_RING;
          ring.copy(tmp).addScaledVector(nrm, -rS * (1 + Math.cos(ang))).addScaledVector(span, rS * Math.sin(ang));
          sp.set([ring.x, ring.y, ring.z], 3 * (((s / SUB) * NC + q) * STRUT_RING + k));
        }
      }
    }
    // leading-edge tube ring
    bin.crossVectors(nrm, span).normalize();
    for (let q = 0; q < RING; q++) {
      const ang = 2 * Math.PI * q / RING;
      tmp.copy(LE[s]).addScaledVector(chord, rTube).addScaledVector(nrm, rTube)
        .addScaledVector(nrm, rTube * Math.cos(ang)).addScaledVector(bin, rTube * Math.sin(ang));
      tp.set([tmp.x, tmp.y, tmp.z], 3 * (s * RING + q));
    }
  }
  const bp = bridleGeom.attributes.position.array;
  SH.lines.forEach(([n0, n1], k) => {
    bp.set(shapeNodes.subarray(3 * n0, 3 * n0 + 3), 6 * k);
    bp.set(shapeNodes.subarray(3 * n1, 3 * n1 + 3), 6 * k + 3);
  });
  for (const g of [canopyGeom, tubeGeom, strutGeom, bridleGeom]) g.attributes.position.needsUpdate = true;
  canopyGeom.computeVertexNormals(); tubeGeom.computeVertexNormals(); strutGeom.computeVertexNormals();
  canopyGeom.computeBoundingSphere(); tubeGeom.computeBoundingSphere();
}

// ---------------- simulation ----------------
// kite model: the rigid-body 6-DOF kite by default (needs KITE_DATA.coeffs6dof);
// ?model=rom flies AWETrim's reduced-order point-mass model instead
const MODEL = (() => {
  if (PLANE) return KITE;
  const m = new URLSearchParams(location.search).get("model");
  if (m === "rom") return "rom";
  if (!DATA.coeffs6dof) { console.warn("the kite data has no coeffs6dof: flying the ROM"); return "rom"; }
  return "6dof";
})();
// &rigid=NAME: a mass variant of the 6-DOF kite, the same aerodynamic tables with the
// rigid body of KITE_DATA.rigid_body_variants[NAME] (flown2019: the 2019 flights' 22 kg KCU;
// the default is system.yaml's 8.4 kg KCU, as the ROM, the optimum and the ghost)
(() => {
  const name = new URLSearchParams(location.search).get("rigid");
  if (!name || !DATA.coeffs6dof) return;
  const variant = (DATA.rigid_body_variants || {})[name];
  if (variant) DATA.coeffs6dof.rigid_body = variant;
  else console.warn(`&rigid=${name}: no such rigid_body_variants entry, flying the file's rigid body`);
})();
const sim = new KiteSim(DATA, { windRef: PLANE_TEXT ? PLANE_TEXT.windDefault : 8, launch: true, model: MODEL });
let paused = false, camMode = 1;                       // default: pilot wide
// game modes: the winch is automatic in both (force curve on the reel-out,
// tension on the reel-in, trip after a break); the player holds Space to reel
// in and releases it to reel out. "easy" = the depower is automatic too,
// "hard" = the depower is the player's (↑/↓).
let mode = "easy", inMenu = true;
const CAM_MODES = ["pilot", "pilot wide", "chase", "orbit"];
let firstFrame = true, orbitInit = false, zbCentre = [0, 0, 1];
// the camera's distances scale with the aircraft (MegAWES: ~5x the V3's span)
const VIEW = PLANE ? Math.max(1, PLANE.b / 8.3) : 1;
const orbitOffset = new THREE.Vector3(-20, -20, 6).multiplyScalar(VIEW);
// debug URL options: ?model=rom (reduced-order kite; 6dof is the default) &warm=SECONDS (pre-simulate) &cam=0..3 &off=x,y,z (orbit offset) &fov=DEG &us=STEERING
// &brk=SECONDS (tether break during the warm-up)
const params = new URLSearchParams(location.search);
if (params.has("cam")) { camMode = +params.get("cam"); orbit.enabled = CAM_MODES[camMode] === "orbit"; }
if (params.has("off")) orbitOffset.fromArray(params.get("off").split(",").map(Number));
if (params.has("fov")) { camera.fov = +params.get("fov"); camera.updateProjectionMatrix(); }
const holdSteer = params.has("us") ? +params.get("us") : null;
const keys = new Set();

window.addEventListener("keydown", (e) => {
  if (["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown", " ", "Tab"].includes(e.key)) e.preventDefault();
  keys.add(e.key.toLowerCase());
  if (inMenu) { if (e.key === "Enter") startGame(mode, menuWind, true); return; }
  const pump = sim.cmd.pump;
  switch (e.key.toLowerCase()) {
    case "w": scaleWinch(sim.phase, 1); break;         // more tension at a given reel speed (this phase)
    case "s": scaleWinch(sim.phase, -1); break;
    case "b": breakLine(!e.shiftKey); break;
    case "p": if (!run.over) paused = !paused; break;
    case "escape": showMenu(); break;
    case "+": case "=": changeWind(1, "+"); break;
    case "-": case "_": changeWind(-1, "−"); break;
    case "tab": if (infoLayer >= 3) setTab(SIDE_TABS[(SIDE_TABS.indexOf(sideTab) + (e.shiftKey ? SIDE_TABS.length - 1 : 1)) % SIDE_TABS.length]); break;
    case "r": relaunch(); break;
    case "c": setCam((camMode + 1) % CAM_MODES.length); break;
    case "k": sim.cmd.rateScale = sim.cmd.rateScale === 1 ? 3 : 1; break;
    case "v": pump.inMode = pump.inMode === "speed" ? "force" : "speed";
      keyNote("V", `Reel-in at constant ${pump.inMode === "speed" ? "speed" : "force"}`); break;
    case "f": plotOn = !plotOn; break;
    case "o": powerOn = !powerOn; break;              // (not E: the aircraft's rudder in Hard is Q/E)
    case "g": ghostOn = !ghostOn; keyNote("G", ghostOn ? "Ghost on" : "Ghost off"); break;
    case "i": insetView = insetView + 1 < insetViews.length ? insetView + 1 : -1;   // on -> off (with view 2: 1 -> 2 -> off)
      if (insetView < 0) insetBig = false; break;
    case "l": setLayer(infoLayer % 3 + 1); keyNote("L", `Info ${infoLayer} of 3`); break;
    case "1": case "2": case "3": setLayer(+e.key); keyNote(e.key, `Info ${infoLayer} of 3`); break;   // straight to a layer
    case "h": setHelpOpen(!helpOpen); break;
  }
});
window.addEventListener("keyup", (e) => keys.delete(e.key.toLowerCase()));
window.addEventListener("blur", () => keys.clear());   // no key stuck down (Space: reel-in) when the window loses focus
window.addEventListener("resize", layoutView);
// Fit the 3D view to the space it has: the renderer's size, and the camera's aspect
// to match (or the scene stretches); then its projection must be rebuilt from it.
function layoutView() {
  const l3 = infoLayer >= 3;
  document.body.classList.toggle("l3", l3);
  sideEl.style.display = l3 ? "" : "none";
  const W = viewW(), H = window.innerHeight;
  renderer.setSize(W, H);
  camera.aspect = W / H; camera.updateProjectionMatrix();
  insetShow.style.right = `${(l3 ? SIDE_W : 0) + INSET_M}px`;
}

// Training: break the tether. B: the weak link at the KCU; Shift+B: a rupture
// somewhere along the line (the kite carries the piece above it off).
// The ground station trips the drum by itself and the depower is yours (↑/↓).
function breakLine(atKcu) {
  if (run.over || paused || sim.crashed || sim.broken !== null) return;
  const N = globalThis.KitePhysics.N_SEG;
  const seg = atKcu ? N - 1 : 1 + Math.floor(Math.random() * (N - 2));
  const left = sim.L * (N - 1 - seg) / N;              // line the kite carries off
  sim.breakTether(seg);
  noteBreak(atKcu ? "Weak link released at the KCU" : "Tether ruptured", atKcu ? "" : `the kite carries ${left.toFixed(0)} m of line`);
}
// the break: what happened to the line, for the "tether broken" warning on the
// message line (which adds what to do)
function noteBreak(what, detail = "") {
  run.breakWhat = what; run.breakDetail = detail;
}
// paid out to the end, the tether runs off the drum and snaps there (physics.js reelTether)
let snapSeen = false;
function checkSnap(o) {
  if (o.broken === null) { snapSeen = false; return; }
  if (snapSeen || o.breakCause !== "max length") return;
  snapSeen = true;
  noteBreak("Tether ran off the drum and snapped", `at ${DATA.tether.length_max.toFixed(0)} m`);
}

function relaunch() {
  startSim(sim.cmd.windRef);
  trailCount = 0; paused = false;
  resetRun();
}

// ---------------- run: timer, score, overload strikes ----------------
// Score: the net energy of the completed, valid pumping cycles (physics.js
// updateCycle). A timed run ends at the clock, a crash, or the third overload
// (tension above the tether rating for OVERLOAD_STRIKE_TIME).
// A strike: tension above the rating for OVERLOAD_STRIKE_TIME (the drum
// yields, so only when it cannot yield fast enough), or the drum above its
// nominal top reel-out speed for OVERSPEED_STRIKE_TIME (the drive's margin is
// for gusts, not for flying on it).
// The drum's inertia (GS1, 300.7 kg at the tether) puts short spikes above
// the rating whenever the kite pulls the drum faster: an overload strike is
// tension above OVERLOAD_TRIP x the rating for OVERLOAD_STRIKE_TIME.
const STRIKES_MAX = 3, OVERLOAD_STRIKE_TIME = 0.3, OVERSPEED_STRIKE_TIME = 2;   // [-], [s], [s]
const OVERLOAD_TRIP = 1.1;                                                     // x the tether rating
// Easy is for learning the cycle: overloads only warn there (strikes in Hard).
let runLength = 300;                                   // [s]; 0 = free flight
// Information layers: 1 = the essentials, 2 = the whole HUD, 3 = also the
// details and both plots. L or the Info button cycles them; remembered.
const LAYER_KEY = "awesim-layer";
let infoLayer = 1;
try { const v = +localStorage.getItem(LAYER_KEY); if (v >= 1 && v <= 3) infoLayer = v; } catch (e) { /* storage off */ }
// "Info [L]  Help [H]", floating above the strip at the right; the buttons take
// no focus, or Space would press them
const infoBtn = document.getElementById("btn-info"), helpBtn = document.getElementById("btn-help");
for (const b of [infoBtn, helpBtn]) b.addEventListener("mousedown", (e) => e.preventDefault());
infoBtn.addEventListener("click", () => { setLayer(infoLayer % 3 + 1); keyNote("L", `Info ${infoLayer} of 3`); });
helpBtn.addEventListener("click", () => setHelpOpen(!helpOpen));
// Key feedback: a keycap and a word to the left of Info and Help for 1.5 s (not on the message line)
const keyNoteEl = document.getElementById("keynote");
let keyNoteTimer = null;
function keyNote(key, text) {
  keyNoteEl.innerHTML = `${keycap(key)}<span>${text}</span>`; keyNoteEl.style.opacity = 1;
  clearTimeout(keyNoteTimer); keyNoteTimer = setTimeout(() => { keyNoteEl.style.opacity = 0; }, 1500);
}
function setLayer(n) {
  infoLayer = n;
  try { localStorage.setItem(LAYER_KEY, String(n)); } catch (e) { /* storage off */ }
  layoutView();                                        // layer 3 opens the sidebar
}
let detailsOn = false;                                 // the old details panel: off; its content moves into the sidebar's tabs
const run = { over: false, reason: "", strikes: 0, overT: 0, inOverload: false, speedT: 0, inOverspeed: false, lastClosed: 0, refValid: 0, refOpen: 0, refT0: null, breakWhat: "", breakDetail: "" };
const details = document.getElementById("details"), results = document.getElementById("results");
details.style.display = detailsOn ? "" : "none";
// Messages for the message line (drawn by updateMessages, further down; here
// because a run's start already posts one).
const ICON_CAUTION = `<svg width="20" height="18" viewBox="0 0 20 18"><path d="M10 1.5 L19 17 H1 Z" fill="none" stroke="currentColor" stroke-width="2" stroke-linejoin="round"/><rect x="9" y="6.5" width="2" height="5.5" fill="currentColor"/><rect x="9" y="13.3" width="2" height="2" fill="currentColor"/></svg>`;
const ICON_WARNING = `<svg width="18" height="18" viewBox="0 0 18 18"><rect x="1" y="1" width="16" height="16" fill="none" stroke="currentColor" stroke-width="2"/><rect x="8" y="4" width="2" height="6.5" fill="currentColor"/><rect x="8" y="12.2" width="2" height="2" fill="currentColor"/></svg>`;
const keycap = (k) => `<span class="kc"><span>${k}</span></span>`;
const PRIO = { prompt: 1, result: 0, caution: 1, warning: 2 };
// a message: { kind, key (what it is, for the calm rules), html }
function msg(kind, key, head, sub = "") {
  const icon = kind === "caution" ? ICON_CAUTION : kind === "warning" ? ICON_WARNING : "";
  if (icon && sub) sub = sub[0].toUpperCase() + sub.slice(1);   // cautions and warnings: "Overload, 104 %  Depower or ..."
  return { kind, key, html: `${icon}<span>${head}</span>${sub ? `<span class="do">${sub}</span>` : ""}` };
}
// a result: a headline, then label-number-unit triples (no label: the number follows the headline)
function resultMsg(key, head, items) {
  return { kind: "result", key, html: `<span class="mi"><span>${head}</span>` +
    items.map(([lab, num, unit]) => `${lab ? `<span class="lab2">${lab}</span>` : ""}<b>${num}</b>${unit ? `<span class="u2">${unit}</span>` : ""}`).join("") + `</span>` };
}
// Timed messages (events): they count down only while on screen, so a result
// waits behind a prompt instead of being lost. One per side; a new one replaces it.
const events = { L: null, R: null }, shown = { L: null, R: null };
function postEvent(side, m, seconds) { events[side] = { ...m, left: seconds }; }
function hideResults() { results.style.display = "none"; }
function resetRun() {
  Object.assign(run, { over: false, reason: "", strikes: 0, overT: 0, inOverload: false, speedT: 0, inOverspeed: false, lastClosed: 0, refValid: 0, refOpen: 0, refT0: null, breakWhat: "", breakDetail: "" });
  hideResults();
  events.L = events.R = shown.L = shown.R = null;      // a new run starts with a clear message line
}
function updateRun(o, dtSim) {
  if (run.over || inMenu || !o.cycle) return;
  checkSnap(o);
  const Tmax = DATA.tether.force_max, scored = runLength > 0;
  // (in Easy the overload is only the warning on the message line)
  const strikesLeft = () => STRIKES_MAX - run.strikes;
  if (scored && mode === "hard" && o.T > OVERLOAD_TRIP * Tmax) {
    run.overT += dtSim;
    if (!run.inOverload && run.overT > OVERLOAD_STRIKE_TIME) {
      run.inOverload = true; run.strikes++;
      postEvent("R", msg("warning", "strike", `Overload strike, ${strikesLeft()} left`, `above ${(OVERLOAD_TRIP * Tmax / 1000).toFixed(1)} kN · depower or fly less crosswind`), 3);
    }
  } else if (o.T < 0.95 * Tmax) { run.overT = 0; run.inOverload = false; }
  if (scored && o.overspeed) {
    run.speedT += dtSim;
    if (!run.inOverspeed && run.speedT > OVERSPEED_STRIKE_TIME) {
      run.inOverspeed = true; run.strikes++;
      postEvent("R", msg("warning", "strike", `Overspeed strike, ${strikesLeft()} left`, "depower or fly less crosswind"), 3);
    }
  } else if (o.vWinch < DATA.winch.speed_max - 0.2) { run.speedT = 0; run.inOverspeed = false; }
  const cy = o.cycle;
  if (cy.closed > run.lastClosed) {
    run.lastClosed = cy.closed;
    const c = cy.last;
    // the rest (energy, time, stroke, reel-in cost) is in the details' "last cycle" line
    const Po = optPower();
    if (c.valid) run.refValid += run.refOpen;          // the optimum's reference counts with the cycle (or drops out)
    if (c.valid)
      postEvent("L", resultMsg("cycle", "Cycle complete", [
        ["Last cycle", (c.power / 1000).toFixed(1), "kW"],
        ["Best", (cy.bestPower / 1000).toFixed(1), "kW"],
        ...(Po ? [["Optimum", (100 * c.power / Po).toFixed(0), "%"]] : [])]), 5);
    else postEvent("R", msg("caution", "not-counted", "Cycle not counted", c.why), 5);
  }
  // the optimum's reference energy for the open cycle: it grows at the optimum's
  // own reel-out or reel-in power, by the cycle's phase (see optPhasePower)
  if (cy.open && cy.tStart !== run.refT0) { run.refOpen = 0; run.refT0 = cy.tStart; }   // a new cycle opened
  if (cy.open) run.refOpen += optPhasePower(cy.phase) * dtSim;
  if (run.strikes >= STRIKES_MAX) endRun("Three strikes: the ground station tripped");
  else if (o.crashed && o.landing) endRun(o.breakCause === "max length" ? "Kite down: the tether ran off the drum" : "Kite down after the tether break", landingText(o));
  else if (o.crashed) endRun("Crashed" + (o.collapseReason ? ` (${o.collapseReason})` : ""));
  else if (runLength > 0 && o.t >= runLength && o.broken === null) endRun("Time");   // after a break: until the kite is down
}
// where and how the free kite came down, and how fast the drum was stopped
function landingText(o) {
  const l = o.landing;
  const drum = o.winchStopTime !== null ? `drum stopped ${o.winchStopTime.toFixed(1)} s after the break`
    : `<span class="bad">drum still running</span> (${o.vWinch.toFixed(1)} m/s)`;
  return `Touched down <b>${l.distance.toFixed(0)} m</b> from the ground station (${l.x.toFixed(0)} m downwind, ${Math.abs(l.y).toFixed(0)} m to the ${l.y >= 0 ? "left" : "right"}), ` +
    `${l.time.toFixed(0)} s after the break · ${l.speed.toFixed(1)} m/s over the ground, ${l.airspeed.toFixed(1)} m/s airspeed, sinking ${l.sink.toFixed(1)} m/s` +
    `${o.collapsed ? ` · <span class="bad">collapsed</span> (${o.collapseReason})` : ""} · ${drum}`;
}
function endRun(reason, detail = "") {
  run.over = true; run.reason = reason;
  const cy = sim.cycle, score = cy.energyValid / 3600;
  const extra = detail ? `<p>${detail}</p>` : "";
  if (runLength === 0) {                              // free flight: nothing scored
    results.innerHTML = `<div class="card">
<h2>${reason}</h2>
<p class="sub">${mode.toUpperCase()} · free flight · wind ${sim.cmd.windRef} m/s at ${WIND_HREF} m · ${fmtTime(sim.t)} flown</p>
${extra}<p class="note"><b>R</b> launch again · <b>Esc</b> menu</p></div>`;
    results.style.display = "";
    return;
  }
  const key = `awesim-best-${mode}-${sim.cmd.windRef}-${runLength}`;
  let best = null;
  try { best = JSON.parse(localStorage.getItem(key) || "null"); } catch (e) { best = null; }
  const record = best === null || score > best.score;
  if (record && score > 0) { try { localStorage.setItem(key, JSON.stringify({ score, cycles: cy.count, bestPower: cy.bestPower, date: new Date().toISOString() })); } catch (e) { /* storage off */ } }
  const runName = runLength > 0 ? `${runLength / 60} min run` : "free flight";
  results.innerHTML = `<div class="card">
<h2>${reason}</h2>
<p class="sub">${mode.toUpperCase()} · ${runName} · wind ${sim.cmd.windRef} m/s at ${WIND_HREF} m · ${fmtTime(sim.t)} flown</p>
${extra}<div class="score">${score.toFixed(0)} <small>Wh</small></div>
<p>${cy.count} valid cycle${cy.count === 1 ? "" : "s"}${cy.count ? ` · average ${(cy.energyValid / Math.max(cyclesTime(cy), 1) / 1000).toFixed(2)} kW${pctOpt(cy.energyValid / Math.max(cyclesTime(cy), 1))}` : ""}${cy.bestPower > 0 ? ` · best cycle ${(cy.bestPower / 1000).toFixed(2)} kW${pctOpt(cy.bestPower)}` : ""}${run.strikes ? ` · ${run.strikes} overload strike${run.strikes > 1 ? "s" : ""}` : ""}</p>
<p>${record && score > 0 ? `<b class="ok">New record</b>${best ? ` (was ${best.score.toFixed(0)} Wh)` : ""}` : best ? `Record: ${best.score.toFixed(0)} Wh` : "No record yet: complete a pumping cycle to score."}</p>
<p class="note"><b>R</b> fly again · <b>Esc</b> menu</p></div>`;
  results.style.display = "";
}
// time spent in valid cycles, for the run's average cycle power
function cyclesTime(cy) { return cy.validTime || 0; }
// cycle power against AWETrim's optimal cycle at the set wind
const WIND_HREF = DATA.wind ? DATA.wind.height_ref : 10;
function optPower() { return sim.optimum ? sim.optimum.power(sim.cmd.windRef) : null; }
function pctOpt(P) { const Po = optPower(); return Po ? ` (${(100 * P / Po).toFixed(0)} % of optimum)` : ""; }
// The optimum's power in one phase [W]: reel-out tension x speed, or reel-in
// tension x speed (negative), at the wind. Both scaled by one factor so that
// over the optimum's own cycle (its reel-out, then reel-in durations) the mean
// is its cycle power (the phase means and the table's power differ by ~6 %).
// 0 when there is no optimum at this wind.
function optPhasePower(phase) {
  const O = sim.optimum, w = sim.cmd.windRef, P = optPower();
  if (!O || !P) return 0;
  const Pout = O.at("reel_out_tension", w) * O.at("reel_out_speed", w), Pin = O.at("reel_in_tension", w) * O.at("reel_in_speed", w);
  const tOut = O.at("reel_out_duration", w), tIn = O.at("reel_in_duration", w);
  const scale = P * (tOut + tIn) / (Pout * tOut + Pin * tIn);
  return scale * (phase === "out" ? Pout : Pin);
}
function fmtTime(sec) { sec = Math.max(0, Math.ceil(sec)); return `${Math.floor(sec / 60)}:${String(sec % 60).padStart(2, "0")}`; }

// ---------------- entry screen ----------------
const ROM_MIN_TENSION = ((DATA.rom.validity || {}).min_tether_force_n ?? 602);
const menu = document.getElementById("menu");
let menuWind = PLANE_TEXT ? PLANE_TEXT.windDefault : 8;
const HELP = {
  easy: `<b>EASY</b> · automatic winch and depower<br>
<b>←/→</b> or <b>A/D</b> steer &nbsp; hold <b>Space</b> reel in, release to reel out &nbsp; <b>W/S</b> more / less (this phase) &nbsp; <b>V</b> reel-in at constant force / speed &nbsp; <b>F</b> winch plot &nbsp; <b>O</b> power plot<br>
<b>B</b> / <b>Shift+B</b> break the tether (training) &nbsp; <b>G</b> ghost (optimum) &nbsp; <b>C</b> camera &nbsp; <b>K</b> KCU speed ×1/×3 &nbsp; <b>P</b> pause &nbsp; <b>R</b> relaunch &nbsp; <b>I</b> drum view &nbsp; <b>L</b> or <b>1/2/3</b> info layer &nbsp; <b>H</b> hide keys &nbsp; <b>Esc</b> menu &nbsp; <b>+/−</b> wind (free flight)`,
  hard: `<b>HARD</b> · automatic winch, manual depower<br>
<b>←/→</b> or <b>A/D</b> steer &nbsp; <b>↑/↓</b> power / depower &nbsp; hold <b>Space</b> reel in, release to reel out &nbsp; <b>W/S</b> more / less (this phase) &nbsp; <b>V</b> reel-in at constant force / speed &nbsp; <b>F</b> winch plot &nbsp; <b>O</b> power plot<br>
<b>B</b> / <b>Shift+B</b> break the tether (training) &nbsp; <b>G</b> ghost (optimum) &nbsp; <b>C</b> camera &nbsp; <b>K</b> KCU speed ×1/×3 &nbsp; <b>P</b> pause &nbsp; <b>R</b> relaunch &nbsp; <b>I</b> drum view &nbsp; <b>L</b> or <b>1/2/3</b> info layer &nbsp; <b>H</b> hide keys &nbsp; <b>Esc</b> menu &nbsp; <b>+/−</b> wind (free flight)`,
};
if (PLANE) {
  HELP.easy = `<b>${PLANE_TEXT.short} · EASY</b> · attitude assist: you command the turn, it holds the angle of attack (lower on the reel-in)<br>
<b>←/→</b> or <b>A/D</b> turn (as seen from the ground) &nbsp; hold <b>Space</b> reel in, release to reel out &nbsp; <b>W/S</b> more / less (this phase) &nbsp; <b>F</b> winch plot &nbsp; <b>O</b> power plot<br>
<b>C</b> camera &nbsp; <b>P</b> pause &nbsp; <b>R</b> restart &nbsp; <b>I</b> drum view &nbsp; <b>L</b> or <b>1/2/3</b> info layer &nbsp; <b>H</b> hide keys &nbsp; <b>Esc</b> menu &nbsp; <b>+/−</b> wind (free flight)`;
  HELP.hard = `<b>${PLANE_TEXT.short} · HARD</b> · direct surfaces, no assist<br>
<b>←/→</b> aileron &nbsp; <b>↑/↓</b> elevator trim (more / less angle of attack, stays) &nbsp; <b>Q/E</b> rudder &nbsp; hold <b>Space</b> reel in &nbsp; <b>W/S</b> more / less &nbsp; <b>F</b> winch plot &nbsp; <b>O</b> power plot<br>
<b>C</b> camera &nbsp; <b>P</b> pause &nbsp; <b>R</b> restart &nbsp; <b>I</b> drum view &nbsp; <b>L</b> or <b>1/2/3</b> info layer &nbsp; <b>H</b> hide keys &nbsp; <b>Esc</b> menu &nbsp; <b>+/−</b> wind (free flight)`;
}
HELP.auto = `<b>AUTOPILOT</b> · it flies AWETrim's optimal cycle (the ghost) by itself: path following after awes-dynamics, the optimum's reel-in tension and depower<br>
<b>←/→</b> correct the steering &nbsp; <b>F</b> winch plot &nbsp; <b>O</b> power plot &nbsp; <b>G</b> ghost &nbsp; <b>C</b> camera &nbsp; <b>P</b> pause &nbsp; <b>R</b> restart &nbsp; <b>I</b> drum view &nbsp; <b>L</b> or <b>1/2/3</b> info layer &nbsp; <b>H</b> hide keys &nbsp; <b>Esc</b> menu`;
// The keys: a list opened by H or the Help button.
const helpEl = document.getElementById("help"), helpKeys = document.getElementById("help-keys");
let helpOpen = false;
function setHelpOpen(on) {
  helpOpen = on;
  helpEl.style.display = on ? "" : "none";
  helpBtn.classList.toggle("on", on);
}
const MODE_TEXT = {
  auto: "<b>Autopilot</b>: the kite flies AWETrim's optimal cycle at the wind (the ghost's path) by itself: gain-scheduled LQR path following on the tether sphere with curvature feedforward (awes-dynamics' V3 path-following controller), the course rate turned into steering through AWETrim's turn-rate law. Reel-out: Easy's winch and depower, one figure-eight more or less to end near the optimum's reel-out length. Reel-in: the drum holds the optimum's tension along the path, the KCU its depower. Starts in flight. <b>←/→</b> correct the steering.",
  easy: "<b>Easy</b>: the winch and the depower follow AWETrim's optimal cycle at the wind (reel-out on its force–speed line, reel-in at its tension). You steer, hold <b>Space</b> to reel in and release it to reel out.",
  hard: "<b>Hard</b>: the winch is automatic as in Easy (hold <b>Space</b> to reel in), the depower is yours (<b>↑/↓</b>): power up for the reel-out, depower for the reel-in, and depower when the drum nears its top speed. Overloads and overspeeds are strikes.",
};
if (PLANE) {
  const P = PLANE_TEXT.short, deg = (r) => (r * 180 / Math.PI).toFixed(0).replace("-", "−");
  MODE_TEXT.easy = `<b>${P} Easy</b>: an attitude assist: <b>←/→</b> command the turn, gravity is compensated, the angle of attack is held (${deg(PLANE.assist.alphaOut)}° reel-out, ${deg(PLANE.assist.alphaIn)}° reel-in). ${PLANE_TEXT.winch}, hold <b>Space</b> to reel in.`;
  MODE_TEXT.hard = `<b>${P} Hard</b>: the surfaces are yours: <b>←/→</b> aileron, <b>↑/↓</b> elevator trim, <b>Q/E</b> rudder. ${PLANE_TEXT.hard} ${PLANE_TEXT.winch}, hold <b>Space</b> to reel in.`;
  // the menu: the aircraft, no optimum and no ghost
  const mq = (sel) => document.querySelector(sel);
  const f = kiteFacts(KITE);
  mq("#menu .sub").innerHTML = `Fly the ${f.name} (experimental): a ${f.type}, ${factsText(f)}, ${massText(f.m)}. ${PLANE_TEXT.sub}`;
  mq('#menu [data-run="300"]').innerHTML = `<b>Timed run</b><span>A 5-minute scored run. You start in flight, nose up, at ${PLANE.start.tetherLength} m and pump cycle after cycle; the score is the net energy of complete cycles.</span>`;
  mq('#menu [data-run="0"]').innerHTML = "<b>Free flight</b><span>Start in flight and fly as long as you like. No score; the wind can be changed in flight (<b>+/−</b>).</span>";
  mq('#menu [data-mode="easy"]').textContent = "Easy · attitude assist";
  mq('#menu [data-mode="hard"]').textContent = "Hard · direct surfaces";
  mq('#menu [data-mode="auto"]').style.display = "none";
  mq("#menu [data-ghost]").parentElement.parentElement.style.display = "none";
  mq("#menu .keys").innerHTML = `<span><kbd>←</kbd><kbd>→</kbd></span><span>turn (Easy) · aileron (Hard)</span>
    <span><kbd>↑</kbd><kbd>↓</kbd></span><span>elevator trim (Hard)</span>
    <span><kbd>Q</kbd><kbd>E</kbd></span><span>rudder (Hard)</span>
    <span><kbd>Space</kbd></span><span>hold to reel in, release to reel out</span>
    <span><kbd>Esc</kbd></span><span>back to this menu</span>
    <span><kbd>H</kbd></span><span>all keys, in flight</span>`;
  mq("#menu .note").innerHTML = `Reel out flying loops across the wind, then fly straight and reel in (the ${SPAN} span: ${PLANE.pump.lengthIn}–${PLANE.pump.lengthOut} m). Don't pay out the whole tether: it snaps. In Hard, three strikes (overload or overspeed) end the run.`;
}
// the kite: the menu reloads the page with it (?kite=)
if (!PLANE) {
  const f = kiteFacts("v3");
  document.querySelector("#menu .sub").innerHTML = `Fly the TU Delft ${f.name}: a ${f.type}, ${factsText(f)}, ${massText(f.m)}${f.extra}. ` +
    "A rigid-body kite with forces and moments from AWETrim's aerostructural model, dynamic tether, deformed shapes.";
}
document.querySelectorAll("#menu [data-kite]").forEach((b) => {
  b.style.display = KITES[b.dataset.kite] ? "" : "none";
  const f = kiteFacts(b.dataset.kite);
  if (f) b.textContent = `${f.name} · ${f.type} · ${factsText(f)}`;
  b.classList.toggle("sel", b.dataset.kite === KITE);
  b.addEventListener("click", () => {
    if (b.dataset.kite === KITE) return;
    const q = new URLSearchParams(location.search);
    ["model", "rigid", "mode", "warm", "run"].forEach((k) => q.delete(k));
    if (b.dataset.kite === "v3") q.delete("kite"); else q.set("kite", b.dataset.kite);
    location.search = q.toString();
  });
});
function selectMode(m) {
  mode = m;
  menu.querySelectorAll("[data-mode]").forEach((b) => b.classList.toggle("sel", b.dataset.mode === m));
  document.getElementById("mode-desc").innerHTML = MODE_TEXT[m];
}
function selectRun(len) {
  runLength = len;
  menu.querySelectorAll("[data-run]").forEach((b) => b.classList.toggle("sel", +b.dataset.run === len));
  document.getElementById("menu-start").textContent = len > 0 ? "Start in flight (Enter)" : "Launch from the ground (Enter)";
}
function setMenuWind(w) {
  menuWind = Math.min(Math.max(w, 4), 16);
  document.getElementById("menu-wind").textContent = `${menuWind} m/s`;
  document.getElementById("menu-href").textContent = WIND_HREF;
  drawWindProfile(menuWind);
}
function selectGhost(on) {
  ghostOn = on && GHOSTS.length > 0;
  menu.querySelectorAll("[data-ghost]").forEach((b) => b.classList.toggle("sel", (b.dataset.ghost === "1") === ghostOn));
}

// The wind profile of the set wind (speed over height) with the band of
// heights the optimal cycle flies in, and the optimum's key numbers.
const PROFILE_TOP = KITE === "megawes" ? 800 : 420;   // [m] plotted height
function windProfileText() {
  const W = DATA.wind || { model: "log", z0: 0.1, height_ref: 10 };
  return W.model === "explog"
    ? `log–power blend (AWETrim explog): z<sub>0</sub> ${(W.z0 * 1000).toPrecision(2)} mm, α ${W.alpha.toFixed(3)}`
    : `logarithmic: z<sub>0</sub> ${W.z0} m`;
}
function ghostHeights(wind) {
  if (!GHOSTS.length) return null;
  const k = ghostWindIndex(wind), g = GHOSTS[k], zs = [];
  for (let i = 2; i < g.xyz.length; i += 3) zs.push(g.xyz[i]);
  const out = zs.filter((z, i) => g.out[i]);
  return { k, min: Math.min(...zs), max: Math.max(...zs), outMean: out.reduce((a, b) => a + b, 0) / Math.max(out.length, 1) };
}
function drawWindProfile(wind) {
  const svg = document.getElementById("menu-profile"), info = document.getElementById("menu-opt");
  const ws = (z) => globalThis.KitePhysics.windSpeed(wind, z);
  const W = 210, H = 170, L = 34, B = 22, T = 8, R = 8;
  const vMax = Math.ceil(ws(PROFILE_TOP) / 2) * 2 + 2;
  const X = (v) => L + (W - L - R) * v / vMax, Y = (z) => H - B - (H - B - T) * z / PROFILE_TOP;
  const gh = ghostHeights(wind);
  let s = "";
  if (gh) s += `<rect x="${L}" y="${Y(gh.max)}" width="${W - L - R}" height="${Y(gh.min) - Y(gh.max)}" fill="rgba(92,207,127,0.16)"/>` +
    `<text x="${W - R - 2}" y="${Y(gh.max) + 11}" text-anchor="end">optimum flies here</text>`;
  // the optimizer's height band
  const band = DATA.optimum?.height_band;
  if (band && typeof band[0] === "number")
    for (const [z, lab] of [[band[0], `min ${band[0]} m`], [band[1], `max ${band[1]} m`]])
      s += `<line x1="${L}" x2="${W - R}" y1="${Y(z)}" y2="${Y(z)}" stroke="#ff8a5c" stroke-dasharray="4 3"/>` +
           `<text x="${W - R - 2}" y="${Y(z) - 3}" text-anchor="end" style="fill:#ff8a5c">${lab}</text>`;
  for (let z = 0; z <= PROFILE_TOP; z += 100) s += `<line x1="${L}" x2="${W - R}" y1="${Y(z)}" y2="${Y(z)}" stroke="#2c4862"/><text x="${L - 4}" y="${Y(z) + 3}" text-anchor="end">${z}</text>`;
  for (let v = 0; v <= vMax; v += vMax > 12 ? 4 : 2) s += `<text x="${X(v)}" y="${H - B + 13}" text-anchor="middle">${v}</text>`;
  const pts = [];
  for (let z = 1; z <= PROFILE_TOP; z += 4) pts.push(`${X(ws(z)).toFixed(1)},${Y(z).toFixed(1)}`);
  s += `<polyline points="${pts.join(" ")}" fill="none" stroke="#6fc2ff" stroke-width="2"/>`;
  s += `<circle cx="${X(wind)}" cy="${Y(WIND_HREF)}" r="3.5" fill="#ff7f3f"/>`;
  s += `<text x="${L + 2}" y="${T + 9}">height [m]</text><text x="${W - R}" y="${H - 1}" text-anchor="end">wind [m/s]</text>`;
  svg.innerHTML = s;
  const at = (z) => ws(z).toFixed(1);
  let html = `<b>Wind profile</b> · ${windProfileText()}<br>${wind} m/s at ${WIND_HREF} m (dot) → ${at(100)} m/s at 100 m, ${at(200)} m/s at 200 m, ${at(300)} m/s at 300 m`;
  const O = DATA.optimum, k = gh ? gh.k : -1;
  if (O && k >= 0 && Math.abs(O.wind[k] - wind) < 0.01) {
    html += `<br><b>AWETrim optimum</b> · <b>${(O.power[k] / 1000).toFixed(1)} kW</b> · cycle ${O.cycle_time[k].toFixed(0)} s · tether ${O.length_min[k].toFixed(0)}–${O.length_max[k].toFixed(0)} m` +
      ` · reel-out ${O.reel_out_speed[k].toFixed(1)} m/s at ${(O.reel_out_tension[k] / 1000).toFixed(1)} kN, reel-in ${(-O.reel_in_speed[k]).toFixed(1)} m/s at ${(O.reel_in_tension[k] / 1000).toFixed(1)} kN` +
      ` · flies ${gh.min.toFixed(0)}–${gh.max.toFixed(0)} m high` +
      (O.height_band && typeof O.height_band[0] === "number" ? ` (allowed ${O.height_band[0]}–${O.height_band[1]} m, dashed)` : "") +
      ` <span class="dim">(quasi-steady: a ceiling, not fully reachable)</span>`;
  } else if (O) {
    html += `<br><span class="dim">No AWETrim optimum at this wind (computed for ${O.wind[0]}–${O.wind[O.wind.length - 1]} m/s): the ghost and Easy use the nearest.</span>`;
  }
  info.innerHTML = html;
}
// Scored runs start in flight where the ghost (the optimal cycle) starts its
// reel-out, so both fly from the same point; free flight starts on the ground.
function startOpts(wind) {
  if (PLANE) return { windRef: wind, launch: true, headingUp: true };   // in flight, nose up (no ground launch)
  if (runLength === 0 && mode !== "auto") return { windRef: wind, launch: true };   // (the autopilot starts in flight)
  if (!GHOSTS.length) return { windRef: wind };
  const g = GHOSTS[ghostWindIndex(wind)], p = g.xyz.slice(0, 3), q = g.xyz.slice(3, 6);
  // the drum at the optimum's mean reel-out speed (its cycle starts with the drum nearly stopped)
  const vOut = sim.optimum ? sim.optimum.at("reel_out_speed", wind) : undefined;
  return { windRef: wind, startPos: p, startVel: q.map((x, i) => (x - p[i]) / g.dt), depower: g.depower[0], vWinch: vOut,
           tension: sim.optimum ? sim.optimum.at("reel_out_tension", wind) : undefined };
}
function startSim(wind) {
  sim.cmd.vWinch = 0;
  sim.reset(startOpts(wind));
  ghostPhase = null;
  // the autopilot flies the ghost's cycle at this wind
  autopilot = mode === "auto" && GHOSTS.length ? new globalThis.KiteAutopilot.V3Autopilot(sim, GHOSTS[ghostWindIndex(wind)]) : null;
}
let autopilot = null;
function startGame(m, wind, fromMenu) {
  mode = m;
  sim.cmd.winchMode = "auto";
  sim.cmd.autoDepower = m !== "hard";
  if (!PLANE) delete sim.cmd.pump.forceReelIn;       // (the autopilot's reel-in force, if it flew last; the aircraft's is their data)
  sim.cmd.assist = m === "easy";                     // aircraft: the attitude assist (Easy) or the surfaces direct (Hard)
  sim.cmd.pump.autoSwitch = false;                   // the phase is the player's: Space held = reel-in
  startSim(wind);
  trailCount = 0; paused = false; inMenu = false;
  resetRun();
  menu.style.display = "none";
  if (document.activeElement && document.activeElement.blur) document.activeElement.blur();
  helpKeys.innerHTML = HELP[m];
  // the wind the run is flown in
  const gh = ghostHeights(wind);
  const zFly = gh ? gh.outMean : PLANE ? PLANE.start.tetherLength * Math.sin(PLANE.start.elevationDeg * Math.PI / 180) : 150;
  // the wind where it flies first, the reference wind and the optimum under it
  postEvent("L", resultMsg("start", "Wind", [
    ["", globalThis.KitePhysics.windSpeed(wind, zFly).toFixed(1), `m/s at ${zFly.toFixed(0)} m`],
    ...(!PLANE && optPower() ? [["Optimum", (optPower() / 1000).toFixed(1), "kW"]] : [])]), 5);
}
function showMenu() {
  inMenu = true; paused = true;
  if (!sim.out.er) sim.step(1 / 240);               // a first state, so the scene behind the menu is set up
  helpKeys.innerHTML = HELP[mode];
  selectMode(mode); selectRun(runLength); selectGhost(ghostOn); setMenuWind(Math.round(sim.cmd.windRef));
  hideResults();
  menu.style.display = "";
}
menu.querySelectorAll("[data-mode]").forEach((b) => b.addEventListener("click", () => selectMode(b.dataset.mode)));
menu.querySelectorAll("[data-run]").forEach((b) => b.addEventListener("click", () => selectRun(+b.dataset.run)));
menu.querySelectorAll("[data-ghost]").forEach((b) => b.addEventListener("click", () => selectGhost(b.dataset.ghost === "1")));
document.getElementById("menu-wind-down").addEventListener("click", () => setMenuWind(menuWind - 1));
document.getElementById("menu-wind-up").addEventListener("click", () => setMenuWind(menuWind + 1));
document.getElementById("menu-start").addEventListener("click", () => startGame(mode, menuWind, true));
// debug URL options ?mode=easy|hard &warm=SECONDS skip the entry screen
if (params.has("run")) selectRun(+params.get("run"));   // 0: free flight
if (params.has("mode") || params.has("warm")) startGame(params.get("mode") || "hard", +(params.get("wind") || 8), false);
// &brk=SECONDS: break the tether then (weak link; &brk=-SECONDS: a rupture along the line)
const brk = params.has("brk") ? +params.get("brk") : null;
if (params.has("warm")) { const n = +params.get("warm") * 240; for (let i = 0; i < n; i++) {
  if (holdSteer !== null) sim.cmd.us = holdSteer;
  if (brk !== null && sim.t >= Math.abs(brk)) breakLine(brk >= 0);
  sim.step(1 / 240);
} }
if (inMenu) showMenu();

// aircraft inputs: Easy commands the course rate, Hard the surfaces. The
// surfaces' signs differ between the aircraft (the AP2's +aileron rolls left, MegAWES's right):
// each key acts by the moment it makes, found once from the aircraft's own model
const PLANE_SIGN = PLANE ? (() => {
  const K = globalThis.KitePhysics, co = sim.coeffs6, a = PLANE.assist.alphaOut;
  const de = K.trimElevator(co, a, PLANE.surfaces.max[1]), cm = (sv) => co.evaluate(a, 0, 0, 0, 30, 0, 0, 0, sv).CM;
  return [0, 1, 2].map((k) => { const sv = [0, de, 0]; sv[k] += 0.05 * PLANE.surfaces.max[k]; return Math.sign(cm(sv)[k] - cm([0, de, 0])[k]) || 1; });
})() : null;
let planeLast = performance.now(), apOverride = false, apSteer = 0;   // apSteer: the pilot's steering, u_s
function readInputsPlane() {
  const now = performance.now(), dt = Math.min((now - planeLast) / 1000, 0.1); planeLast = now;
  const left = keys.has("arrowleft") || keys.has("a"), right = keys.has("arrowright") || keys.has("d");
  if (!inMenu && !paused && !run.over && sim.broken === null) {
    const want = keys.has(" ") ? "in" : "out";
    if (sim.phase !== want) sim.setPhase(want);
  }
  const cmd = sim.cmd, A = PLANE.assist, m = PLANE.surfaces.max, [sa, se, sr] = PLANE_SIGN;
  if (cmd.assist) {
    cmd.turn = A.turnRate * ((right ? 1 : 0) - (left ? 1 : 0));   // > 0: right turn as seen from the ground
    cmd.alphaSet = sim.phase === "in" ? A.alphaIn : A.alphaOut;
    cmd.surf = sim.surf.slice();                       // bumpless to Hard
  } else {
    // the pilot sees the belly: a right turn (as seen from the ground) rolls the
    // aircraft to its left (M_x < 0), half the aileron's range
    cmd.surf[0] = -sa * 0.5 * m[0] * ((right ? 1 : 0) - (left ? 1 : 0));
    // ↑: more angle of attack (nose up, M_y > 0), the full range in 7.5 s; it stays
    const trim = se * m[1] / 7.5 * dt;
    if (keys.has("arrowup")) cmd.surf[1] = Math.min(Math.max(cmd.surf[1] + trim, -m[1]), m[1]);
    if (keys.has("arrowdown")) cmd.surf[1] = Math.min(Math.max(cmd.surf[1] - trim, -m[1]), m[1]);
    // E: the nose to the aircraft's left (M_z < 0: right as seen from the ground), a third of the range
    cmd.surf[2] = -sr * m[2] / 3 * ((keys.has("e") ? 1 : 0) - (keys.has("q") ? 1 : 0));
  }
}
function readInputs() {
  if (PLANE) { readInputsPlane(); return; }
  const c = DATA.controls;
  const left = keys.has("arrowleft") || keys.has("a"), right = keys.has("arrowright") || keys.has("d");
  // +u_s turns the kite left as seen by the pilot
  apOverride = left || right;
  apSteer = (left ? c.steering_range[1] : 0) + (right ? c.steering_range[0] : 0);
  if (autopilot) return;                             // the autopilot flies; ←/→ only correct its steering (frame())
  sim.cmd.us = apSteer;
  if (holdSteer !== null && !left && !right) sim.cmd.us = holdSteer;
  // the pumping phase: reel-in while Space is held
  if (!inMenu && !paused && !run.over && !sim.launching && sim.broken === null) {
    const want = keys.has(" ") ? "in" : "out";
    if (sim.phase !== want) sim.setPhase(want);
  }
  if (mode !== "hard" && !sim.tripped) return;       // the auto winch sets the depower (until it trips)
  if (keys.has("arrowup")) sim.cmd.up = c.depower_range[0];
  else if (keys.has("arrowdown")) sim.cmd.up = c.depower_range[1];
  else sim.cmd.up = sim.up;
}

// ---------------- frame loop ----------------
const DT = 1 / 240;
let acc = 0, last = performance.now();
const camPos = new THREE.Vector3(-20, 0, 2), camLook = new THREE.Vector3();
const basis = new THREE.Matrix4();
const FRD_TO_SHAPE = new THREE.Quaternion(0, 1, 0, 0);   // pi about y: (x, y, z) -> (-x, y, -z)

// ground-station inset: the scene rendered again from a fixed camera into a small top-right box,
// or enlarged into a centred one. I shows and hides it. A white frame around the picture, a
// "Drum [I]" tab on its top edge; enlarge and close sit in the picture's bottom-right corner;
// the same tab alone brings it back when hidden. A second view (from inside the housing) is
// off for now: DRUM_VIEW_2 = true brings it back, with [1] [2] boxes on the tab and I cycling.
const INSET_W = 224, INSET_H = 119, INSET_M = 10;                    // [CSS px] picture size and margin
const INSET_FRAME = 4, INSET_TAB = 32;                               // [CSS px] frame (3 padding + 1 line), tab height
const INSET_BIG = 0.6;                                               // enlarged: this share of the window
const INSET_VIEWS = [                                                // ground-station frame [m]
  { name: "drum view 1", pos: new THREE.Vector3(2.6, -2.0, 1.6), at: new THREE.Vector3(DRUM_X + 0.2, -0.1, DRUM_Z - 0.25), fov: 38 },
  { name: "drum view 2", pos: new THREE.Vector3(-0.95, 0.35, 1.75), at: new THREE.Vector3(3, -0.6, 2.6), fov: 70 },
];
const DRUM_VIEW_2 = false;
const insetViews = DRUM_VIEW_2 ? INSET_VIEWS : INSET_VIEWS.slice(0, 1);
let insetView = 0, insetBig = false;                                 // index into insetViews, or -1 = off; enlarged
const insetCam = new THREE.PerspectiveCamera(38, INSET_W / INSET_H, 0.05, 500);
// the frame lets clicks through to the game; only its buttons take them
const insetFrame = document.createElement("div");
insetFrame.className = "inset-frame";
function insetButton(text, title, onClick) {
  const b = document.createElement("button");
  b.className = "ib"; b.textContent = text; b.title = title; b.tabIndex = -1;
  b.addEventListener("mousedown", (e) => e.preventDefault());       // no focus, or Space would press it
  b.addEventListener("click", onClick);
  return b;
}
const insetTab = document.createElement("div");
insetTab.className = "itab"; insetTab.innerHTML = "<span>Drum</span>";
const insetViewBtns = insetViews.length > 1 ? insetViews.map((v, i) => insetButton(String(i + 1), v.name, () => { insetView = i; })) : [];
if (insetViewBtns.length) insetTab.append(...insetViewBtns);
else insetTab.insertAdjacentHTML("beforeend", keycap("I"));
const insetBar = document.createElement("div");
insetBar.className = "inset-bts";
const insetBigBtn = insetButton("⤢", "enlarge", () => { insetBig = !insetBig; });
const insetHideBtn = insetButton("✕", "hide (I)", () => { insetView = -1; insetBig = false; });
insetBar.append(insetBigBtn, insetHideBtn);
insetFrame.append(insetTab, insetBar);
document.body.insertBefore(insetFrame, document.getElementById("results"));   // under the end-of-run dimming, like the rest
const insetShow = document.createElement("button");
insetShow.className = "itab alone"; insetShow.tabIndex = -1; insetShow.title = "show the ground-station view";
insetShow.innerHTML = `<span>Drum</span>${keycap("I")}`;
insetShow.addEventListener("mousedown", (e) => e.preventDefault());
insetShow.addEventListener("click", () => { insetView = 0; });
insetShow.style.top = `${INSET_M}px`; insetShow.style.right = `${INSET_M}px`;
document.body.insertBefore(insetShow, document.getElementById("results"));
// The layer-3 sidebar: five tabs (Winch, Kite, Cycle, Wind, View); a click or Tab
// switches them (Shift+Tab back); the last one is remembered.
const sideEl = document.getElementById("side");
const SIDE_TABS = ["winch", "kite", "cycle", "wind", "view"], TAB_KEY = "awesim-tab";
let sideTab = "winch";
try { const t = localStorage.getItem(TAB_KEY); if (SIDE_TABS.includes(t)) sideTab = t; } catch (e) { /* storage off */ }
function setTab(t) {
  sideTab = t;
  sideEl.querySelectorAll(".tabs button").forEach((b) => b.classList.toggle("on", b.dataset.tab === t));
  sideEl.querySelectorAll("section").forEach((sec) => { sec.style.display = sec.dataset.tab === t ? "" : "none"; });
  try { localStorage.setItem(TAB_KEY, t); } catch (e) { /* storage off */ }
}
sideEl.querySelectorAll(".tabs button").forEach((b) => {
  b.tabIndex = -1;
  b.addEventListener("mousedown", (e) => e.preventDefault());   // no focus, or Space would press it
  b.addEventListener("click", () => setTab(b.dataset.tab));
});
setTab(sideTab);
layoutView();
// the picture in CSS px from the top-left: small top-right under its tab, or enlarged and centred (same shape)
// (at layer 3 in the view left of the sidebar, small at 85 %, as layer 2)
const insetScale = () => infoLayer >= 3 ? 0.85 : 1;
function insetRect() {
  const W = viewW(), H = window.innerHeight;
  if (!insetBig) {
    const w = Math.round(INSET_W * insetScale()), h = Math.round(INSET_H * insetScale());
    return { left: W - w - INSET_M - INSET_FRAME, top: INSET_M + INSET_TAB + INSET_FRAME, w, h };
  }
  let w = INSET_BIG * W, h = w * INSET_H / INSET_W;
  if (h > INSET_BIG * H) { h = INSET_BIG * H; w = h * INSET_W / INSET_H; }
  w = Math.round(w); h = Math.round(h);
  return { left: Math.round((W - w) / 2), top: Math.round((H - h) / 2), w, h };
}
function renderInset() {
  // small, it shares the top-right corner with the details panel and hides for it
  const on = insetView >= 0 && (insetBig || !detailsOn);
  insetFrame.style.display = on ? "" : "none";
  insetShow.style.display = insetView < 0 && !detailsOn ? "" : "none";
  if (!on) return;
  const v = insetViews[insetView], r = insetRect();
  // the frame: a 3 px white border round the picture (the picture itself is in the canvas
  // underneath, so the frame has no background) and a 1 px grey ring drawn as a shadow
  Object.assign(insetFrame.style, { left: `${r.left - 3}px`, top: `${r.top - 3}px`, width: `${r.w}px`, height: `${r.h}px`,
                                    boxShadow: "0 0 0 1px var(--b-field-line)" + (insetBig ? ", 0 4px 30px rgba(0,0,0,0.5)" : "") });
  insetViewBtns.forEach((b, i) => b.classList.toggle("on", i === insetView));
  insetBigBtn.textContent = insetBig ? "⤡" : "⤢"; insetBigBtn.title = insetBig ? "smaller" : "enlarge";
  if (insetCam.fov !== v.fov) { insetCam.fov = v.fov; insetCam.updateProjectionMatrix(); }
  insetCam.position.copy(groundStation.localToWorld(v.pos.clone()));
  insetCam.up.set(0, 0, 1); insetCam.lookAt(groundStation.localToWorld(v.at.clone()));
  const W = viewW(), H = window.innerHeight, y = H - r.top - r.h;   // the viewport's y counts from the bottom
  renderer.setScissorTest(true);
  renderer.setViewport(r.left, y, r.w, r.h); renderer.setScissor(r.left, y, r.w, r.h);
  renderer.render(scene, insetCam);
  renderer.setScissorTest(false); renderer.setViewport(0, 0, W, H);
}

function frame(now) {
  requestAnimationFrame(frame);
  const elapsed = Math.min((now - last) / 1000, 0.1); last = now;
  readInputs();
  let stepped = 0;
  if (!paused && !inMenu && !run.over) {
    acc += elapsed;
    while (acc >= DT) {
      // the autopilot keeps tracking the path, the phase, the winch and the depower;
      // while ←/→ are held, only its steering is replaced by the pilot's
      if (autopilot) { autopilot.update(); if (apOverride) sim.cmd.us = apSteer; }
      sim.step(DT); acc -= DT; stepped += DT;
    }
  }
  updateRun(sim.out, stepped);
  const o = sim.out;
  if (!o.er) { renderer.render(scene, camera); return; }
  const p = V(sim.pos);

  if (o.q) {
    // 6dof: the body attitude q (FRD -> world); the shapes' frame (x from leading
    // to trailing edge, z up the bridle) is FRD turned by pi about its y axis
    kite.quaternion.set(o.q[1], o.q[2], o.q[3], o.q[0]).multiply(FRD_TO_SHAPE);
    zbCentre = o.er;
  } else {
    // kite attitude: z along the bridle (away from the tether), x from leading to
    // trailing edge: the airflow turned onto the heading (keeps the pitch, shows sideslip)
    const vaR = vec.dot(o.va_vec, o.er);
    const vaT = vec.norm(vec.sub(o.va_vec, vec.mul(o.er, vaR)));
    const flowOnHeading = vec.sub(vec.mul(o.er, vaR), vec.mul(o.heading, Math.max(vaT, 1)));
    const zb = o.collapsed ? vec.unit(vec.add(o.er, vec.mul(o.heading, 0.8))) : vec.unit(o.er);   // the wing axis (bridle line)
    const xa = vec.unit(vec.sub(flowOnHeading, vec.mul(zb, vec.dot(flowOnHeading, zb))));
    const yb = vec.cross(zb, xa);
    basis.makeBasis(V(xa), V(yb), V(zb));
    zbCentre = zb;
    kite.quaternion.setFromRotationMatrix(basis);
  }
  kite.position.copy(p);
  if (PLANE) { plane.position.copy(p); plane.quaternion.set(o.q[1], o.q[2], o.q[3], o.q[0]); updatePlane(o); }
  else updateKiteShape(sim.up, sim.us);

  // tether: smooth curve through the simulated nodes (drum -> kite)
  const j = sim.broken;
  const drumNodes = j === null ? sim.nodes : sim.nodes.slice(0, j + 1);
  drawTether(tether, drumNodes, tetherExit(o.L));   // drawn from the guide rollers, not the origin
  drawTether(tetherTop, j === null ? [] : sim.nodes.slice(j + 1));
  if (j === null) updateGuide(sim.L);                  // after a break the window stays where it was
  updateGhost(o);
  updateWindsock(paused ? 0 : elapsed);
  updateDrum(o, stepped);

  // trail
  const tr = trailGeom.attributes.position.array;
  if (trailCount < TRAIL_N) trailCount++; else tr.copyWithin(0, 3);
  tr.set([p.x, p.y, p.z], 3 * (trailCount - 1));
  trailGeom.setDrawRange(0, trailCount);
  trailGeom.attributes.position.needsUpdate = true;
  trailGeom.computeBoundingSphere();

  // camera
  const mode = CAM_MODES[camMode];
  const kiteCentre = p.clone().addScaledVector(V(zbCentre), PLANE ? 0 : 9);   // the wing, not the KCU (aircraft: the CoM)
  if (mode === "pilot" || mode === "pilot wide") {
    camera.position.set(-14, -6, 1.8);          // beside the ground station, upwind
    camLook.copy(firstFrame ? kiteCentre : camLook.lerp(kiteCentre, 0.25));
    camera.lookAt(camLook);
    // pilot: zoom so the kite spans ~1/6 of the view; wide: the whole window
    const dist = camera.position.distanceTo(kiteCentre);
    camera.fov = mode === "pilot" ? THREE.MathUtils.clamp(2 * Math.atan(26 * VIEW / dist) * 180 / Math.PI, 8, 60) : 70;
    camera.updateProjectionMatrix();
  } else if (mode === "chase") {
    const h = V(o.heading), er = V(o.er);
    const target = kiteCentre.clone().addScaledVector(h, -28 * VIEW).addScaledVector(er, -10 * VIEW);
    camera.position.copy(firstFrame ? target : camera.position.lerp(target, 0.08));
    camLook.copy(firstFrame ? kiteCentre : camLook.lerp(kiteCentre, 0.3)); camera.lookAt(camLook);
    if (camera.fov !== 50) { camera.fov = 50; camera.updateProjectionMatrix(); }
  } else {
    // orbit: follows the kite, drag to look around, scroll to zoom
    if (firstFrame || !orbitInit) { camera.position.copy(kiteCentre).add(orbitOffset); orbitInit = true; }
    else camera.position.add(kiteCentre.clone().sub(orbit.target));
    orbit.target.copy(kiteCentre); orbit.update();
    if (camera.fov !== 50) { camera.fov = 50; camera.updateProjectionMatrix(); }
  }
  firstFrame = false;

  camLight.position.copy(camera.position); camLight.target.position.copy(camLook); camLight.target.updateMatrixWorld();
  updateStreaks(paused ? 0 : elapsed);
  updateHud(o);
  updatePhaseRing(o, paused || inMenu || run.over ? 0 : elapsed);
  updateMessages(o, paused || inMenu || run.over ? 0 : elapsed);
  updateWinchPlot(o);
  updatePowerPlot(o);
  renderer.render(scene, camera);
  renderInset();
}

// ---------------- winch plot: tension over reel speed ----------------
// The auto winch's laws (physics.js winchLaw) at the set wind: the reel-out
// curve (solid, scaled by W/S) over the optimum's (dashed), the reel-in
// setpoint (constant force: a level line; constant speed: an upright one), the
// optimum's mean operating points (rings), and the drum's recent path with the
// operating point now. F hides it, V switches the reel-in strategy.
const plotEl = document.getElementById("winchplot");
let plotOn = false;                                    // the old winch plot: F (layers 1 and 2; layer 3 has the sidebar)
const PLOT_TRAIL_TIME = 20, PLOT_TRAIL_DT = 0.1;       // [s] path shown, [s] between its points
const plotTrail = [];
let plotTrailT = -Infinity;
function updateWinchPlot(o) {
  const show = plotOn && infoLayer < 3 && !inMenu && sim.cmd.winchMode === "auto";
  plotEl.style.display = show ? "" : "none";
  if (!show) return;
  if (o.t < plotTrailT) plotTrail.length = 0;          // relaunched
  if (o.t - plotTrailT >= PLOT_TRAIL_DT) { plotTrail.push([o.vWinch, o.Tground]); plotTrailT = o.t; }
  while (plotTrail.length > PLOT_TRAIL_TIME / PLOT_TRAIL_DT) plotTrail.shift();
  const law = sim.winchLaw(), Fmax = DATA.tether.force_max, vmax = DATA.winch.speed_max;
  // the reel-out's top force: the rating, or the winch law's own cap (MegAWES: 1 MN)
  const Fcap = Math.min(Fmax, sim.cmd.pump.forceMaxOut ?? Infinity);
  const W = 290, H = 190, L = 30, R = 8, T = 8, B = 20;
  const vLo = DATA.winch.speed_min, vHi = WINCH_BAR_TOP, Thi = 1.25 * Fmax;
  const X = (v) => (L + (W - L - R) * (Math.min(Math.max(v, vLo), vHi) - vLo) / (vHi - vLo)).toFixed(1);
  const Y = (t) => (H - B - (H - B - T) * Math.min(Math.max(t, 0), Thi) / Thi).toFixed(1);
  // the reel-out characteristic: hold F_min (reel in) below it, the curve up to
  // the rating, hold the rating (reel out) above it
  const Fmin = law.forceMin;
  const pts = (f) => {
    const a = [`${X(vLo)},${Y(Fmin)}`];
    for (let i = 0; i <= 40; i++) { const t = Fmin + (Fcap - Fmin) * i / 40; a.push(`${X(f(t))},${Y(t)}`); }
    a.push(`${X(vHi)},${Y(Fcap)}`);
    return a.join(" ");
  };
  const out = o.phase === "out" && !o.launching, inn = o.phase === "in" && !o.launching;
  const GREEN = "#5ccf7f", BLUE = "#5aa0ff";
  let g = "";
  // grid: the V3's (4 m/s, 4 kN), coarser for the larger winches
  const vStep = vHi - vLo > 30 ? 10 : 4;
  const tStep = Thi <= 25e3 ? 4000 : (() => { const r = Thi / 4, e = 10 ** Math.floor(Math.log10(r)); return [1, 2, 5, 10].map((k) => k * e).find((k) => k >= r); })();
  for (let v = Math.ceil(vLo / vStep) * vStep; v <= vHi; v += vStep)
    g += `<line x1="${X(v)}" x2="${X(v)}" y1="${T}" y2="${H - B}" stroke="#2c4862"/><text x="${X(v)}" y="${H - 6}" text-anchor="middle">${v}</text>`;
  for (let t = 0; t <= Thi; t += tStep)
    g += `<line x1="${L}" x2="${W - R}" y1="${Y(t)}" y2="${Y(t)}" stroke="#2c4862"/><text x="${L - 4}" y="${+Y(t) + 3}" text-anchor="end">${t / 1000}</text>`;
  g += `<line x1="${L}" x2="${W - R}" y1="${Y(Fmax)}" y2="${Y(Fmax)}" stroke="#ff8a5c" stroke-dasharray="4 3"/>` +
       `<line x1="${X(vmax)}" x2="${X(vmax)}" y1="${T}" y2="${H - B}" stroke="#ff8a5c" stroke-dasharray="4 3"/>` +
       `<text x="${W - R - 2}" y="${+Y(Fmax) - 3}" text-anchor="end" style="fill:#ff8a5c">rating</text>`;
  if (sim.optimum) g += `<polyline points="${pts(law.outOpt)}" fill="none" stroke="${GREEN}" stroke-width="1.2" stroke-dasharray="3 3" opacity="0.8"/>`;
  g += `<polyline points="${pts(law.out)}" fill="none" stroke="${GREEN}" stroke-width="${out ? 2.6 : 1.4}"/>`;
  g += law.inMode === "speed"
    ? `<line x1="${X(-law.speedIn)}" x2="${X(-law.speedIn)}" y1="${T}" y2="${H - B}" stroke="${BLUE}" stroke-width="${inn ? 2.6 : 1.4}"/>`
    : `<line x1="${X(vLo)}" x2="${X(0)}" y1="${Y(law.forceIn)}" y2="${Y(law.forceIn)}" stroke="${BLUE}" stroke-width="${inn ? 2.6 : 1.4}"/>`;
  for (const [p, c] of [[law.optOut, GREEN], [law.optIn, BLUE]])
    if (p) g += `<circle cx="${X(p[0])}" cy="${Y(p[1])}" r="4.5" fill="none" stroke="${c}" stroke-width="1.5"/>`;
  if (plotTrail.length > 1) g += `<polyline points="${plotTrail.map(([v, t]) => `${X(v)},${Y(t)}`).join(" ")}" fill="none" stroke="#fff" stroke-width="1" opacity="0.45"/>`;
  g += `<circle cx="${X(o.vWinch)}" cy="${Y(o.Tground)}" r="4" fill="#fff"/>`;
  g += `<text x="${L + 2}" y="${T + 9}">kN</text><text x="${W - R}" y="${H - 6 - 10}" text-anchor="end">reel speed [m/s]</text>`;
  const pump = sim.cmd.pump;
  const inTxt = law.inMode === "speed" ? `constant speed ${law.speedIn.toFixed(1)} m/s` : `constant force ${(law.forceIn / 1000).toFixed(1)} kN`;
  plotEl.innerHTML = `<b>Winch</b> <span class="dim">tension over reel speed · F hides</span><br><svg width="${W}" height="${H}">${g}</svg><br>` +
    `<span style="color:${GREEN}">${out ? "▶ " : ""}reel-out curve ×${pump.scaleOut.toFixed(2)}</span> <span class="dim">(${sim.optimum ? "dashed: optimum; " : ""}holds ${(Fmin / 1000).toFixed(1)}–${(Fcap / 1000).toFixed(1)} kN)</span><br>` +
    `<span style="color:${BLUE}">${inn ? "▶ " : ""}reel-in: ${inTxt} ×${pump.scaleIn.toFixed(2)}</span> <span class="dim">(V: ${law.inMode === "speed" ? "force" : "speed"})</span><br>` +
    `<span class="dim">W/S: more / less (this phase)${sim.optimum ? " · rings: the optimum" : ""}</span>`;
}

// ---------------- power plot: instantaneous power over the pumping cycle ----------------
// The drum's power now, over the time since the cycle started (physics.js
// updateCycle: from one start of reel-out to the next). The trace grows through
// the reel-out (green, generating) and the reel-in (blue, spending), a marker
// at the switch, and starts over at the next reel-out; the previous cycle stays
// behind it, faint. Lines: the cycle's net mean so far (solid) and AWETrim's
// optimum at the wind (dashed). E hides it.
const powerEl = document.getElementById("powerplot");
let powerOn = false;                                   // the old power plot: O (layers 1 and 2)
const POWER_DT = 0.1;                                  // [s] between trace points
let powerCur = [], powerPrev = [], powerRef = null, powerT0 = null, powerLastT = -Infinity;
let powerInAt = null, powerPrevInAt = null, powerPrevMean = null;
function updatePowerPlot(o) {
  const cy = o.cycle;
  const show = powerOn && infoLayer < 3 && !inMenu && !!cy;
  powerEl.style.display = show ? "" : "none";
  if (!show) return;
  if (cy !== powerRef || o.t < powerLastT) {          // new flight
    powerRef = cy; powerCur = []; powerPrev = []; powerT0 = null; powerLastT = -Infinity; powerInAt = powerPrevInAt = powerPrevMean = null;
  }
  const t0 = cy.open ? cy.tStart : null;
  if (t0 !== powerT0) {                                // a cycle opened: the trace starts over
    if (powerT0 !== null) {
      powerPrev = powerCur; powerPrevInAt = powerInAt;
      powerPrevMean = cy.last ? cy.last.power : null;
    }
    powerCur = []; powerInAt = null; powerT0 = t0;
  }
  const tc = o.t - (powerT0 ?? 0);
  if (!paused && o.broken === null && o.t - powerLastT >= POWER_DT && powerT0 !== null) {
    powerCur.push([tc, o.power]); powerLastT = o.t;
    if (powerInAt === null && o.phase === "in" && !o.launching) powerInAt = tc;
  }
  const mean = powerT0 !== null && tc > 3 ? (o.energy - cy.eStart) / tc : null;
  const Popt = optPower();
  // scales: time to the longer of this and the last cycle; power over both traces
  const tHi = Math.max(60, Math.ceil(Math.max(tc, powerPrev.length ? powerPrev[powerPrev.length - 1][0] : 0) / 20) * 20);
  const ps = powerCur.concat(powerPrev).map((p) => p[1]);
  let hi = Math.max(Popt ? 1.2 * Popt : 0, 1000, ...ps), lo = Math.min(0, ...ps);
  const step = [1000, 2000, 5000, 10000, 20000, 50000, 1e5, 2e5, 5e5, 1e6].find((s) => (hi - lo) / s <= 6) || 2e6;
  hi = Math.ceil(hi / step) * step; lo = Math.floor(lo / step) * step;
  const W = 290, H = 160, L = 34, R = 8, Tp = 8, B = 20;
  const X = (t) => (L + (W - L - R) * Math.min(t, tHi) / tHi).toFixed(1);
  const Y = (p) => (H - B - (H - B - Tp) * (Math.min(Math.max(p, lo), hi) - lo) / (hi - lo)).toFixed(1);
  const GREEN = "#5ccf7f", BLUE = "#5aa0ff";
  let g = "";
  for (let p = lo; p <= hi + 1e-6; p += step)
    g += `<line x1="${L}" x2="${W - R}" y1="${Y(p)}" y2="${Y(p)}" stroke="#2c4862"/><text x="${L - 4}" y="${+Y(p) + 3}" text-anchor="end">${p / 1000}</text>`;
  const tStep = tHi > 120 ? 40 : 20;
  for (let t = 0; t <= tHi; t += tStep) g += `<text x="${X(t)}" y="${H - 6}" text-anchor="middle">${t}</text>`;
  const line = (pts) => pts.map(([t, p]) => `${X(t)},${Y(p)}`).join(" ");
  if (powerPrev.length > 1) g += `<polyline points="${line(powerPrev)}" fill="none" stroke="#fff" stroke-width="1" opacity="0.3"/>`;
  // this cycle: filled to zero, green in the reel-out, blue from the switch
  const area = (pts, col) => pts.length > 1
    ? `<polygon points="${X(pts[0][0])},${Y(0)} ${line(pts)} ${X(pts[pts.length - 1][0])},${Y(0)}" fill="${col}" fill-opacity="0.25"/>` +
      `<polyline points="${line(pts)}" fill="none" stroke="${col}" stroke-width="2"/>` : "";
  const k = powerInAt === null ? powerCur.length : powerCur.findIndex((p) => p[0] >= powerInAt);
  g += area(powerCur.slice(0, Math.max(k, 0) + 1), GREEN) + area(powerCur.slice(Math.max(k, 0)), BLUE);
  if (powerInAt !== null) g += `<line x1="${X(powerInAt)}" x2="${X(powerInAt)}" y1="${Tp}" y2="${H - B}" stroke="${BLUE}" stroke-dasharray="2 2"/>`;
  g += `<line x1="${L}" x2="${W - R}" y1="${Y(0)}" y2="${Y(0)}" stroke="#8ea4b6"/>`;
  if (Popt) g += `<line x1="${L}" x2="${W - R}" y1="${Y(Popt)}" y2="${Y(Popt)}" stroke="#fff" stroke-dasharray="4 3" opacity="0.8"/>` +
                 `<text x="${W - R - 2}" y="${+Y(Popt) - 3}" text-anchor="end" style="fill:#fff">optimum ${(Popt / 1000).toFixed(1)}</text>`;
  if (mean !== null) g += `<line x1="${L}" x2="${W - R}" y1="${Y(mean)}" y2="${Y(mean)}" stroke="#ffd166" stroke-width="1.5"/>`;
  if (powerCur.length) g += `<circle cx="${X(tc)}" cy="${Y(o.power)}" r="3.5" fill="#fff"/>`;
  powerEl.innerHTML = `<b>Power</b> <span class="dim">[kW] over the cycle [s] · E hides</span><br><svg width="${W}" height="${H}">${g}</svg><br>` +
    `now <b>${(o.power / 1000).toFixed(1)} kW</b> · <span style="color:#ffd166">cycle mean ${mean === null ? "—" : (mean / 1000).toFixed(2) + " kW"}</span>` +
    `${mean !== null ? pctOpt(mean) : ""}<br>` +
    `<span class="dim">${powerT0 === null ? "the first cycle opens in the reel-out · " : ""}${powerPrevMean !== null ? `last cycle ${(powerPrevMean / 1000).toFixed(2)} kW (faint) · ` : ""}<span style="color:${GREEN}">reel-out</span> / <span style="color:${BLUE}">reel-in</span></span>`;
}

// ---------------- HUD ----------------
const status = document.getElementById("status");
// One bar for every meter (06, "S3 + I2"): a grey track, one solid fill (amber and
// red past their limits, where the bar has them), a fine ruler under the track
// (every 10 %, longer at 0, 50 and 100 %). Markers under the bar: a solid magenta
// triangle (the reel-out setting), a hollow one (the reel-in setting), a 3 px
// magenta line (an optimum range). A centred bar fills from its zero and has a thin
// zero tick through it. Built once; set() and the markers only move what changed.
const SVGNS = "http://www.w3.org/2000/svg";
// reel speed: symmetric about zero, to past the top reel-out speed (overspeed)
const WINCH_BAR_TOP = Math.max(6, DATA.winch.speed_max + 1);   // [m/s] (AP2: past its 10 m/s)
const BAR_H = 14;                                      // [px] track height; ruler and markers take 10 px under it
function makeBar(width, { lo, hi, zero = null, amber = null, red = null, amberLo = null }) {   // amberLo: amber below it too (centred bars)
  width = Math.round(width);                           // the track's ends on whole pixels
  const frac = (x) => Math.min(Math.max((x - lo) / (hi - lo), 0), 1);
  const svg = document.createElementNS(SVGNS, "svg");
  svg.setAttribute("class", "bar6"); svg.setAttribute("width", width); svg.setAttribute("height", BAR_H + 10);
  svg.setAttribute("viewBox", `0 0 ${width} ${BAR_H + 10}`); svg.style.overflow = "visible";
  let s = `<rect class="trk" width="${width}" height="${BAR_H}"/>`;
  for (const c of ["ink", "amb", "red", "amb lo"]) s += `<rect class="${c}" height="${BAR_H}" width="0"/>`;
  for (let i = 0; i <= 10; i++) {                      // the ruler: 1 px lines on the pixel grid
    const x = Math.min(Math.round(i * width / 10) + 0.5, width - 0.5);
    s += `<line x1="${x}" x2="${x}" y1="${BAR_H + 1}" y2="${BAR_H + (i % 5 ? 3 : 4)}"/>`;
  }
  if (zero !== null) s += `<rect class="zero" x="${(frac(zero) * width - 0.75).toFixed(2)}" y="-2" width="1.5" height="${BAR_H + 4}"/>`;
  s += `<rect class="opt band" y="${BAR_H + 5}" height="3" width="0" style="display:none"/>` +
       `<polygon class="opt mk-out" points="0,${BAR_H + 2} -5,${BAR_H + 9} 5,${BAR_H + 9}" style="display:none"/>` +
       `<polygon class="hol mk-in" points="0,${BAR_H + 2.5} -4.5,${BAR_H + 8.5} 4.5,${BAR_H + 8.5}" style="display:none"/>`;
  svg.innerHTML = s;
  const fills = ["ink", "amb", "red"].map((c) => svg.querySelector("." + c + ":not(.lo)")), fillLo = svg.querySelector(".amb.lo");
  const fa = amber !== null ? frac(amber) : red !== null ? frac(red) : 2, fr = red !== null ? frac(red) : 2;
  const fl = amberLo !== null ? frac(amberLo) : -1;
  const cache = new Map();
  const attr = (el, k, v) => { const key = el.getAttribute("class") + k; if (cache.get(key) !== v) { el.setAttribute(k, v); cache.set(key, v); } };
  const piece = (el, a, b) => { attr(el, "x", (a * width).toFixed(1)); attr(el, "width", Math.max(b - a, 0) * width > 0.05 ? ((b - a) * width).toFixed(1) : "0"); };
  const mark = (cls) => {
    const el = svg.querySelector("." + cls);
    return (x) => {
      attr(el, "style", x === null ? "display:none" : "");
      if (x !== null) attr(el, "transform", `translate(${(frac(x) * width).toFixed(1)} 0)`);
    };
  };
  const band = svg.querySelector(".band");
  return {
    svg,
    set(x) {
      const a0 = zero !== null ? frac(zero) : 0, b0 = frac(x), a = Math.min(a0, b0), b = Math.max(a0, b0);
      piece(fillLo, a, Math.min(b, fl)); piece(fills[0], Math.max(a, fl), Math.min(b, fa));
      piece(fills[1], Math.max(a, fa), Math.min(b, fr)); piece(fills[2], Math.max(a, fr), b);
    },
    out: mark("mk-out"),                               // the reel-out setting (solid), or null
    in: mark("mk-in"),                                 // the reel-in setting (hollow), or null
    band(x0, x1) {                                     // an optimum range under the bar, or null
      attr(band, "style", x0 === null ? "display:none" : "");
      if (x0 !== null) { attr(band, "x", (frac(x0) * width).toFixed(1)); attr(band, "width", ((frac(x1) - frac(x0)) * width).toFixed(1)); }
    },
  };
}
// ---------------- message line ----------------
// One line above the strip, only while there is something to say (06-messages.md).
// Left: a prompt (what to do) or a result (after a cycle, at the start). Right:
// a caution (amber, triangle) or a warning (red, square). One message per side;
// alone it fills the line, two split it. Calm rules: a caution must be true for
// 0.5 s before it shows; the right side holds a message at least 2 s.
const MAX_LENGTH_WARN = 40;                            // [m] warn this far before the tether runs off the drum
const DEPOWER_TOL = 0.1;                               // [m] Hard: depower this far off the optimum's setting is prompted
const CAUTION_DELAY = 0.5, RIGHT_HOLD = 2;             // [s]
const msgLine = document.getElementById("msgline"), msgL = document.getElementById("msg-l"), msgR = document.getElementById("msg-r");
let msgClock = 0;                                      // [s] runs while flying, not while paused
let rightPend = { key: null, since: 0 };               // the caution waiting its CAUTION_DELAY
// what the situation asks for now, one candidate per side
function liveMessages(o) {
  const easy = mode !== "hard", chase = runLength > 0, auto = mode === "auto", more = infoLayer >= 2;
  const pump = sim.cmd.pump, Lmax = DATA.tether.length_max, [lIn, lOut] = switchLengths();
  const Tmax = DATA.tether.force_max, handDepower = !easy && !PLANE;
  let L = null, R = null;
  // left: prompts (none for the autopilot: it switches by itself)
  if (o.broken === null && !o.collapsed && !auto) {
    if (o.launching) L = msg("prompt", "launch", "Launching", easy ? "reel-out starts by itself" : "power up ↑ once airborne");
    else if (o.phase === "out" && chase && o.L >= lOut)
      L = msg("prompt", "reel-in", "Reel in now", `hold ${keycap("Space")}${handDepower ? " and depower ↓" : ""}`);
    else if (o.phase === "in" && (o.L < 60 || (chase && o.L <= lIn)))   // (also when the tether gets short)
      L = msg("prompt", "reel-out", "Reel out now", `release ${keycap("Space")}${handDepower ? " and power up ↑" : ""}`);
    else if (handDepower && o.phase === "in" && o.up < pump.upIn - DEPOWER_TOL)
      L = msg("prompt", "depower", "Depower ↓", "to the hollow mark");
    else if (handDepower && o.phase === "out" && o.up > pump.upOut + DEPOWER_TOL)
      L = msg("prompt", "power-up", "Power up ↑", "to the solid mark");
  }
  // right: warnings, then cautions, in priority order
  if (o.broken !== null) {
    const where = `${o.height.toFixed(0)} m up, ${Math.hypot(sim.pos[0], sim.pos[1]).toFixed(0)} m out`;
    R = msg("warning", "broken", run.breakWhat || "Tether broken",
      !o.tripped ? "drum stopping"
      : o.collapsed ? `kite collapsed (${o.collapseReason})`
      : [run.breakDetail, `steer down clear of people (↑/↓) · ${where}`].filter(Boolean).join(" · "));
  }
  else if (o.collapsed) R = msg("warning", "collapsed", `Kite collapsed (${o.collapseReason})`,
    o.model === "6dof" ? "re-inflates when the wind is back on the front" : "");
  else if (o.deepStall) R = msg("warning", "deep-stall", "Deep stall", "depower to recover");
  else if (o.stalled) R = msg("warning", "stall", "Stall");
  else if (o.overload) R = msg("warning", "overload", `Overload, ${(100 * o.T / Tmax).toFixed(0)} %`,
    easy ? "fly higher or less crosswind" : "depower or fly less crosswind");
  else if (o.phase === "out" && o.L > Lmax - MAX_LENGTH_WARN) R = msg("caution", "nearly-out", "Tether nearly out", `hold ${keycap("Space")}`);
  else if (o.overspeed && (more || !easy)) R = msg("caution", "overspeed", "Drum overspeed", "depower or fly less crosswind");   // Hard: it strikes
  else if (!o.taut) R = msg("caution", "slack", "Tether slack", "ease the turn or reel in faster");
  else if (o.sideslip && more) R = msg("caution", "sideslip", `Sideslip ${Math.abs(o.betaDeg).toFixed(0)}°`, "steer back");
  return { L, R };
}
const higher = (a, b) => (!b || (a && PRIO[a.kind] >= PRIO[b.kind])) ? a : b;   // ties: a wins
function updateMessages(o, dt) {
  msgClock += dt;
  let L = null, R = null;
  if (!inMenu && !run.over && !o.crashed && !paused) {   // crashed and paused keep their own sign
    const live = liveMessages(o);
    // left: a prompt beats a result
    L = live.L || events.L;
    // right: a caution waits CAUTION_DELAY; the higher kind wins, an event wins a tie
    if (!live.R || live.R.key !== rightPend.key) rightPend = { key: live.R ? live.R.key : null, since: msgClock };
    const ready = live.R && (live.R.kind === "warning" || msgClock - rightPend.since >= CAUTION_DELAY) ? live.R : null;
    R = higher(events.R, ready);
    // hold what is shown for RIGHT_HOLD, unless something higher comes
    const s = shown.R;
    if (s && (!R || R.key !== s.key) && msgClock < s.until && (!R || PRIO[R.kind] <= PRIO[s.kind])) R = s;
  }
  // events count down only while on screen
  for (const side of ["L", "R"]) {
    const m = side === "L" ? L : R;
    if (events[side] && m && m.key === events[side].key) { events[side].left -= dt; if (events[side].left <= 0) events[side] = null; }
  }
  R = R && { ...R, until: shown.R && shown.R.key === R.key ? shown.R.until : msgClock + RIGHT_HOLD };
  setSide("L", L); setSide("R", R);
  msgLine.style.display = L || R ? "" : "none";
  msgLine.className = L && R ? "both" : L ? "left" : R ? "right" : "";
  document.body.classList.toggle("msg-on", !!(L || R));
}
function setSide(side, m) {
  const el = side === "L" ? msgL : msgR;
  shown[side] = m;
  if (!m) return;                                      // keep the old text while it slides away
  const cls = m.kind === "result" ? "result" : m.kind;
  if (el.dataset.kind !== cls) { el.className = cls; el.dataset.kind = cls; }
  if (el.dataset.html !== m.html) { el.innerHTML = m.html; el.dataset.html = m.html; }
}
// the tether lengths where the optimum (or the fallback) switches phase
function switchLengths() { return sim.switchLengths(); }
// the "Autopilot" tag after the phase word on the strip: only while it flies the kite
const autopilotEl = document.getElementById("ap-tag");
function updateAutopilotSign(o) {
  const on = autopilot && !inMenu && !run.over && !o.crashed && o.broken === null;
  autopilotEl.style.display = on ? "" : "none";
}
// The status strip (06): readouts along the bottom. Each field is built once;
// each frame only its number changes. Left: what the kite does now; right:
// how well you are doing.
const stripEl = document.getElementById("strip");
function readout(label, unit, width, right) {
  const el = document.createElement("div");
  el.className = "ro";
  el.innerHTML = `<span class="lab">${label}</span><span class="f" style="min-width:${width}px"><span class="in"><b></b>` +
                 (unit ? `<span class="u">${unit}</span>` : "") + `</span></span>`;
  stripEl.insertBefore(el, right ? null : stripEl.querySelector(".gap"));
  const num = el.querySelector("b");
  let shown = null;
  return {
    el,
    set(text) { if (text !== shown) { num.textContent = text; shown = text; } },   // touch the page only on a change
    show(on) { el.style.display = on ? "" : "none"; },
  };
}
// a field with no number: label and an empty field, filled by the caller
function stripField(label, cls, right) {
  const el = document.createElement("div");
  el.className = "ro";
  el.innerHTML = `<span class="lab">${label}</span><span class="f ${cls}"></span>`;
  stripEl.insertBefore(el, right ? null : stripEl.querySelector(".gap"));
  return { el, f: el.querySelector(".f"), show(on) { el.style.display = on ? "" : "none"; } };
}
const roPower = readout("Power", "kW", 104);
// "cycle 6.1" after Power, from layer 2: this cycle's mean power so far [kW]
const cycEl = document.createElement("span");
cycEl.className = "cyc"; cycEl.innerHTML = "cycle <b></b>";
stripEl.insertBefore(cycEl, stripEl.querySelector(".gap"));
const cycNum = cycEl.querySelector("b");
// Tension meter: the bar from 0 to 125 % of the rating, ink up to 80 %, amber to
// 100 %, red above. Chasing the optimum, a magenta line under it around the
// optimum's tension for this phase. From layer 2 the tension in kN after it.
const TENSION_TOP = 1.25, OPT_BAND = 0.075;            // [x rating] scale end; the optimum's line is +-7.5 % of the rating
const roTension = stripField("Tension", "meter");
const tensionBar = makeBar(128, { lo: 0, hi: TENSION_TOP, amber: 0.8, red: 1 });
roTension.f.innerHTML = `<span class="in" style="display:none"><b></b><span class="u">kN</span></span>`;
roTension.f.prepend(tensionBar.svg);
const tensionNum = roTension.f.querySelector(".in"), tensionNumB = tensionNum.querySelector("b");
function updateTension(o) {
  const Tmax = DATA.tether.force_max;
  tensionBar.set(Math.max(o.T, 0) / Tmax);
  let k = null;                                        // the optimum's tension for this phase, chasing the optimum only
  if (sim.optimum && runLength > 0 && !o.launching && o.broken === null)
    k = sim.optimum.at(o.phase === "out" ? "reel_out_tension" : "reel_in_tension", sim.cmd.windRef) / Tmax;
  tensionBar.band(k === null ? null : k - OPT_BAND, k + OPT_BAND);
  const more = infoLayer >= 2;
  tensionNum.style.display = more ? "" : "none";
  if (more) { const t = (o.T / 1000).toFixed(1); if (tensionNumB.textContent !== t) tensionNumB.textContent = t; }
}
// Hard, layer 1: a small depower bar (no number), so a Hard pilot is not blind
// here; marks at the optimum's reel-out (solid) and reel-in (hollow) settings
const roDepower = stripField("Depower", "meter");
const [DEPOWER_LO, DEPOWER_HI] = DATA.controls.depower_range;   // [m] power-tape length: more is more depowered
const depowerStripBar = makeBar(84, { lo: DEPOWER_LO, hi: DEPOWER_HI });
roDepower.f.append(depowerStripBar.svg);
const roOpt = readout("Optimum", "%", 70, true),
      roEnergy = readout("Energy", "Wh", 92, true), roTime = readout("Time", "", 74, true);
// Strikes (Hard): three squares, red when used. Also shown if a strike happens in
// another mode (an overspeed strikes in Easy too).
const roStrikes = stripField("Strikes", "pips", true);
roStrikes.f.innerHTML = "<i></i>".repeat(STRIKES_MAX);
const pipEls = [...roStrikes.f.querySelectorAll("i")];
let pipsShown = -1;
function updateStrikes() {
  roStrikes.show(runLength > 0 && (mode === "hard" || run.strikes > 0));
  if (run.strikes !== pipsShown) { pipEls.forEach((p, i) => p.classList.toggle("used", i < run.strikes)); pipsShown = run.strikes; }
}
function updateStrip(o) {
  const P = o.power / 1000;
  roPower.set((P < -0.05 ? "−" : "") + Math.abs(P).toFixed(1));   // a real minus sign, and no "−0.0"
  updateTension(o);
  updateStrikes();
  // Live, every frame: the counted cycles plus the open one so far (a cycle that
  // ends not counted drops out again). Optimum: that energy over the optimum's
  // reference energy, which grows at the optimum's own phase powers over the same
  // cycles (updateRun), so it does not spike in reel-out.
  const cy = o.cycle, E = cy.energyValid + (cy.open ? o.energy - cy.eStart : 0);   // [J]
  const ref = run.refValid + (cy.open ? run.refOpen : 0), Po = optPower();
  roOpt.show(!PLANE);                                    // the aircraft have no optimum
  // "–" before the first cycle, without an optimum at this wind, or while the
  // reference is still small (under 5 s of the optimum's mean power; an early
  // reel-in can take it near zero)
  roOpt.set(Po && ref > 5 * Po ? signed(100 * E / ref, 0) : "–");
  const timed = runLength > 0;                           // free flight: no energy score, no clock
  roEnergy.show(timed); roTime.show(timed);
  if (timed) { roEnergy.set(signed(E / 3600, 0)); roTime.set(fmtTime(runLength - o.t)); }
}
// a number with a real minus sign and no "−0"
function signed(x, digits) { const s = Math.abs(x).toFixed(digits); return (x < 0 && +s !== 0 ? "−" : "") + s; }
// The phase indicator on the strip: the word, + (reel-out) or − (reel-in), and
// the ring's gap turning clockwise on reel-out, anticlockwise on reel-in, at one
// turn per 2 s whatever the frame rate. Still while paused and with reduced motion.
const ringGap = document.getElementById("ring-gap"), ringPlus = document.getElementById("ring-plus"),
      phaseWord = document.getElementById("phase-word");
const RING_SPEED = 180;                                // [deg/s]
const reducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
let ringAngle = -90;                                   // [deg] the gap's angle; SVG angles turn clockwise (y points down)
function updatePhaseRing(o, dt) {
  const out = o.launching || o.phase === "out";        // launching: the tether pays out
  const word = o.broken !== null ? "Tether broken" : o.launching ? "Launch" : out ? "Reel-out" : "Reel-in";
  if (phaseWord.textContent !== word) phaseWord.textContent = word;
  ringPlus.style.display = out ? "" : "none";
  if (reducedMotion || o.broken !== null) return;
  ringAngle = (ringAngle + (out ? 1 : -1) * RING_SPEED * dt) % 360;   // angle += direction x speed x time
  ringGap.setAttribute("transform", `rotate(${ringAngle.toFixed(1)} 16 16)`);
}
// ---------------- layer 2 (06, "B2") ----------------
// No panels: each item is a see-through row with a dark label; numbers and bars
// sit in solid white boxes (number boxes 72 px). Kite top left: position view,
// Elevation, Azimuth, Height, Depower, Steering, Wind at kite. Ground station
// under the drum inset (as wide as its frame): Reel speed, Tether.
const l2Kite = document.getElementById("l2kite"), l2Gs = document.getElementById("l2gs");
const L2_BAR_W = 122;                                  // [px] 232 column - row padding and lines - 72 number box - gaps and box padding
function l2Row(parent, cls, html) {
  const el = document.createElement("div");
  el.className = "l2r " + cls; el.innerHTML = html; parent.appendChild(el);
  let on = true;
  return { el, show(v) { if (v !== on) { el.style.display = v ? "" : "none"; on = v; } } };
}
const l2NumBox = (unit) => `<span class="bx n"><span class="in"><b></b>${unit ? `<span class="u">${unit}</span>` : ""}</span></span>`;
function l2Setter(el) {
  const b = el.querySelector("b");
  return (text) => { if (b.textContent !== text) b.textContent = text; };
}
// a number row: label left, number box right
function l2Num(parent, label, unit) {
  const r = l2Row(parent, "num", `<span class="lab">${label}</span>${l2NumBox(unit)}`);
  return { ...r, set: l2Setter(r.el) };
}
// a bar row: label above, the bar box and the number box under it
function l2Bar(parent, label, unit, opts) {
  const r = l2Row(parent, "bar", `<span class="lab">${label}</span><div class="bb"><span class="bx b"></span>${l2NumBox(unit)}</div>`);
  const bar = makeBar(L2_BAR_W, opts);
  r.el.querySelector(".bx.b").appendChild(bar.svg);
  return { ...r, bar, set: l2Setter(r.el) };
}
// a text row (the aircraft's surfaces, the model's notes)
function l2Text(parent) {
  const r = l2Row(parent, "txt", "");
  return { ...r, set(html) { if (r.el.dataset.html !== html) { r.el.innerHTML = html; r.el.dataset.html = html; } } };
}
// Kite position (P1): the half dome of the wind window seen from the ground
// station looking downwind (orthographic), grid every 15°; the kite as a dot
// with a fading trail of the last 3 s; the optimum's figure-eight dashed magenta.
const DOME_R = 80, DOME_W = 2 * DOME_R + 8, DOME_H = DOME_R + 6, DOME_CX = DOME_W / 2, DOME_CY = DOME_R + 3;
// elevation and azimuth [deg] to the picture; +azimuth (+y) is on the left, as seen from behind the station
function domeXY(el, az) {
  const e = el * DEG, a = az * DEG;
  return [DOME_CX - DOME_R * Math.cos(e) * Math.sin(a), DOME_CY - DOME_R * Math.sin(e)];
}
const ptsText = (pts) => pts.map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`).join(" ");
const TRAIL_T = 3, TRAIL_DT = 0.05, TRAIL_PARTS = 6;   // [s] trail length, sample step; drawn in parts of rising opacity
const domeRow = l2Row(l2Kite, "pos", (() => {
  let g = `<path class="rim" d="M${DOME_CX - DOME_R},${DOME_CY} A${DOME_R},${DOME_R} 0 0 1 ${DOME_CX + DOME_R},${DOME_CY} Z"/>`;
  for (let el = 15; el < 90; el += 15) g += `<polyline class="grid" points="${ptsText([domeXY(el, -90), domeXY(el, 90)])}"/>`;
  for (let az = -75; az <= 75; az += 15) {
    const pts = []; for (let el = 0; el <= 90; el += 5) pts.push(domeXY(el, az));
    g += `<polyline class="grid" points="${ptsText(pts)}"/>`;
  }
  g += `<g class="opt-path"></g>`;
  for (let i = 0; i < TRAIL_PARTS; i++) g += `<polyline class="trail" style="opacity:${((i + 1) / TRAIL_PARTS * 0.8).toFixed(2)}"/>`;
  g += `<circle class="dot" r="3.5" fill="var(--b-ink)"/>`;
  return `<svg class="dome" width="${DOME_W}" height="${DOME_H}" viewBox="0 0 ${DOME_W} ${DOME_H}">${g}</svg>`;
})());
const domeOpt = domeRow.el.querySelector(".opt-path"), domeTrail = [...domeRow.el.querySelectorAll(".trail")],
      domeDot = domeRow.el.querySelector(".dot");
let domeOptK = null, domePts = [], domePtsT = -1;
function updateDome(o) {
  // the optimum's figure-eight (its reel-out part), at the wind; redrawn when the wind's table row changes
  const k = GHOSTS.length && !PLANE ? ghostWindIndex(sim.cmd.windRef) : null;
  if (k !== domeOptK) {
    let html = "";
    if (k !== null) {
      const g = GHOSTS[k], runs = [];
      let cur = null;
      for (let i = 0; i < g.out.length; i++) {
        if (!g.out[i]) { cur = null; continue; }
        const [x, y, z] = g.xyz.slice(3 * i, 3 * i + 3), r = Math.hypot(x, y, z);
        if (!cur) runs.push(cur = []);
        cur.push(domeXY(Math.asin(z / r) / DEG, Math.atan2(y, x) / DEG));
      }
      html = runs.map((p) => `<polyline class="opt" points="${ptsText(p)}"/>`).join("");
    }
    domeOpt.innerHTML = html; domeOptK = k;
  }
  // the trail: a sample every TRAIL_DT of flight time, the last TRAIL_T seconds
  if (o.t < domePtsT) domePts = [];                    // a new flight
  if (!domePts.length || o.t - domePtsT >= TRAIL_DT) {
    domePts.push(domeXY(o.elevation, o.azimuth)); domePtsT = o.t;
    if (domePts.length > TRAIL_T / TRAIL_DT + 1) domePts.shift();
    const n = Math.ceil((domePts.length - 1) / TRAIL_PARTS);
    domeTrail.forEach((pl, i) => {                     // oldest part first (faintest); parts share their end points
      const part = domePts.slice(i * n, (i + 1) * n + 1);
      pl.setAttribute("points", part.length > 1 ? ptsText(part) : "");
    });
  }
  const [x, y] = domeXY(o.elevation, o.azimuth);
  domeDot.setAttribute("cx", x.toFixed(1)); domeDot.setAttribute("cy", y.toFixed(1));
}
const [STEER_LO, STEER_HI] = DATA.controls.steering_range;
const l2El = l2Num(l2Kite, "Elevation", "°"), l2Az = l2Num(l2Kite, "Azimuth", "°"), l2Height = l2Num(l2Kite, "Height", "m");
const l2Depower = l2Bar(l2Kite, "Depower", "m", { lo: DEPOWER_LO, hi: DEPOWER_HI });
const l2Steer = l2Bar(l2Kite, "Steering", "", { lo: STEER_LO, hi: STEER_HI, zero: 0 });
const l2Turn = l2Num(l2Kite, "Turn rate", "°/s");      // the aircraft, instead of steering
const l2Surf = l2Text(l2Kite);                         // the aircraft: control surfaces (also Hard at layer 1)
const l2Wind = l2Num(l2Kite, "Wind at kite", "m/s");
const l2Note = l2Text(l2Kite);                         // the model's notes (turn limited, past the data)
// ground station: reel speed centred on zero, red past the top reel-out speed;
// tether from TETHER_LO to the end of the drum, amber where "Tether nearly out" warns
const TETHER_LO = Math.round(0.35 * DATA.tether.length_max / 10) * 10;   // [m] 150 for the V3's 415 m
const l2Reel = l2Bar(l2Gs, "Reel speed", "m/s", { lo: -WINCH_BAR_TOP, hi: WINCH_BAR_TOP, zero: 0, red: DATA.winch.speed_max });
const l2Tether = l2Bar(l2Gs, "Tether", "m", { lo: TETHER_LO, hi: DATA.tether.length_max, amber: DATA.tether.length_max - MAX_LENGTH_WARN });
const signedFix = (x, d) => (x > 0 && +x.toFixed(d) !== 0 ? "+" : "") + signed(x, d);   // "+2.6", "−13", "0.00"
function updateLayer2(o) {
  const more = infoLayer >= 2 && !inMenu, hard = mode === "hard", chase = runLength > 0, pump = sim.cmd.pump;
  // kite column
  domeRow.show(more); l2El.show(more); l2Az.show(more); l2Height.show(more); l2Wind.show(more);
  if (more) {
    updateDome(o);
    l2El.set(o.elevation.toFixed(0)); l2Az.set(signedFix(o.azimuth, 0)); l2Height.set(o.height.toFixed(0));
    l2Wind.set(o.vw.toFixed(1));
  }
  const depower = more && !PLANE && mode !== "easy";   // Hard and the autopilot (in Easy it only jumps between two settings)
  l2Depower.show(depower);
  if (depower) {
    l2Depower.bar.set(o.up); l2Depower.bar.out(pump.upOut); l2Depower.bar.in(pump.upIn);
    l2Depower.set(o.up.toFixed(2));
  }
  l2Steer.show(more && !PLANE); l2Turn.show(more && !!PLANE);
  if (more && !PLANE) { l2Steer.bar.set(o.us); l2Steer.set(signedFix(o.us, 2)); }
  if (more && PLANE) l2Turn.set(signedFix(o.turnRate / DEG, 0));
  const surf = !!o.surf && (more || hard);
  l2Surf.show(surf);
  if (surf) l2Surf.set(`ail <span>${fmtAil(o.surf[0]).trim()}</span>  elev <span>${(o.surf[1] * 57.3).toFixed(1)}°</span>  rud <span>${(o.surf[2] * 57.3).toFixed(1)}°</span>`);
  const note = o.saturated ? "Turn limited by lift"
    : o.pastData ? `α ${o.alphaWingDeg.toFixed(0)}° past the ${PLANE_TEXT.short} data`
    : !o.alphaValid ? `Outside ${MODEL === "rom" ? "ROM validity" : "the tables' range"}` : "";
  l2Note.show(more && !!note);
  if (more && note) l2Note.set(note);
  l2Kite.style.display = more || surf ? "" : "none";
  // ground station, under the drum inset (or under its "Drum [I]" tab when hidden);
  // the old details panel (layer 3) sits there for now, so they hide for it
  const gs = more && !detailsOn;
  l2Gs.style.display = gs ? "" : "none";
  if (gs) {
    const top = insetView >= 0 ? INSET_M + INSET_TAB + INSET_FRAME + Math.round(INSET_H * insetScale()) + 3 + 1 + 6 : INSET_M + INSET_TAB + 6;
    if (l2Gs.dataset.top !== String(top)) { l2Gs.style.top = top + "px"; l2Gs.dataset.top = top; }
    l2Reel.bar.set(o.vWinch); l2Reel.set(signedFix(o.vWinch, 1));
    const [lIn, lOut] = switchLengths();
    l2Tether.bar.set(o.L); l2Tether.bar.band(chase ? lIn : null, lOut); l2Tether.set(o.L.toFixed(0));
  }
  // the strip: "cycle" (this cycle's mean power so far) and the tension in kN from layer 2; Hard's depower at layer 1
  const cy = o.cycle, cycAvg = cy.open ? (o.energy - cy.eStart) / Math.max(o.t - cy.tStart, 1e-6) : null;
  cycEl.style.display = more ? "" : "none";
  if (more) { const t = cycAvg === null ? "–" : signed(cycAvg / 1000, 1); if (cycNum.textContent !== t) cycNum.textContent = t; }
  const stripDepower = infoLayer === 1 && hard && !PLANE;
  roDepower.show(stripDepower);
  if (stripDepower) { depowerStripBar.set(o.up); depowerStripBar.out(pump.upOut); depowerStripBar.in(pump.upIn); }
}
// ---------------- layer 3: the sidebar's tabs (06 steps 20 to 24) ----------------
// Built once; only the visible tab redraws, about ten times a second: its plots
// as fresh SVG, its numbers and settings in place (so a click never lands on a
// node that is being replaced).
const C3 = { ink: "#1a1d21", mag: "#c0399a", red: "#d6332b", amb: "#f2b233", lab: "#5a616b",
             grid: "#e6e9ec", grey: "#b5bbc2", axis: "#9aa1aa" };
const PW = 350;                                        // [px] every plot as wide as the text column
const ptsOf = (pts, X, Y) => pts.map(([a, b]) => `${X(a).toFixed(1)},${Y(b).toFixed(1)}`).join(" ");
const axText = (x, y, s, anchor = "middle", style = "") => `<text class="ax" x="${(+x).toFixed(1)}" y="${(+y).toFixed(1)}" text-anchor="${anchor}"${style ? ` style="${style}"` : ""}>${s}</text>`;
const minus = (s) => String(s).replace(/^-/, "−");
function niceStep(range, n) { const r = range / n, e = 10 ** Math.floor(Math.log10(r)); return [1, 2, 2.5, 5, 10].map((k) => k * e).find((k) => k >= r); }
const subscr = (c, i) => `${c}<tspan baseline-shift="sub" font-size="9">${i}</tspan>`;

// The recorder: every frame, at any layer. The current cycle's samples every 0.1 s
// (time in the cycle, reel speed, tension at the ground, tether length, power) and
// the previous cycle's; at a cycle's end its numbers, and a bar if it counted.
const REC_DT = 0.1, REC_MAX = 3000;                    // [s], samples (free flight with no cycles: the last 5 min)
const rec = { ref: null, cur: [], prev: [], curIsCycle: false, tStart: null, t0: 0, sampleT: -Infinity, lastT: -Infinity, closed: 0, last: null, bars: [] };
function recordCycle(o) {
  const cy = o.cycle;
  if (!cy) return;
  if (cy !== rec.ref || o.t < rec.lastT)               // a new flight
    Object.assign(rec, { ref: cy, cur: [], prev: [], curIsCycle: false, tStart: null, t0: o.t, sampleT: -Infinity, closed: cy.closed, last: null, bars: [] });
  rec.lastT = o.t;
  if (cy.closed > rec.closed) {                        // a cycle ended
    rec.closed = cy.closed;
    const c = cy.last, gen = c.energy / Math.max(1 - c.reelInCost, 1e-9);   // E = E_out (1 - reel-in cost)
    rec.last = { gen, con: c.energy - gen, net: c.energy, eff: gen > 0 ? c.energy / gen : null, time: c.time };
    if (c.valid) rec.bars.push(c.power);
  }
  const t0 = cy.open ? cy.tStart : null;
  if (t0 !== rec.tStart) {                             // a cycle opened: the trace starts over (the climb before the first is dropped)
    if (rec.curIsCycle) rec.prev = rec.cur;
    rec.cur = []; rec.curIsCycle = t0 !== null; rec.tStart = t0; rec.t0 = o.t; rec.sampleT = -Infinity;
  }
  if (o.broken === null && o.t - rec.sampleT >= REC_DT) {
    rec.cur.push([o.t - (t0 ?? rec.t0), o.vWinch, o.Tground, o.L, o.power]); rec.sampleT = o.t;
    if (rec.cur.length > REC_MAX) rec.cur.shift();
  }
}

// markup helpers
const numBox = (k, unit) => `<span class="nb"><span class="in"><b data-k="${k}"></b>${unit ? `<span class="u">${unit}</span>` : ""}</span></span>`;
const pair = (l1, k1, u1, l2, k2, u2) => `<div class="pair"><span class="lab">${l1}</span>${numBox(k1, u1)}${l2 ? `<span class="lab">${l2}</span>${numBox(k2, u2)}` : ""}</div>`;
const segs = (key, opts) => `<span class="sg" data-seg="${key}">${opts.map(([v, t]) => `<button class="so" data-act="${key}" data-v="${v}">${t}</button>`).join("")}</span>`;
const stepper = (key) => `<span class="stp" data-stp="${key}"><button data-act="${key}" data-v="-1">−</button><span data-k="${key}"></span><button data-act="${key}" data-v="1">+</button></span>`;
const srow = (label, keysList, ctrl) => `<div class="srow"><span>${label}</span>${keysList.map(keycap).join("")}${ctrl}</div>`;
const swatch = (c) => `<span class="sw" style="background:${c}"></span>`;
const toggles = (key) => `<span class="sg"><button class="so on" data-act="${key}" data-v="last">${swatch(C3.grey)}Last cycle</button><button class="so on" data-act="${key}" data-v="cur">${swatch(C3.ink)}Current cycle</button></span>`;
const plotBox = (k, style = "") => `<div class="plot" data-p="${k}"${style ? ` style="${style}"` : ""}></div>`;
const secOf = (t) => sideEl.querySelector(`section[data-tab="${t}"]`);
secOf("winch").innerHTML = `<h3>Winch</h3>
  <div class="sub"><span>Tension over reel speed</span>${toggles("tw")}</div>${plotBox("winch")}
  <div class="sub"><span>Tether length</span></div>${plotBox("tether")}
  <div class="sh">Settings</div><div class="sbox">
    ${srow("Reel-out curve", ["W", "S"], stepper("out"))}
    ${PLANE ? "" : srow("Reel-in", ["V"], segs("inmode", [["force", "force"], ["speed", "speed"]]))}
    ${srow("Reel-in level", ["W", "S"], stepper("in"))}</div>`;
secOf("kite").innerHTML = `<h3>Aerodynamics</h3>
  ${PLANE ? "" : `<div class="sub"><span>Polar</span><span class="sg" data-seg="phase"><span class="so" data-v="out">reel-out</span><span class="so" data-v="in">reel-in</span></span></div>${plotBox("polar")}`}
  ${pair("α", "alpha", "°", "L/D", "ld", "")}${pair("C<sub>L</sub>", "cl", "", "C<sub>D</sub>", "cd", "")}
  <h3>Attitude</h3>
  <div class="bpair"><span class="lab">Sideslip β</span><span class="bx" data-bar="beta"></span>${numBox("beta", "°")}</div>
  ${pair("Roll", "roll", "°", "Turn", "turn", "°/s")}
  <h3>Speeds and tether</h3>
  ${pair("Kite", "vkite", "m/s", "Apparent", "va", "m/s")}${pair("Ground end", "tground", "kN", "Sag", "sag", "m")}
  ${PLANE ? "" : `<div class="sh">Settings</div><div class="sbox">${srow("KCU speed", ["K"], segs("kcu", [["1", "×1"], ["3", "×3"]]))}</div>`}`;
secOf("cycle").innerHTML = `<h3>Power</h3>
  <div class="sub"><span></span>${toggles("tp")}</div>${plotBox("power")}
  <div class="tbl"><span></span><span class="hd">Current</span><span class="hd">Last</span>
    ${[["Generated", "gen", "Wh"], ["Consumed", "con", "Wh"], ["Net", "net", "Wh"], ["Pumping efficiency", "eff", "%"], ["Time", "time", "s"]]
      .map(([l, k, u]) => `<span class="lab">${l}</span>${numBox(k + "C", u)}${numBox(k + "L", u)}`).join("")}</div>
  <h3>Current run</h3>
  <div class="sub"><span>Mean power per cycle</span></div>${plotBox("bars")}`;
secOf("wind").innerHTML = `<h3>Wind</h3>
  <div class="sub"><span>Speed over height</span></div>${plotBox("wind")}
  ${pair("At kite", "vw", "m/s", "Kite height", "zk", "m")}
  <div class="sh">Settings</div><div class="sbox">${srow("Speed", ["−", "+"], stepper("wind"))}
    <div class="snote">Measured at ${WIND_HREF} m. Fixed in a timed run.</div></div>`;
secOf("view").innerHTML = `<div class="sh" style="margin-top:14px">View</div><div class="sbox">
    ${srow("Camera", ["C"], segs("cam", [["0", "pilot"], ["1", "wide"], ["2", "chase"], ["3", "orbit"]]))}
    ${srow("Drum view", ["I"], segs("drum", [["on", "on"], ["off", "off"]]))}
    ${srow("Info layer", ["L"], segs("layer", [["1", "1"], ["2", "2"], ["3", "3"]]))}</div>`;
const sideVals = new Map([...sideEl.querySelectorAll("[data-k]")].map((e) => [e.dataset.k, e]));
const sidePlots = new Map([...sideEl.querySelectorAll("[data-p]")].map((e) => [e.dataset.p, e]));
function put(k, text) { const e = sideVals.get(k); if (e && e.textContent !== text) e.textContent = text; }
function setSeg(key, v) { const g = sideEl.querySelector(`[data-seg="${key}"]`); if (g) g.querySelectorAll(".so").forEach((b) => b.classList.toggle("on", b.dataset.v === String(v))); }
function plot(k, svg) { const e = sidePlots.get(k); if (e) e.innerHTML = svg; }
const show3 = { tw: { last: true, cur: true }, tp: { last: true, cur: true } };   // the plots' Last / Current toggles

// the settings: the same actions as the keys
function scaleWinch(phase, dir) {
  const pump = sim.cmd.pump, k = dir > 0 ? 1.1 : 1 / 1.1;
  if (phase === "out") pump.scaleOut = Math.min(Math.max(pump.scaleOut * k, 0.5), 2);   // more tension at a given reel speed
  else pump.scaleIn = Math.min(Math.max(pump.scaleIn * k, 0.5), 2);
}
function changeWind(dir, key) {
  if (runLength > 0) { keyNote(key, "Wind fixed in a timed run"); return; }
  sim.cmd.windRef = Math.min(Math.max(sim.cmd.windRef + dir, 2), 20);
}
function setCam(i) { camMode = i; orbit.enabled = CAM_MODES[camMode] === "orbit"; firstFrame = true; orbitInit = false; }
sideEl.addEventListener("mousedown", (e) => { if (e.target.closest("button")) e.preventDefault(); });   // no focus, or Space would press it
sideEl.addEventListener("click", (e) => {
  const b = e.target.closest("[data-act]");
  if (!b) return;
  const v = b.dataset.v, pump = sim.cmd.pump, act = b.dataset.act;
  switch (act) {
    case "tw": case "tp": show3[act][v] = !show3[act][v]; b.classList.toggle("on", show3[act][v]); break;
    case "out": scaleWinch("out", +v); break;
    case "in": scaleWinch("in", +v); break;
    case "inmode": pump.inMode = v; break;
    case "kcu": sim.cmd.rateScale = +v; break;
    case "wind": changeWind(+v, +v > 0 ? "+" : "−"); break;
    case "cam": setCam(+v); break;
    case "drum": insetView = v === "on" ? 0 : -1; if (insetView < 0) insetBig = false; break;
    case "layer": setLayer(+v); break;
  }
  sideDrawn = 0;                                       // show the change now
});

// Winch: tension at the ground over reel speed, the auto winch's laws at the set
// wind (physics.js winchLaw): the reel-out curve (ink), the optimum's (dashed
// magenta) with its two operating points, the reel-in setpoint (grey), the
// rating and top speed (dashed red); the last cycle as a grey loop, this one as
// a trail to the operating point.
function drawWinch(o) {
  const law = sim.winchLaw(), Fmax = DATA.tether.force_max, vmax = DATA.winch.speed_max;
  const Fcap = Math.min(Fmax, sim.cmd.pump.forceMaxOut ?? Infinity), Fmin = law.forceMin;
  const W = PW, H = 196, L = 30, R = 10, T = 10, B = 20;
  const vLo = DATA.winch.speed_min, vHi = WINCH_BAR_TOP, Thi = 1.25 * Fmax;
  const X = (v) => L + (W - L - R) * (Math.min(Math.max(v, vLo), vHi) - vLo) / (vHi - vLo);
  const Y = (t) => H - B - (H - B - T) * Math.min(Math.max(t, 0), Thi) / Thi;
  const curve = (f) => { const a = [[vLo, Fmin]]; for (let i = 0; i <= 40; i++) { const t = Fmin + (Fcap - Fmin) * i / 40; a.push([f(t), t]); } a.push([vHi, Fcap]); return a; };
  let g = "";
  const vStep = vHi - vLo > 30 ? 10 : 4, tStep = niceStep(Thi, 4);
  for (let v = Math.ceil(vLo / vStep) * vStep; v <= vHi; v += vStep)
    g += `<line x1="${X(v)}" x2="${X(v)}" y1="${T}" y2="${H - B}" stroke="${v === 0 ? C3.axis : C3.grid}"/>` + axText(X(v), H - 6, minus(v));
  for (let t = 0; t <= Thi; t += tStep)
    g += `<line x1="${L}" x2="${W - R}" y1="${Y(t)}" y2="${Y(t)}" stroke="${C3.grid}"/>` + axText(L - 5, Y(t) + 4, +(t / 1000).toFixed(1), "end");
  g += `<line x1="${L}" x2="${W - R}" y1="${Y(Fmax)}" y2="${Y(Fmax)}" stroke="${C3.red}" stroke-dasharray="4 3"/>` + axText(L + 4, Y(Fmax) - 4, "rating", "start", `fill:${C3.red}`) +
       `<line x1="${X(vmax)}" x2="${X(vmax)}" y1="${T}" y2="${H - B}" stroke="${C3.red}" stroke-dasharray="4 3"/>` + axText(X(vmax) - 4, H - B - 6, "top speed", "end", `fill:${C3.red}`);
  g += law.inMode === "speed"
    ? `<line x1="${X(-law.speedIn)}" x2="${X(-law.speedIn)}" y1="${T}" y2="${H - B}" stroke="#8a919a" stroke-width="1.5"/>`
    : `<line x1="${X(vLo)}" x2="${X(0)}" y1="${Y(law.forceIn)}" y2="${Y(law.forceIn)}" stroke="#8a919a" stroke-width="1.5"/>`;
  g += axText(X(vLo) + 6, law.inMode === "speed" ? T + 12 : Y(law.forceIn) - 5, "reel-in", "start", `fill:${C3.ink}`);
  if (sim.optimum) {
    g += `<polyline points="${ptsOf(curve(law.outOpt), X, Y)}" fill="none" stroke="${C3.mag}" stroke-width="1.3" stroke-dasharray="4 3"/>`;
    for (const p of [law.optOut, law.optIn]) if (p) g += `<circle cx="${X(p[0]).toFixed(1)}" cy="${Y(p[1]).toFixed(1)}" r="4" fill="#fff" stroke="${C3.mag}" stroke-width="1.3"/>`;
  }
  g += `<polyline points="${ptsOf(curve(law.out), X, Y)}" fill="none" stroke="${C3.ink}" stroke-width="2"/>` + axText(W - R - 2, Y(Fcap) - 5, "reel-out", "end", `fill:${C3.ink}`);
  const vt = (s) => s.map((p) => [p[1], p[2]]);
  if (show3.tw.last && rec.prev.length > 1) g += `<polyline points="${ptsOf(vt(rec.prev), X, Y)}" fill="none" stroke="${C3.grey}" stroke-width="1.5"/>`;
  if (show3.tw.cur && rec.cur.length > 1) g += `<polyline points="${ptsOf(vt(rec.cur), X, Y)}" fill="none" stroke="${C3.ink}" stroke-width="1" opacity="0.6"/>`;
  if (show3.tw.cur) g += `<circle cx="${X(o.vWinch).toFixed(1)}" cy="${Y(o.Tground).toFixed(1)}" r="4" fill="${C3.ink}"/>`;
  g += axText(L + 4, T + 12, "kN", "start") + axText(W - R - 2, H - B - 18, "m/s", "end");
  plot("winch", `<svg width="${W}" height="${H}">${g}</svg>`);
}
// Tether length over the cycle's time: last cycle grey, this one ink with a dot;
// the optimum's switch lengths dashed magenta
function drawTetherPlot(o) {
  const W = PW, H = 118, L = 34, R = 10, T = 8, B = 20;
  const [lIn, lOut] = switchLengths(), Ls = rec.cur.concat(rec.prev).map((p) => p[3]).concat([o.L, lIn, lOut]);
  const tEnd = (s) => s.length ? s[s.length - 1][0] : 0;
  const tHi = Math.max(80, Math.ceil(Math.max(tEnd(rec.cur), tEnd(rec.prev)) / 20) * 20);
  const step = niceStep(Math.max(...Ls) - Math.min(...Ls) + 40, 3);
  const lo = Math.floor((Math.min(...Ls) - 10) / step) * step, hi = Math.ceil((Math.max(...Ls) + 10) / step) * step;
  const X = (t) => L + (W - L - R) * Math.min(t, tHi) / tHi, Y = (l) => H - B - (H - B - T) * (l - lo) / (hi - lo);
  let g = "";
  for (let t = 0; t <= tHi; t += 20) g += `<line x1="${X(t)}" x2="${X(t)}" y1="${T}" y2="${H - B}" stroke="${C3.grid}"/>` + axText(X(t), H - 6, t);
  for (let l = lo; l <= hi; l += step) g += `<line x1="${L}" x2="${W - R}" y1="${Y(l)}" y2="${Y(l)}" stroke="${C3.grid}"/>` + axText(L - 5, Y(l) + 4, l, "end");
  const col = sim.optimum ? C3.mag : C3.lab, name = sim.optimum ? "optimum switch" : "switch";
  g += `<line x1="${L}" x2="${W - R}" y1="${Y(lOut).toFixed(1)}" y2="${Y(lOut).toFixed(1)}" stroke="${col}" stroke-dasharray="4 3"/>` + axText(W - R - 2, Y(lOut) - 4, `${name} ${lOut.toFixed(0)} m`, "end", `fill:${col}`) +
       `<line x1="${L}" x2="${W - R}" y1="${Y(lIn).toFixed(1)}" y2="${Y(lIn).toFixed(1)}" stroke="${col}" stroke-dasharray="4 3"/>` + axText(W - R - 2, Y(lIn) - 4, `${lIn.toFixed(0)} m`, "end", `fill:${col}`);
  const tl = (s) => s.map((p) => [p[0], p[3]]);
  if (rec.prev.length > 1) g += `<polyline points="${ptsOf(tl(rec.prev), X, Y)}" fill="none" stroke="${C3.grey}" stroke-width="1.5"/>`;
  if (rec.cur.length > 1) g += `<polyline points="${ptsOf(tl(rec.cur), X, Y)}" fill="none" stroke="${C3.ink}" stroke-width="2"/>`;
  if (rec.cur.length) { const p = rec.cur[rec.cur.length - 1]; g += `<circle cx="${X(p[0]).toFixed(1)}" cy="${Y(p[3]).toFixed(1)}" r="4" fill="${C3.ink}"/>`; }
  g += axText(L + 4, T + 12, "m", "start") + axText(W - R - 2, H - B - 4, "s", "end");
  plot("tether", `<svg width="${W}" height="${H}">${g}</svg>`);
}

// Kite: the C_L–C_D polar from the kite's reduced-order model (physics.js makeRom),
// at no steering. The phase you are in is the ink curve, at the depower now, with
// α marks; the other phase's setting is grey. Past the stall the curve is dashed
// red. The dot: the model at the α and depower now (the fields show the live
// values, which in the 6-DOF model sit a little off the curve), with a fading
// magenta trail of the last 2 s.
const POLAR = { cd: [0.08, 0.22], cl: [-0.2, 1.2] };
const ALPHA_STALL = DATA.rom ? DATA.rom.params.angle_of_attack_stall / DEG : 10;   // [deg]
let polarTrail = [], polarT = -Infinity;
function polarCurve(up) {
  const pts = [];
  for (let a = -6; a <= 16; a += 0.5) {
    const [cl, cd] = sim.rom.coefficients(a * DEG, up, 0);
    if (cd > POLAR.cd[1]) break;
    pts.push([a, cd, cl]);
  }
  return pts;
}
function drawPolar(o) {
  const W = PW, H = 150, L = 34, R = 10, T = 8, B = 22;
  const X = (cd) => L + (W - L - R) * (cd - POLAR.cd[0]) / (POLAR.cd[1] - POLAR.cd[0]);
  const Y = (cl) => H - B - (H - B - T) * (Math.min(Math.max(cl, POLAR.cl[0]), POLAR.cl[1]) - POLAR.cl[0]) / (POLAR.cl[1] - POLAR.cl[0]);
  const out = o.launching || o.phase !== "in", pump = sim.cmd.pump;
  setSeg("phase", out ? "out" : "in");
  let g = "";
  for (const d of [0.10, 0.14, 0.18, 0.22]) g += `<line x1="${X(d).toFixed(1)}" x2="${X(d).toFixed(1)}" y1="${T}" y2="${H - B}" stroke="${C3.grid}"/>` + axText(X(d), H - 7, d.toFixed(2));
  for (const c of [0, 0.4, 0.8, 1.2]) g += `<line x1="${L}" x2="${W - R}" y1="${Y(c).toFixed(1)}" y2="${Y(c).toFixed(1)}" stroke="${C3.grid}"/>` + axText(L - 5, Y(c) + 4, c, "end");
  const line = (pts, col, w, dash) => pts.length > 1 ? `<polyline points="${ptsOf(pts.map((p) => [p[1], p[2]]), X, Y)}" fill="none" stroke="${col}" stroke-width="${w}"${dash ? ` stroke-dasharray="${dash}"` : ""}/>` : "";
  const draw = (up, act) => {
    const pts = polarCurve(up), k = pts.findIndex((p) => p[0] > ALPHA_STALL), cut = k < 0 ? pts.length : k;
    const [cl, cd] = sim.rom.coefficients(ALPHA_STALL * DEG, up, 0), sp = [ALPHA_STALL, cd, cl];
    return line(pts.slice(0, cut).concat([sp]), act ? C3.ink : C3.grey, act ? 2 : 1.5) +
           line([sp].concat(pts.slice(cut)), act ? C3.red : "#e6a9a5", act ? 2 : 1.5, "4 3");
  };
  const upNow = o.up, upOther = out ? pump.upIn : pump.upOut;
  g += draw(upOther, false) + draw(upNow, true);
  for (const a of [-5, 0, 5, 10]) {                    // α marks on the ink curve
    const [cl, cd] = sim.rom.coefficients(a * DEG, upNow, 0);
    g += `<circle cx="${X(cd).toFixed(1)}" cy="${Y(cl).toFixed(1)}" r="2" fill="${C3.ink}"/>` + axText(X(cd) + (a < 10 ? 6 : 0), Y(cl) + (a < 10 ? 4 : 15), minus(a) + "°", a < 10 ? "start" : "middle");
  }
  const [cls, cds] = sim.rom.coefficients((ALPHA_STALL + 2) * DEG, upNow, 0);
  g += axText(Math.min(X(cds), W - R - 14), Y(cls) + 16, "stall", "middle", `fill:${C3.red}`);
  // the dot and its trail (sampled while the sim runs)
  const a = Math.min(Math.max(o.alphaWingDeg ?? o.alphaDeg, -6), 16), [cl, cd] = sim.rom.coefficients(a * DEG, upNow, 0);
  if (o.t < polarT) polarTrail = [];
  if (o.t - polarT >= 0.1) { polarTrail.push([cd, cl]); polarT = o.t; if (polarTrail.length > 20) polarTrail.shift(); }
  for (let i = 1; i < polarTrail.length; i++)
    g += `<line x1="${X(polarTrail[i - 1][0]).toFixed(1)}" y1="${Y(polarTrail[i - 1][1]).toFixed(1)}" x2="${X(polarTrail[i][0]).toFixed(1)}" y2="${Y(polarTrail[i][1]).toFixed(1)}" stroke="${C3.mag}" stroke-width="5" stroke-linecap="round" opacity="${(0.6 * i / polarTrail.length).toFixed(2)}"/>`;
  g += `<circle cx="${X(cd).toFixed(1)}" cy="${Y(cl).toFixed(1)}" r="5" fill="${C3.ink}" stroke="#fff" stroke-width="1.5"/>`;
  g += `<text class="ax" x="${L + 4}" y="${T + 12}">${subscr("C", "L")}</text><text class="ax" x="${W - R - 2}" y="${H - B - 5}" text-anchor="end">${subscr("C", "D")}</text>`;
  plot("polar", `<svg width="${W}" height="${H}">${g}</svg>`);
}
// Sideslip β: a centred bar (as every other bar), ±40°, amber past ±30°
const betaBar = makeBar(150, { lo: -40, hi: 40, zero: 0, amber: 30, amberLo: -30 });
sideEl.querySelector('[data-bar="beta"]').appendChild(betaBar.svg);

// Cycle: power over the cycle's time (last grey, this one ink with a dot), the
// optimum's mean power dashed magenta
function drawPower(o) {
  const W = PW, H = 150, L = 34, R = 10, T = 8, B = 20, Popt = optPower();
  const tEnd = (s) => s.length ? s[s.length - 1][0] : 0;
  const tHi = Math.max(60, Math.ceil(Math.max(tEnd(rec.cur), tEnd(rec.prev)) / 20) * 20);
  const ps = rec.cur.concat(rec.prev).map((p) => p[4]);
  let hi = Math.max(Popt ? 1.3 * Popt : 0, 1000, ...ps), lo = Math.min(0, ...ps);
  const step = niceStep(hi - lo, 4); hi = Math.ceil(hi / step) * step; lo = Math.floor(lo / step) * step;
  const X = (t) => L + (W - L - R) * Math.min(t, tHi) / tHi, Y = (p) => H - B - (H - B - T) * (Math.min(Math.max(p, lo), hi) - lo) / (hi - lo);
  let g = "";
  for (let t = 0; t <= tHi; t += tHi > 120 ? 40 : 20) g += `<line x1="${X(t)}" x2="${X(t)}" y1="${T}" y2="${H - B}" stroke="${C3.grid}"/>` + axText(X(t), H - 6, t);
  for (let p = lo; p <= hi + 1e-6; p += step) g += `<line x1="${L}" x2="${W - R}" y1="${Y(p)}" y2="${Y(p)}" stroke="${Math.abs(p) < 1e-6 ? C3.axis : C3.grid}"/>` + axText(L - 5, Y(p) + 4, minus(+(p / 1000).toFixed(1)), "end");
  if (Popt) g += `<line x1="${L}" x2="${W - R}" y1="${Y(Popt).toFixed(1)}" y2="${Y(Popt).toFixed(1)}" stroke="${C3.mag}" stroke-width="1.5" stroke-dasharray="4 3"/>` + axText(L + 4, Y(Popt) + 14, `optimum ${(Popt / 1000).toFixed(1)}`, "start", `fill:${C3.mag}`);
  const tp = (s) => s.map((p) => [p[0], p[4]]);
  if (show3.tp.last && rec.prev.length > 1) g += `<polyline points="${ptsOf(tp(rec.prev), X, Y)}" fill="none" stroke="${C3.grey}" stroke-width="1.6"/>`;
  if (show3.tp.cur && rec.cur.length > 1) {
    const p = rec.cur[rec.cur.length - 1];
    g += `<polyline points="${ptsOf(tp(rec.cur), X, Y)}" fill="none" stroke="${C3.ink}" stroke-width="2"/><circle cx="${X(p[0]).toFixed(1)}" cy="${Y(p[4]).toFixed(1)}" r="4" fill="${C3.ink}"/>`;
  }
  g += axText(L + 4, T + 12, "kW", "start") + axText(W - R - 2, H - B - 4, "s", "end");
  plot("power", `<svg width="${W}" height="${H}">${g}</svg>`);
}
// Current run: each counted cycle's mean power as a bar (the best in ink), the
// optimum's line, and the cycle in progress as a dashed bar that grows: its net
// energy so far over the last cycle's time (so it starts low, not high)
const BARS_MAX = 8;
function drawBars(o) {
  const W = PW, H = 120, L = 34, R = 10, T = 10, B = 20, Popt = optPower(), cy = o.cycle;
  const bars = rec.bars.slice(-BARS_MAX), first = rec.bars.length - bars.length + 1;
  const tRef = rec.last ? rec.last.time : sim.optimum ? sim.optimum.at("cycle_time", sim.cmd.windRef) : null;
  const now = cy && cy.open && tRef ? (o.energy - cy.eStart) / tRef : null;
  const best = Math.max(...rec.bars, -Infinity);
  let hi = Math.max(Popt ? 1.2 * Popt : 0, 1000, ...bars, now ?? 0), lo = Math.min(0, now ?? 0);
  const step = niceStep(hi - lo, 3); hi = Math.ceil(hi / step) * step; lo = Math.floor(lo / step) * step;
  const Y = (p) => H - B - (H - B - T) * (p - lo) / (hi - lo);
  const n = bars.length + (now !== null ? 1 : 0), slot = (W - L - R) / Math.max(n, 5), bw = Math.min(slot * 0.62, 34);
  const Xc = (i) => L + slot * (i + 0.5);
  let g = "";
  for (let p = lo; p <= hi + 1e-6; p += step) g += `<line x1="${L}" x2="${W - R}" y1="${Y(p)}" y2="${Y(p)}" stroke="${Math.abs(p) < 1e-6 ? C3.axis : C3.grid}"/>` + axText(L - 5, Y(p) + 4, minus(+(p / 1000).toFixed(1)), "end");
  const bar = (i, p, fill, dashed, label) => {
    const y0 = Y(Math.max(p, 0)), y1 = Y(Math.min(p, 0)), x = Xc(i) - bw / 2, tall = y1 - y0 > 18;
    return `<rect x="${x.toFixed(1)}" y="${y0.toFixed(1)}" width="${bw.toFixed(1)}" height="${Math.max(y1 - y0, 0.5).toFixed(1)}" fill="${fill}"${dashed ? ` stroke="${C3.ink}" stroke-width="1.3" stroke-dasharray="3 2"` : ""}/>` +
           axText(Xc(i), tall ? y0 + 13 : y0 - 4, minus((p / 1000).toFixed(1)), "middle", `fill:${tall && !dashed ? "#fff" : C3.ink};font-weight:600`) + axText(Xc(i), H - 6, label);
  };
  bars.forEach((p, i) => { g += bar(i, p, p === best ? C3.ink : "#8a919a", false, first + i); });
  if (now !== null) g += bar(bars.length, now, "#fff", true, "now");
  if (Popt) g += `<line x1="${L}" x2="${W - R}" y1="${Y(Popt).toFixed(1)}" y2="${Y(Popt).toFixed(1)}" stroke="${C3.mag}" stroke-width="1.5" stroke-dasharray="4 3"/>` + axText(W - R - 2, Y(Popt) - 4, `optimum ${(Popt / 1000).toFixed(1)}`, "end", `fill:${C3.mag}`);
  g += axText(L + 4, T + 2, "kW", "start");
  plot("bars", `<svg width="${W}" height="${H}">${g}</svg>`);
}
function putCycleTable(o) {
  const cy = o.cycle, wh = (e) => signedFix(e / 3600, 0), pct = (x) => x === null ? "–" : (100 * x).toFixed(0);
  const open = cy && cy.open;
  put("genC", open ? wh(cy.eOut) : "–"); put("conC", open && cy.eIn < 0 ? wh(cy.eIn) : "–");
  put("netC", open ? wh(cy.eOut + cy.eIn) : "–");
  put("effC", open && cy.eIn < 0 && cy.eOut > 0 ? pct((cy.eOut + cy.eIn) / cy.eOut) : "–");   // once the reel-in has cost something
  put("timeC", open ? (o.t - cy.tStart).toFixed(0) : "–");
  const l = rec.last;
  put("genL", l ? wh(l.gen) : "–"); put("conL", l ? wh(l.con) : "–"); put("netL", l ? wh(l.net) : "–");
  put("effL", l ? pct(l.eff) : "–"); put("timeL", l ? l.time.toFixed(0) : "–");
}

// Wind: speed over height (the profile at the set wind), the set point (white
// dot at the reference height), the kite (ink dot), the optimum's heights (band)
const WIND_TOP = 420;                                  // [m]
function drawWind(o) {
  const W = PW, H = 236, L = 34, R = 10, T = 10, B = 20, w = sim.cmd.windRef;
  const ws = (z) => globalThis.KitePhysics.windSpeed(w, z);
  const vMax = Math.max(Math.ceil(ws(WIND_TOP) / 2) * 2 + 2, Math.ceil(o.vw / 2) * 2 + 2);
  const X = (v) => L + (W - L - R) * v / vMax, Y = (z) => H - B - (H - B - T) * Math.min(Math.max(z, 0), WIND_TOP) / WIND_TOP;
  let g = "";
  const vStep = vMax > 16 ? 4 : 2;
  for (let v = 0; v <= vMax; v += vStep) g += `<line x1="${X(v)}" x2="${X(v)}" y1="${T}" y2="${H - B}" stroke="${C3.grid}"/>` + axText(X(v), H - 6, v);
  for (let z = 0; z <= 400; z += 100) g += `<line x1="${L}" x2="${W - R}" y1="${Y(z)}" y2="${Y(z)}" stroke="${C3.grid}"/>` + axText(L - 5, Y(z) + 4, z, "end");
  const gh = PLANE ? null : ghostHeights(w);
  if (gh) g += `<rect x="${L}" y="${Y(gh.max).toFixed(1)}" width="${W - L - R}" height="${(Y(gh.min) - Y(gh.max)).toFixed(1)}" fill="${C3.mag}" fill-opacity="0.1"/>` + axText(L + 4, Y(gh.max) + 14, "optimum zone", "start", `fill:${C3.mag}`);
  const pts = []; for (let z = 1; z <= WIND_TOP; z += 4) pts.push([ws(z), z]);
  g += `<polyline points="${ptsOf(pts, X, Y)}" fill="none" stroke="${C3.ink}" stroke-width="2"/>`;
  g += `<line x1="${L}" x2="${X(o.vw).toFixed(1)}" y1="${Y(o.height).toFixed(1)}" y2="${Y(o.height).toFixed(1)}" stroke="${C3.ink}" stroke-dasharray="1.5 2.5"/>` +
       `<circle cx="${X(o.vw).toFixed(1)}" cy="${Y(o.height).toFixed(1)}" r="4" fill="${C3.ink}"/>` + axText(X(o.vw) + 8, Y(o.height) + 4, "kite", "start", `fill:${C3.ink}`);
  g += `<circle cx="${X(w).toFixed(1)}" cy="${Y(WIND_HREF).toFixed(1)}" r="4" fill="#fff" stroke="${C3.ink}" stroke-width="1.5"/>` + axText(X(w) - 8, Y(WIND_HREF) - 6, `set: ${w} m/s at ${WIND_HREF} m`, "end");
  g += axText(L + 4, T + 12, "m", "start") + axText(W - R - 2, H - B - 4, "m/s", "end");
  plot("wind", `<svg width="${W}" height="${H}">${g}</svg>`);
}

let sideDrawn = 0, sideDrawnTab = null;                // [ms] when the visible tab last redrew, and which
function updateSide(o) {
  recordCycle(o);
  if (infoLayer < 3) return;
  const now = performance.now();
  if (now - sideDrawn < 100 && sideTab === sideDrawnTab) return;   // ten times a second is enough for the eye
  sideDrawn = now; sideDrawnTab = sideTab;
  const pump = sim.cmd.pump;
  if (sideTab === "winch") {
    drawWinch(o); drawTetherPlot(o);
    put("out", "×" + pump.scaleOut.toFixed(2)); put("in", "×" + pump.scaleIn.toFixed(2)); setSeg("inmode", pump.inMode);
  } else if (sideTab === "kite") {
    if (!PLANE) drawPolar(o);
    betaBar.set(o.betaDeg);
    const cl = o.CL, cd = o.CD;
    put("alpha", signed(o.alphaWingDeg ?? o.alphaDeg, 1)); put("ld", cd > 0 ? (cl / cd).toFixed(1) : "–");
    put("cl", signed(cl, 2)); put("cd", cd.toFixed(3));
    put("beta", signedFix(o.betaDeg, 0)); put("roll", signedFix(o.rollDeg, 0)); put("turn", signedFix(o.turnRate / DEG, 0));
    put("vkite", o.vTau.toFixed(1)); put("va", o.va.toFixed(1)); put("tground", (o.Tground / 1000).toFixed(2)); put("sag", signed(o.sag, 1));
    setSeg("kcu", sim.cmd.rateScale);
  } else if (sideTab === "cycle") {
    drawPower(o); putCycleTable(o); drawBars(o);
  } else if (sideTab === "wind") {
    drawWind(o);
    put("vw", o.vw.toFixed(1)); put("zk", o.height.toFixed(0)); put("wind", `${sim.cmd.windRef} m/s`);
    sideEl.querySelector('[data-stp="wind"]').classList.toggle("lock", runLength > 0);
  } else if (sideTab === "view") {
    setSeg("cam", camMode); setSeg("drum", insetView >= 0 ? "on" : "off"); setSeg("layer", infoLayer);
  }
}
function updateHud(o) {
  updateAutopilotSign(o);
  updateStrip(o);
  updateLayer2(o);
  updateSide(o);
  const easy = mode !== "hard", cy = o.cycle, pump = sim.cmd.pump;

  if (detailsOn) {
    const aCls = o.stalled ? "bad" : (o.alphaValid ? "ok" : "warn");
    const last = cy.last;
    details.innerHTML =
`<b>Details</b>   t ${o.t.toFixed(1)} s   cam ${CAM_MODES[camMode]}
wind @${WIND_HREF} m    ${sim.cmd.windRef.toFixed(0)} m/s   at kite ${o.vw.toFixed(1)} m/s${PLANE ? "" : `   optimum ${optPower() ? (optPower() / 1000).toFixed(2) + " kW" : "—"}`}
${ghostInfo()}
position     az ${o.azimuth.toFixed(0)}°  el ${o.elevation.toFixed(0)}°  r ${o.r.toFixed(0)} m
kite speed   ${o.vTau.toFixed(1)} m/s   v_a ${o.va.toFixed(1)} m/s   v_r ${o.vr.toFixed(1)} m/s
<span class="${aCls}">alpha        ${(o.alphaWingDeg ?? o.alphaDeg).toFixed(1)}°</span>   C_L ${o.CL.toFixed(2)}   C_D ${o.CD.toFixed(3)}
roll         ${o.rollDeg.toFixed(0)}°   turn ${(o.turnRate * 180 / Math.PI).toFixed(0)}°/s   <span class="${Math.abs(o.betaDeg) > 30 ? "warn" : ""}">sideslip ${o.betaDeg.toFixed(0)}°</span>
tension      kite ${(o.T / 1000).toFixed(2)} kN   ground ${(o.Tground / 1000).toFixed(2)} kN
tether       ${o.sag >= 0 ? "sag " + o.sag.toFixed(1) : "stretch " + (-o.sag).toFixed(1)} m   rating ${(DATA.tether.force_max / 1000).toFixed(1)} kN
${o.surf ? `surfaces     aileron ${fmtAil(o.surf[0]).trim()}  elevator ${(o.surf[1] * 57.3).toFixed(1)}°  rudder ${(o.surf[2] * 57.3).toFixed(1)}°  ${sim.cmd.assist ? "(assist)" : "(direct)"}` : `steering     u_s ${o.us.toFixed(2)}   power tape ${o.up.toFixed(2)} m`}
winch        ${(o.phase === "out"
      ? `reel-out curve x${pump.scaleOut.toFixed(2)} (W/S)`
      : `reel-in ${pump.inMode === "speed" ? "speed" : "force"} x${pump.scaleIn.toFixed(2)} (W/S, V)`) + (PLANE ? "" : `   depower ${pump.upOut.toFixed(2)} / ${pump.upIn.toFixed(2)} m${easy ? "" : " (yours)"}` + (sim.optimum ? "" : " (no optimum table)"))}
span         ${SPAN} ${pump.lengthIn.toFixed(0)}–${pump.lengthOut.toFixed(0)} m (${PLANE ? PLANE_TEXT.spanNote : "the optimum's"}), tether ${sim.lengthMin().toFixed(0)}–${DATA.tether.length_max.toFixed(0)} m
energy       ${(o.energy / 3600).toFixed(1)} Wh total (incl. open cycle)
last cycle   ${last ? `${(last.power / 1000).toFixed(2)} kW · ${last.time.toFixed(0)} s · stroke ${last.stroke.toFixed(0)} m · reel-in ${(100 * last.reelInCost).toFixed(0)} %${last.valid ? "" : " · not counted"}` : "—"}
KCU speed    ×${sim.cmd.rateScale}`;
  }
  // The status: only the states that stop the flight (crashed, paused), for now
  // here; everything else is on the message line (updateMessages).
  const say = (head, sub) => head + (sub ? `<small>${sub}</small>` : "");
  let msg = "";
  if (inMenu || run.over) msg = "";
  else if (o.crashed) msg = say(`<span class="bad">CRASHED</span>${o.collapseReason ? " (" + o.collapseReason + ")" : ""}`, "R to relaunch");
  else if (paused) msg = say("PAUSED", "P to resume");
  if (status.innerHTML !== msg) status.innerHTML = msg;
}

requestAnimationFrame(frame);
