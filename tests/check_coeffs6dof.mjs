// The 6-DOF coefficient tables (KITE_DATA.coeffs6dof): physics.js'
// makeCoeffs6dof().evaluate reproduces the file's check_points to 1e-9, reads
// the steering sign as the file defines it (controls.sign_test), returns the
// stored values at grid nodes and clamps and flags outside the grids.
//
//   node tests/check_coeffs6dof.mjs [--data web/kite_data.js]
import { loadPhysics, kiteDataPath, report, fmt } from "./lib.mjs";

const TOL = 1e-9;
const { KitePhysics, KITE_DATA } = loadPhysics();
const d = KITE_DATA && KITE_DATA.coeffs6dof;
if (!d) {
  console.log(`SKIP: ${kiteDataPath()} has no coeffs6dof (export_kite_data.py --coeffs6dof-only)`);
  process.exit(0);
}
const co = KitePhysics.makeCoeffs6dof(d);
const failures = [];
const src = d.source || {};
console.log(`coefficients: ${src.file || "?"} sha256 ${String(src.sha256 || "?").slice(0, 12)}${src.partial_sweep ? " (PARTIAL sweep)" : ""}`);

// check_points
let worst = 0, worstAt = -1;
d.check_points.forEach((cp, k) => {
  const i = cp.inputs;
  const ev = co.evaluate(i.alpha, i.beta, i.u_p, i.u_s, i.v_a, i.p_hat ?? 0, i.q_hat ?? 0, i.r_hat ?? 0);
  ev.C.forEach((c, j) => { const e = Math.abs(c - cp.coefficients[j]); if (e > worst) { worst = e; worstAt = k; } });
});
console.log(`check_points: ${d.check_points.length}, max |error| ${worst.toExponential(2)} (at #${worstAt})`);
if (!d.check_points.length) failures.push("the file has no check_points");
if (!(worst <= TOL)) failures.push(`check_points: max error ${worst.toExponential(3)} > ${TOL}`);

// steering sign: u_s > 0 turns right (d_Cl > 0), as recorded in the file
const st = d.controls && d.controls.sign_test;
if (st) {
  const s = st.state, du = st.d_u_s;
  const at = (us) => co.evaluate(s.alpha, s.beta, s.u_p, us, s.v_a).C;
  const c0 = at(s.u_s), c1 = at(s.u_s + du);
  const dCY = c1[1] - c0[1], dCl = c1[3] - c0[3], dCn = c1[5] - c0[5];
  console.log(`sign test: u_s +${du}: d_CY ${fmt(dCY, 5)} d_Cl ${fmt(dCl, 5)} d_Cn ${fmt(dCn, 5)} (file: ${fmt(st.d_CY, 5)} ${fmt(st.d_Cl, 5)} ${fmt(st.d_Cn, 5)})`);
  if (!(dCl > 0)) failures.push("sign test: u_s > 0 must give d_Cl > 0 (right turn)");
  for (const [name, a, b] of [["d_CY", dCY, st.d_CY], ["d_Cl", dCl, st.d_Cl], ["d_Cn", dCn, st.d_Cn]])
    if (b !== undefined && Math.abs(a - b) > 1e-7) failures.push(`sign test ${name}: ${a} vs file ${b}`);
} else console.log("sign test: not in the file");

// grid nodes: the stored values, not clamped
const T = d.tables.static, ax = T.order.map((k) => T.axes[k]), shape = ax.map((a) => a.length);
let nodeErr = 0;
for (let k = 0; k < 200; k++) {
  const idx = shape.map((n, j) => (k * (7 + 2 * j) + 3 * j) % n);
  let flat = 0; for (let j = 0; j < shape.length; j++) flat = flat * shape[j] + idx[j];
  const x = idx.map((i, j) => ax[j][i]);
  const ev = co.evaluate(...x);
  if (ev.clamped) failures.push(`grid node ${idx} flagged as clamped`);
  ["CX", "CY", "CZ", "Cl", "Cm", "Cn"].forEach((n, j) => { nodeErr = Math.max(nodeErr, Math.abs(ev.C[j] - T.values[n][flat])); });
}
console.log(`grid nodes: max |error| ${nodeErr.toExponential(2)}`);
if (nodeErr > 1e-12) failures.push(`grid nodes: error ${nodeErr}`);

// clamping: outside an axis the edge value, flagged on that axis
const a = co.axis, mid = (g) => 0.5 * (g[0] + g[g.length - 1]);
const x0 = [mid(a.alpha), mid(a.beta), mid(a.u_p), mid(a.u_s), mid(a.v_a)];
if (co.evaluate(...x0).clamped) failures.push("centre of the grid flagged as clamped");
["alpha", "beta", "u_p", "u_s", "v_a"].forEach((name, j) => {
  const g = a[name], lo = x0.slice(), edge = x0.slice();
  lo[j] = g[0] - 0.5; edge[j] = g[0];
  const e1 = co.evaluate(...lo), e2 = co.evaluate(...edge);
  if (!e1.clamped || e1.staticMask !== (1 << j)) failures.push(`${name} below the grid: not flagged on that axis`);
  if (e1.C.some((c, k) => c !== e2.C[k])) failures.push(`${name} below the grid: not the edge value`);
});
const rr = co.evaluate(a.alpha[0] - 0.1, x0[1], x0[2], x0[3], x0[4], 0.01, 0, 0);
if (!(rr.rateMask & 1)) failures.push("rate table: alpha below the grid not flagged");

report(failures);
