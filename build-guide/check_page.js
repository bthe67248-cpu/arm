// Runs the page's own transform code (copied out of index.html between its maths and state markers)
// and prints world matrices for sampled (step, time, item) so they can be compared with verify_guide.py.
const fs = require('fs');
const THREE = require('three');
const dir = process.argv[2];
const html = fs.readFileSync(dir + '/index.html', 'utf8');
const a = html.indexOf('// ------------------------------------------------------------------ maths');
const b = html.indexOf('// ------------------------------------------------------------------ state');
if (a < 0 || b < 0) throw new Error('markers not found');
const code = html.slice(a, b);
const G0 = JSON.parse(fs.readFileSync(dir + '/guide.json', 'utf8'));
const samples = JSON.parse(fs.readFileSync(process.argv[3], 'utf8'));
const body = code + `
G = G0; STEPS = G.steps; GROUPS = G.groups;
for (const l of G.links.slice(1)) AXES[l] = new THREE.Vector3(...G.joints[l].axis).normalize();
STEPS.forEach((st, k) => st.acts.forEach((a) => a.ids.forEach((id, j) => { ACT_OF[id] = [k, a, j]; })));
ITEMS = G.items.map((it) => { const m = it.M; return { ...it, M: new THREE.Matrix4().set(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], 0, 0, 0, 1) }; });
const byId = Object.fromEntries(ITEMS.map((it) => [it.id, it]));
const out = [];
for (const [k, t, id] of samples) {
  const T = fk(stepQ(k, t));
  const X = itemMatrix(byId[id], k, t, T);
  out.push(X ? X.toArray() : null);   // column-major
}
return out;`;
const f = new Function('THREE', 'G0', 'samples', body);
process.stdout.write(JSON.stringify(f(THREE, G0, samples)));
