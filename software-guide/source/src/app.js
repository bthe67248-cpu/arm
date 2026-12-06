(function(){
"use strict";
/* ---------- storage (falls back to memory if the page can't use localStorage) ---------- */
const mem = {};
const store = {
  get(k, d){ try{ const v = localStorage.getItem("armguide:"+k); return v === null ? d : JSON.parse(v); }catch(e){ return k in mem ? mem[k] : d; } },
  set(k, v){ try{ localStorage.setItem("armguide:"+k, JSON.stringify(v)); }catch(e){ mem[k] = v; } }
};
const $ = (s, r=document) => r.querySelector(s);
const $$ = (s, r=document) => Array.from(r.querySelectorAll(s));
const deg = r => r*180/Math.PI, rad = d => d*Math.PI/180;
const clamp = (v,a,b) => Math.max(a, Math.min(b, v));
const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

/* ---------- theme ---------- */
function applyTheme(t){ document.documentElement.setAttribute("data-theme", t); store.set("theme", t); redrawAll(); }
const prefersDark = window.matchMedia && window.matchMedia("(prefers-color-scheme: dark)").matches;
const hostTheme = document.documentElement.getAttribute("data-theme"); // set by the viewer, if any
document.documentElement.setAttribute("data-theme", store.get("theme", hostTheme === "dark" || hostTheme === "light" ? hostTheme : (prefersDark ? "dark" : "light")));
$("#themeBtn").addEventListener("click", () => applyTheme(document.documentElement.getAttribute("data-theme") === "dark" ? "light" : "dark"));

/* ---------- sidebar + progress ---------- */
const chapters = $$("section.chap");
const nav = $("#sideNav");
let lastGroup = null;
chapters.forEach(sec => {
  const g = sec.dataset.group;
  if (g && g !== lastGroup){ const d = document.createElement("div"); d.className = "grp"; d.textContent = g; nav.appendChild(d); lastGroup = g; }
  const a = document.createElement("a");
  a.href = "#" + sec.id; a.dataset.id = sec.id;
  a.innerHTML = '<span class="dot"></span><span></span>';
  a.lastChild.textContent = sec.dataset.short || $("h2", sec).textContent;
  nav.appendChild(a);
  a.addEventListener("click", () => nav.classList.remove("open"));
  if (sec.dataset.nodone === undefined){
    const row = document.createElement("div"); row.className = "done-row";
    const b = document.createElement("button"); row.appendChild(b); sec.appendChild(row);
    b.addEventListener("click", () => { const d = store.get("done", {}); d[sec.id] = !d[sec.id]; store.set("done", d); refreshDone(); });
    sec._doneBtn = b;
  }
});
function refreshDone(){
  const d = store.get("done", {});
  let n = 0, total = 0;
  chapters.forEach(sec => {
    if (!sec._doneBtn) return;
    total++; if (d[sec.id]) n++;
    sec._doneBtn.textContent = d[sec.id] ? "✓ Done (click to undo)" : "Mark this section done";
    sec._doneBtn.classList.toggle("on", !!d[sec.id]);
    const a = nav.querySelector(`a[data-id="${sec.id}"]`); if (a) a.classList.toggle("done", !!d[sec.id]);
  });
  $("#progText").textContent = `${n} of ${total} sections done`;
}
refreshDone();
$("#menuBtn").addEventListener("click", () => nav.classList.toggle("open"));
if ("IntersectionObserver" in window){
  const io = new IntersectionObserver(entries => {
    entries.forEach(e => { if (e.isIntersecting){
      $$("nav.side a").forEach(a => a.classList.toggle("active", a.dataset.id === e.target.id)); } });
  }, {rootMargin: "-20% 0px -70% 0px"});
  chapters.forEach(s => io.observe(s));
}

/* ---------- search ---------- */
const searchBox = $("#search");
searchBox.addEventListener("input", () => {
  const q = searchBox.value.trim().toLowerCase();
  let shown = 0;
  chapters.forEach(sec => {
    const hit = !q || sec.textContent.toLowerCase().includes(q);
    sec.classList.toggle("hidden-by-search", !hit);
    if (hit) shown++;
  });
  $("#searchInfo").textContent = q ? `${shown} section${shown===1?"":"s"} mention "${searchBox.value.trim()}"` : "";
  $("#searchInfo").classList.toggle("hidden", !q);
});

/* ---------- code blocks: language tag + copy ---------- */
$$("pre").forEach(pre => {
  const code = $("code", pre); if (!code) return;
  const lang = pre.dataset.lang; if (lang){ const s = document.createElement("span"); s.className = "lang"; s.textContent = lang; pre.appendChild(s); }
  const b = document.createElement("button"); b.className = "copy"; b.textContent = "Copy"; pre.appendChild(b);
  b.addEventListener("click", async () => {
    const text = code.innerText;
    try { await navigator.clipboard.writeText(text); }
    catch(e){ const ta = document.createElement("textarea"); ta.value = text; document.body.appendChild(ta); ta.select(); try{ document.execCommand("copy"); }catch(_){} ta.remove(); }
    b.textContent = "Copied"; setTimeout(() => b.textContent = "Copy", 1200);
  });
});

/* ---------- quizzes ---------- */
$$(".quiz").forEach(qz => {
  const right = parseInt(qz.dataset.answer, 10);
  $$(".opts button", qz).forEach((b, i) => b.addEventListener("click", () => {
    $$(".opts button", qz).forEach((x, j) => { x.classList.remove("right","wrong"); if (j === right) x.classList.add("right"); });
    if (i !== right) b.classList.add("wrong");
    qz.classList.add("answered");
  }));
});

/* ---------- checklists ---------- */
$$("ul.checklist").forEach(ul => {
  const key = "chk:" + ul.dataset.key; const saved = store.get(key, {});
  $$("li", ul).forEach((li, i) => {
    const text = li.innerHTML; li.innerHTML = "";
    const lab = document.createElement("label"); const cb = document.createElement("input"); cb.type = "checkbox";
    const sp = document.createElement("span"); sp.innerHTML = text; lab.append(cb, sp); li.appendChild(lab);
    cb.checked = !!saved[i];
    cb.addEventListener("change", () => { const s = store.get(key, {}); s[i] = cb.checked; store.set(key, s); });
  });
});

/* ---------- table / list filters ---------- */
$$("input[data-filter]").forEach(inp => {
  const target = document.getElementById(inp.dataset.filter);
  inp.addEventListener("input", () => {
    const q = inp.value.trim().toLowerCase();
    $$("tbody tr, .fitem", target).forEach(r => r.classList.toggle("hidden", !!q && !r.textContent.toLowerCase().includes(q)));
  });
});

/* ---------- architecture diagram ---------- */
$$(".diagram .box").forEach(g => g.addEventListener("click", () => {
  $$(".diagram .box").forEach(x => x.classList.remove("sel")); g.classList.add("sel");
  const out = document.getElementById(g.closest("svg").dataset.info);
  out.innerHTML = g.querySelector("desc").innerHTML;
}));

/* ---------- canvas helper ---------- */
const redrawers = [];
function redrawAll(){ redrawers.forEach(f => f()); }
function fitCanvas(c, h){
  const dpr = window.devicePixelRatio || 1; const w = c.clientWidth;
  c.width = Math.round(w*dpr); c.height = Math.round(h*dpr); c.style.height = h + "px";
  const ctx = c.getContext("2d"); ctx.setTransform(dpr,0,0,dpr,0,0); return {ctx, w, h};
}
window.addEventListener("resize", () => redrawAll());

/* =====================================================================
   IK / FK PLAYGROUND
   ===================================================================== */
(function ikLab(){
  const root = $("#iklab"); if (!root) return;
  const S = { d1:0.10, l1:0.15, l2:0.15, l3:0.10, x:0.20, y:0.05, z:0.05, phi:-90, elbowUp:true,
              mode:"ik", q:[0, 1.2, -1.8, -0.9, 0], lam:0.02, payload:0.05, anim:null, dlsIters:0 };
  const ids = ["d1","l1","l2","l3","x","y","z","phi","payload","lam"];
  const inputs = {}; ids.forEach(k => inputs[k] = $("#ik_"+k, root));
  const qIn = [0,1,2,3,4].map(i => $("#fk_q"+i, root));
  const sideC = $("#ik_side", root), topC = $("#ik_top", root), c3 = $("#ik_3d", root), out = $("#ik_out", root);
  let view = { az: -0.9, el: 0.45 };

  function fk(q){
    const [q1,q2,q3,q4] = q; const phi = q2+q3+q4;
    const pts = [[0,S.d1]];
    const e = [S.l1*Math.cos(q2), S.d1 + S.l1*Math.sin(q2)];
    const w = [e[0] + S.l2*Math.cos(q2+q3), e[1] + S.l2*Math.sin(q2+q3)];
    const t = [w[0] + S.l3*Math.cos(phi), w[1] + S.l3*Math.sin(phi)];
    pts.push(e, w, t);
    return { rz: pts, phi, xyz: pts.map(p => [p[0]*Math.cos(q1), p[0]*Math.sin(q1), p[1]]), q1 };
  }
  function ikAnalytic(x, y, z, phi, up){
    const q1 = Math.atan2(y, x), r = Math.hypot(x, y);
    const rw = r - S.l3*Math.cos(phi), zw = z - S.d1 - S.l3*Math.sin(phi);
    const c3 = (rw*rw + zw*zw - S.l1*S.l1 - S.l2*S.l2) / (2*S.l1*S.l2);
    if (Math.abs(c3) > 1) return null;
    const s3 = (up ? -1 : 1) * Math.sqrt(1 - c3*c3);
    const q3 = Math.atan2(s3, c3);
    const q2 = Math.atan2(zw, rw) - Math.atan2(S.l2*s3, S.l1 + S.l2*c3);
    return [q1, q2, q3, phi - q2 - q3];
  }
  function jac(q){ // position Jacobian 3x4, numeric
    const p0 = fk(q).xyz[3], J = [[],[],[]], eps = 1e-6;
    for (let i=0;i<4;i++){ const dq = q.slice(); dq[i] += eps; const p = fk(dq).xyz[3]; for (let r=0;r<3;r++) J[r][i] = (p[r]-p0[r])/eps; }
    return J;
  }
  function solve3(A, b){ // Gaussian elimination 3x3
    const M = A.map((r,i) => r.concat([b[i]]));
    for (let c=0;c<3;c++){ let p=c; for (let r=c+1;r<3;r++) if (Math.abs(M[r][c])>Math.abs(M[p][c])) p=r; [M[c],M[p]]=[M[p],M[c]];
      for (let r=0;r<3;r++) if (r!==c){ const f = M[r][c]/M[c][c]; for (let k=c;k<4;k++) M[r][k] -= f*M[c][k]; } }
    return [M[0][3]/M[0][0], M[1][3]/M[1][1], M[2][3]/M[2][2]];
  }
  function dlsStep(q, target){
    const p = fk(q).xyz[3], e = [target[0]-p[0], target[1]-p[1], target[2]-p[2]];
    const J = jac(q), JJt = [[0,0,0],[0,0,0],[0,0,0]];
    for (let i=0;i<3;i++) for (let j=0;j<3;j++){ let s=0; for (let k=0;k<4;k++) s += J[i][k]*J[j][k]; JJt[i][j] = s + (i===j ? S.lam*S.lam : 0); }
    const y = solve3(JJt, e); const nq = q.slice();
    for (let k=0;k<4;k++) nq[k] += J[0][k]*y[0] + J[1][k]*y[1] + J[2][k]*y[2];
    return { q: nq, err: Math.hypot(...e) };
  }
  function manip(q){ const J = jac(q); const A = [[0,0,0],[0,0,0],[0,0,0]];
    for (let i=0;i<3;i++) for (let j=0;j<3;j++){ let s=0; for (let k=0;k<4;k++) s+=J[i][k]*J[j][k]; A[i][j]=s; }
    const det = A[0][0]*(A[1][1]*A[2][2]-A[1][2]*A[2][1]) - A[0][1]*(A[1][0]*A[2][2]-A[1][2]*A[2][0]) + A[0][2]*(A[1][0]*A[2][1]-A[1][1]*A[2][0]);
    return Math.sqrt(Math.max(0, det)); }
  function torques(q){ // static gravity torque (N m) about shoulder, elbow, wrist pitch, example masses
    const f = fk(q), [s, e, w, t] = f.rz, g = 9.81;
    const phi = f.phi, q2 = q[1], q3 = q[2];
    const masses = [ // [r position, mass]
      [ (s[0]+e[0])/2, 0.09 ], [ e[0], 0.042 ], [ (e[0]+w[0])/2, 0.07 ], [ w[0], 0.042 ],
      [ w[0] + 0.5*S.l3*Math.cos(phi), 0.071 ], [ t[0], S.payload ] ];
    const about = (r0, from) => g * masses.slice(from).reduce((acc, [r, m]) => acc + m*(r - r0), 0);
    return [ Math.abs(about(s[0], 0)), Math.abs(about(e[0], 1)), Math.abs(about(w[0], 4)) ];
  }
  const SERVOS = [ ["base_yaw",1,+1], ["shoulder",2,+1], ["shoulder",3,-1], ["elbow",4,+1], ["elbow",5,-1], ["wrist_pitch",6,+1], ["wrist_roll",7,+1], ["gripper",8,+1] ];
  const JN = ["base_yaw","shoulder","elbow","wrist_pitch","wrist_roll"];
  const LIM = [[-2.6,2.6],[-0.2,2.9],[-2.6,2.6],[-2.0,2.0],[-2.6,2.6]];

  function syncInputs(){
    ids.forEach(k => { if (!inputs[k]) return; const lab = inputs[k].parentElement.querySelector(".v");
      if (lab) lab.textContent = (k === "phi" ? S[k].toFixed(0)+"°" : k === "payload" ? (S[k]*1000).toFixed(0)+" g" : k === "lam" ? S[k].toFixed(3) : (S[k]*100).toFixed(1)+" cm"); });
    qIn.forEach((el, i) => { el.value = deg(S.q[i]).toFixed(0); el.parentElement.querySelector(".v").textContent = deg(S.q[i]).toFixed(1)+"°"; });
  }
  function update(fromIK){
    if (S.mode === "ik" && fromIK){
      const sol = ikAnalytic(S.x, S.y, S.z, rad(S.phi), S.elbowUp);
      S.reach = !!sol; if (sol){ S.q = sol.concat([S.q[4]]); }
    } else if (S.mode === "fk"){
      const t = fk(S.q).xyz[3]; S.x = t[0]; S.y = t[1]; S.z = t[2]; S.phi = deg(fk(S.q).phi); S.reach = true;
    }
    syncInputs(); draw(); readout();
  }
  function readout(){
    const f = fk(S.q), tip = f.xyz[3], m = manip(S.q), tq = torques(S.q);
    const lines = [];
    lines.push(S.mode === "ik" ? (S.reach ? "Target reachable ✓" : "OUT OF REACH ✗  (arm shows the last good pose)") : "FK mode: you move the joints");
    lines.push(`tip  x=${(tip[0]*100).toFixed(1)}  y=${(tip[1]*100).toFixed(1)}  z=${(tip[2]*100).toFixed(1)} cm   pitch=${deg(f.phi).toFixed(1)}°`);
    lines.push("");
    lines.push("joint          angle     limit ok?");
    S.q.forEach((a,i) => { const ok = a >= LIM[i][0] && a <= LIM[i][1];
      lines.push(`${JN[i].padEnd(13)} ${deg(a).toFixed(1).padStart(7)}°   ${ok ? "yes" : "NO  <-- outside URDF limit"}`); });
    lines.push("");
    lines.push("servo ticks (zero = 2048, 4096 per turn):");
    const qmap = {base_yaw:S.q[0], shoulder:S.q[1], elbow:S.q[2], wrist_pitch:S.q[3], wrist_roll:S.q[4], gripper:0};
    SERVOS.forEach(([n,id,sg]) => { const t = Math.round(2048 + sg*qmap[n]*4096/(2*Math.PI));
      lines.push(`  id ${id} ${n.padEnd(12)} sign ${sg>0?"+":"-"}  ->  ${String(clamp(t,0,4095)).padStart(4)}${t<0||t>4095?"  (clamped!)":""}`); });
    lines.push("");
    lines.push(`manipulability ${m.toExponential(2)}  ${m < 2e-4 ? "<-- near a singularity: small moves need big joint speeds" : ""}`);
    lines.push(`elbow bend sin(q3) = ${Math.sin(S.q[2]).toFixed(3)}  (0 = upper arm and forearm in line: singular if the gripper pitch is held fixed)`);
    lines.push("");
    lines.push("static gravity torque, example masses + payload:");
    const caps = [["shoulder (2 servos)", 2*0.294, 2*1.177], ["elbow (2 servos)", 2*0.294, 2*1.177], ["wrist pitch (1)", 0.294, 1.177]];
    tq.forEach((v,i) => { const [n, rated, stall] = caps[i]; const pct = 100*v/stall;
      lines.push(`  ${n.padEnd(20)} ${v.toFixed(3)} N m = ${pct.toFixed(0).padStart(3)}% of stall ${v > rated ? " ABOVE rated torque" : ""}`); });
    if (S.dlsIters) lines.push(`\nDLS: ${S.dlsIters} iterations, error ${(S.dlsErr*1000).toFixed(2)} mm`);
    out.textContent = lines.join("\n");
  }
  // ---- drawing
  function drawSide(){
    const {ctx, w, h} = fitCanvas(sideC, 300); const ink = css("--ink"), mut = css("--muted"), acc = css("--accent"), line = css("--line");
    ctx.clearRect(0,0,w,h);
    const sc = Math.min(w/0.55, h/0.55), ox = 40, oy = h - 30;
    const P = (r, z) => [ox + r*sc, oy - z*sc];
    ctx.strokeStyle = line; ctx.lineWidth = 1; ctx.font = "11px sans-serif"; ctx.fillStyle = mut;
    for (let i=0;i<=10;i++){ const [x] = P(i*0.05,0); ctx.beginPath(); ctx.moveTo(x, oy); ctx.lineTo(x, oy-0.5*sc); ctx.stroke(); if (i%2===0) ctx.fillText((i*5)+"", x-6, oy+14); }
    for (let i=0;i<=10;i++){ const [,y] = P(0,i*0.05); ctx.beginPath(); ctx.moveTo(ox, y); ctx.lineTo(ox+0.5*sc, y); ctx.stroke(); if (i%2===0 && i) ctx.fillText((i*5)+"", 8, y+4); }
    ctx.fillText("r (cm, out from base) →", w-150, oy+26 > h ? oy-4 : oy+26);
    ctx.fillStyle = mut; ctx.fillRect(ox-30, oy, w, 3);
    // reach circle of the tip
    const [sx, sy] = P(0, S.d1); ctx.setLineDash([4,4]); ctx.strokeStyle = mut; ctx.beginPath(); ctx.arc(sx, sy, (S.l1+S.l2+S.l3)*sc, -Math.PI/2, Math.PI/2); ctx.stroke(); ctx.setLineDash([]);
    const f = fk(S.q), pts = f.rz.map(p => P(p[0], p[1]));
    // base
    ctx.fillStyle = mut; ctx.fillRect(ox-14, sy, 28, oy-sy);
    ctx.lineCap = "round";
    const cols = [acc, acc, css("--warn")];
    for (let i=0;i<3;i++){ ctx.strokeStyle = cols[i]; ctx.lineWidth = 9; ctx.beginPath(); ctx.moveTo(...pts[i]); ctx.lineTo(...pts[i+1]); ctx.stroke(); }
    pts.slice(0,3).forEach(p => { ctx.fillStyle = css("--panel"); ctx.strokeStyle = ink; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(p[0], p[1], 6, 0, 7); ctx.fill(); ctx.stroke(); });
    // target
    const [tx, ty] = P(Math.hypot(S.x, S.y), S.z);
    ctx.strokeStyle = S.reach === false ? css("--bad") : css("--good"); ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.arc(tx, ty, 9, 0, 7); ctx.stroke(); ctx.beginPath(); ctx.moveTo(tx-13, ty); ctx.lineTo(tx+13, ty); ctx.moveTo(tx, ty-13); ctx.lineTo(tx, ty+13); ctx.stroke();
    ctx.fillStyle = ink; ctx.fillText("side view: drag the target", 10, 16);
    sideC._map = { P, inv: (X, Y) => [(X-ox)/sc, (oy-Y)/sc] };
  }
  function drawTop(){
    const {ctx, w, h} = fitCanvas(topC, 300); const mut = css("--muted"), acc = css("--accent"), line = css("--line"), ink = css("--ink");
    ctx.clearRect(0,0,w,h);
    const sc = Math.min(w, h)/0.8, cx = w/2, cy = h/2 + 40;
    const P = (x, y) => [cx - y*sc, cy - x*sc]; // x forward = up on screen, y left = left
    ctx.strokeStyle = line; ctx.lineWidth = 1;
    for (let r=0.1; r<=0.36; r+=0.1){ ctx.beginPath(); ctx.arc(cx, cy, r*sc, 0, 7); ctx.stroke(); }
    ctx.fillStyle = mut; ctx.font = "11px sans-serif"; ctx.fillText("10, 20, 30 cm rings", 8, h-8);
    const f = fk(S.q), pts = f.xyz.map(p => P(p[0], p[1]));
    ctx.lineCap = "round"; ctx.strokeStyle = acc; ctx.lineWidth = 8; ctx.beginPath(); ctx.moveTo(cx, cy); pts.forEach(p => ctx.lineTo(...p)); ctx.stroke();
    ctx.fillStyle = mut; ctx.beginPath(); ctx.arc(cx, cy, 10, 0, 7); ctx.fill();
    const [tx, ty] = P(S.x, S.y); ctx.strokeStyle = S.reach === false ? css("--bad") : css("--good"); ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.arc(tx, ty, 9, 0, 7); ctx.stroke();
    ctx.fillStyle = ink; ctx.fillText("top view: x forward ↑, y left ←", 10, 16);
    topC._map = { inv: (X, Y) => [(cy - Y)/sc, (cx - X)/sc] };
  }
  function draw3d(){
    const {ctx, w, h} = fitCanvas(c3, 300); const mut = css("--muted"), acc = css("--accent"), line = css("--line"), ink = css("--ink");
    ctx.clearRect(0,0,w,h);
    const sc = Math.min(w, h)*1.6, cx = w/2, cy = h*0.68;
    const ca = Math.cos(view.az), sa = Math.sin(view.az), ce = Math.cos(view.el), se = Math.sin(view.el);
    const pr = ([x,y,z]) => { const X = ca*x - sa*y, Y = sa*x + ca*y; const Yd = ce*Y + se*z, Zs = -se*Y + ce*z; return [cx + X*sc, cy - Zs*sc, Yd]; };
    ctx.strokeStyle = line; ctx.lineWidth = 1;
    for (let i=-3;i<=3;i++){ let a = pr([i*0.1,-0.3,0]), b = pr([i*0.1,0.3,0]); ctx.beginPath(); ctx.moveTo(a[0],a[1]); ctx.lineTo(b[0],b[1]); ctx.stroke();
      a = pr([-0.3,i*0.1,0]); b = pr([0.3,i*0.1,0]); ctx.beginPath(); ctx.moveTo(a[0],a[1]); ctx.lineTo(b[0],b[1]); ctx.stroke(); }
    const ax = [[[0.08,0,0], css("--bad"), "x"], [[0,0.08,0], css("--good"), "y"], [[0,0,0.08], acc, "z"]];
    const o = pr([0,0,0]); ax.forEach(([v,c,l]) => { const p = pr(v); ctx.strokeStyle = c; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(o[0],o[1]); ctx.lineTo(p[0],p[1]); ctx.stroke(); ctx.fillStyle = c; ctx.fillText(l, p[0]+3, p[1]); });
    const f = fk(S.q); const pts = [[0,0,0]].concat(f.xyz).map(pr);
    ctx.lineCap = "round"; const colors = [mut, acc, acc, css("--warn")];
    for (let i=0;i<4;i++){ ctx.strokeStyle = colors[i]; ctx.lineWidth = i === 0 ? 12 : 8; ctx.beginPath(); ctx.moveTo(pts[i][0], pts[i][1]); ctx.lineTo(pts[i+1][0], pts[i+1][1]); ctx.stroke(); }
    const t = pr([S.x, S.y, S.z]), tf = pr([S.x, S.y, 0]);
    ctx.setLineDash([3,3]); ctx.strokeStyle = mut; ctx.beginPath(); ctx.moveTo(t[0],t[1]); ctx.lineTo(tf[0],tf[1]); ctx.stroke(); ctx.setLineDash([]);
    ctx.strokeStyle = S.reach === false ? css("--bad") : css("--good"); ctx.lineWidth = 2.5; ctx.beginPath(); ctx.arc(t[0], t[1], 8, 0, 7); ctx.stroke();
    ctx.fillStyle = ink; ctx.font = "11px sans-serif"; ctx.fillText("3D: drag to orbit", 10, 16);
  }
  function draw(){ drawSide(); drawTop(); draw3d(); }
  redrawers.push(draw);
  // ---- interaction
  function dragOn(c, fn){
    let down = false;
    const handle = ev => { const r = c.getBoundingClientRect(); fn(ev.clientX - r.left, ev.clientY - r.top, ev); };
    c.addEventListener("pointerdown", ev => { down = true; c.setPointerCapture(ev.pointerId); handle(ev); });
    c.addEventListener("pointermove", ev => { if (down) handle(ev); });
    c.addEventListener("pointerup", () => down = false); c.addEventListener("pointercancel", () => down = false);
  }
  function setMode(m){ S.mode = m; $$("[data-ikmode]", root).forEach(b => b.classList.toggle("on", b.dataset.ikmode === m));
    $("#ik_ikctrls", root).classList.toggle("hidden", m !== "ik"); $("#ik_fkctrls", root).classList.toggle("hidden", m !== "fk"); update(true); }
  dragOn(sideC, (X, Y) => { if (S.mode !== "ik") setMode("ik"); const [r, z] = sideC._map.inv(X, Y); const a = Math.atan2(S.y, S.x);
    const rr = Math.max(0.0, r); S.x = rr*Math.cos(a); S.y = rr*Math.sin(a); S.z = clamp(z, -0.05, 0.5); S.dlsIters = 0; update(true); });
  dragOn(topC, (X, Y) => { if (S.mode !== "ik") setMode("ik"); const [x, y] = topC._map.inv(X, Y); S.x = x; S.y = y; S.dlsIters = 0; update(true); });
  let last = null;
  dragOn(c3, (X, Y, ev) => { if (ev.type === "pointerdown"){ last = [X, Y]; return; } view.az += (X - last[0])*0.01; view.el = clamp(view.el + (Y - last[1])*0.01, -0.2, 1.5); last = [X, Y]; draw3d(); });
  ids.forEach(k => { const el = inputs[k]; if (!el) return;
    el.addEventListener("input", () => { const v = parseFloat(el.value); S[k] = (k === "phi" || k === "lam") ? v : (k === "payload" ? v/1000 : v/100); S.dlsIters = 0; update(S.mode === "ik"); }); });
  qIn.forEach((el, i) => el.addEventListener("input", () => { S.q[i] = rad(parseFloat(el.value)); S.dlsIters = 0; update(false); }));
  $$("[data-ikmode]", root).forEach(b => b.addEventListener("click", () => setMode(b.dataset.ikmode)));
  $("#ik_elbow", root).addEventListener("click", ev => { S.elbowUp = !S.elbowUp; ev.target.textContent = S.elbowUp ? "Elbow: up" : "Elbow: down"; update(true); });
  $("#ik_dls", root).addEventListener("click", () => {
    if (S.anim) cancelAnimationFrame(S.anim);
    const target = [S.x, S.y, S.z]; S.mode = "dls"; S.dlsIters = 0;
    const tick = () => { const r = dlsStep(S.q, target); S.q = r.q.slice(0,4).concat([S.q[4]]); S.dlsIters++; S.dlsErr = Math.hypot(...fk(S.q).xyz[3].map((v,i)=>v-target[i]));
      draw(); readout(); if (S.dlsErr > 1e-5 && S.dlsIters < 200) S.anim = requestAnimationFrame(() => setTimeout(tick, 60)); else { S.mode = "ik"; S.anim = null; syncInputs(); } };
    tick();
  });
  $("#ik_reset", root).addEventListener("click", () => { Object.assign(S, {d1:0.10,l1:0.15,l2:0.15,l3:0.10,x:0.20,y:0.05,z:0.05,phi:-90,payload:0.05,lam:0.02,elbowUp:true,dlsIters:0});
    ids.forEach(k => { if (!inputs[k]) return; inputs[k].value = (k==="phi"||k==="lam") ? S[k] : (k==="payload" ? S[k]*1000 : S[k]*100); }); setMode("ik"); });
  setMode("ik");
})();

/* =====================================================================
   PACKET BUILDER / DECODER
   ===================================================================== */
(function packetLab(){
  const root = $("#pktlab"); if (!root) return;
  const REGS = [ [5,"ID",1],[6,"Baud rate",1],[9,"Min angle limit",2],[11,"Max angle limit",2],[21,"P gain",1],[22,"D gain",1],[23,"I gain",1],
    [31,"Position offset",2],[33,"Operating mode",1],[40,"Torque enable",1],[41,"Acceleration",1],[42,"Goal position",2],[46,"Goal speed",2],
    [48,"Torque limit",2],[55,"EEPROM lock",1],[56,"Present position",2],[58,"Present speed",2],[60,"Present load",2],[62,"Present voltage",1],
    [63,"Present temperature",1],[66,"Moving",1],[69,"Present current",2] ];
  const regSel = $("#pk_reg", root);
  REGS.forEach(([a,n,s]) => { const o = document.createElement("option"); o.value = a; o.textContent = `${a}: ${n} (${s} byte${s>1?"s":""})`; o.dataset.size = s; regSel.appendChild(o); });
  regSel.value = 42;
  const hex = b => b.toString(16).toUpperCase().padStart(2,"0");
  function build(){
    const ins = $("#pk_ins", root).value, id = clamp(parseInt($("#pk_id", root).value)||0, 0, 254);
    const addr = parseInt(regSel.value), size = parseInt(regSel.selectedOptions[0].dataset.size);
    const val = parseInt($("#pk_val", root).value)||0;
    let instr, params = [], labels = [];
    const le = v => size === 2 ? [v & 255, (v >> 8) & 255] : [v & 255];
    $("#pk_valrow", root).classList.toggle("hidden", ins === "ping" || ins === "read");
    $("#pk_syncrow", root).classList.toggle("hidden", ins !== "sync");
    $("#pk_idrow", root).classList.toggle("hidden", ins === "sync");
    $("#pk_regrow", root).classList.toggle("hidden", ins === "ping");
    let sid = id;
    if (ins === "ping"){ instr = 1; }
    else if (ins === "read"){ instr = 2; params = [addr, size]; labels = ["address","length"]; }
    else if (ins === "write"){ instr = 3; params = [addr, ...le(val)]; labels = ["address"].concat(size===2?["value lo","value hi"]:["value"]); }
    else { instr = 0x83; sid = 0xFE; params = [addr, size]; labels = ["address","bytes each"];
      ($("#pk_sync", root).value || "").split(/[\s,;]+/).filter(Boolean).forEach(pair => { const [i, v] = pair.split(":").map(Number);
        if (!isNaN(i) && !isNaN(v)){ params.push(i & 255, ...le(v)); labels.push("id "+i, ...(size===2?["lo","hi"]:["value"])); } }); }
    const body = [sid, params.length + 2, instr, ...params];
    const chk = (~body.reduce((a,b) => a+b, 0)) & 255;
    const bytes = [0xFF, 0xFF, ...body, chk];
    const names = ["header","header", sid===0xFE ? "ID (all)" : "ID", "LEN", "INSTR", ...labels, "checksum"];
    const cls = ["h","h","","","i", ...labels.map(()=>""), "c"];
    $("#pk_out", root).innerHTML = bytes.map((b,i) => `<div class="b ${cls[i]}">${hex(b)}<small>${names[i]}</small></div>`).join("");
    $("#pk_line", root).textContent = bytes.map(hex).join(" ");
    const sum = body.reduce((a,b)=>a+b,0);
    $("#pk_why", root).textContent = `LEN = ${params.length} params + 2 = ${params.length+2}.  Checksum = ~(${body.join(" + ")}) & 0xFF = ~${sum} & 0xFF = ${chk} = 0x${hex(chk)}`
      + (sid === 0xFE ? "\nBroadcast ID 0xFE: the servos act but send no reply." : "");
  }
  ["#pk_ins","#pk_id","#pk_reg","#pk_val","#pk_sync"].forEach(s => $(s, root).addEventListener("input", build));
  build();
  function decode(){
    const txt = $("#pk_dec", root).value.replace(/0x/gi, "").replace(/[^0-9a-fA-F]/g, " ").trim();
    const out = $("#pk_decout", root);
    if (!txt){ out.textContent = ""; return; }
    let b = txt.split(/\s+/).flatMap(t => t.length > 2 ? t.match(/.{1,2}/g) : [t]).map(t => parseInt(t, 16));
    const lines = [];
    const i0 = b.findIndex((v,i) => v === 0xFF && b[i+1] === 0xFF);
    if (i0 < 0){ out.textContent = "No FF FF header found."; return; }
    b = b.slice(i0);
    if (b.length < 6){ out.textContent = "Too short: a packet is at least 6 bytes."; return; }
    const id = b[2], len = b[3], need = 4 + len;
    if (b.length < need){ out.textContent = `LEN says ${len}, so the packet should be ${need} bytes, but only ${b.length} are here.`; return; }
    const third = b[4], params = b.slice(5, 4 + len - 1 + 0), chk = b[3 + len];
    const calc = (~b.slice(2, 3 + len).reduce((a,c)=>a+c,0)) & 255;
    lines.push(`ID ${id}${id===254?" (broadcast)":""}, LEN ${len}, ${params.length} parameter byte(s)`);
    lines.push(`checksum ${hex(chk)} vs computed ${hex(calc)}: ${chk === calc ? "OK ✓" : "BAD ✗ (noise, wrong baud, or a collision)"}`);
    const insNames = {1:"PING",2:"READ",3:"WRITE",4:"REG_WRITE",5:"ACTION",0x82:"SYNC_READ",0x83:"SYNC_WRITE",6:"RESET"};
    if (insNames[third] && (params.length !== 0 || third === 1) && $("#pk_dir", root).value === "req") lines.push(`instruction ${hex(third)} = ${insNames[third]}`);
    else {
      lines.push(`status reply, error byte ${hex(third)}${third ? " (non-zero: check voltage, temperature, overload, angle limits)" : " (no error)"}`);
      if (params.length === 2) lines.push(`2 data bytes, little-endian: ${params[0] | (params[1] << 8)}  (as a position: ${((params[0] | (params[1]<<8))*360/4096).toFixed(1)}°)`);
      if (params.length === 1) lines.push(`1 data byte: ${params[0]}`);
    }
    if (params.length) lines.push("params: " + params.map(hex).join(" "));
    out.textContent = lines.join("\n");
  }
  $("#pk_dec", root).addEventListener("input", decode); $("#pk_dir", root).addEventListener("input", decode); decode();
})();

/* =====================================================================
   TICKS <-> ANGLE (paired servo)
   ===================================================================== */
(function tickLab(){
  const root = $("#ticklab"); if (!root) return;
  function upd(){
    const a = parseFloat($("#tk_ang", root).value)||0, zA = parseInt($("#tk_zA", root).value)||0, zB = parseInt($("#tk_zB", root).value)||0;
    const sB = $("#tk_mirror", root).checked ? -1 : 1;
    const r = parseFloat($("#tk_ratio", root).value)||1;
    const tA = Math.round(zA + r*a*4096/360), tB = Math.round(zB + sB*r*a*4096/360);
    const warn = t => (t < 0 || t > 4095) ? "  <-- outside 0..4095: clamp or recalibrate zero" : "";
    $("#tk_out", root).textContent = `servo A ticks: ${tA}${warn(tA)}\nservo B ticks: ${tB}${warn(tB)}\n1 tick = ${(360/4096/r).toFixed(4)}° of joint  (≈ ${(Math.PI*2/4096/r*150).toFixed(2)} mm at the end of a 15 cm link)`;
  }
  $$("input", root).forEach(i => i.addEventListener("input", upd)); upd();
})();

/* =====================================================================
   SERVO / PD LOOP SIMULATOR
   ===================================================================== */
(function pidLab(){
  const root = $("#pidlab"); if (!root) return;
  const c = $("#pid_canvas", root), out = $("#pid_out", root);
  const keys = ["J","b","kp","kd","ki","delay","tmax","step","grav"];
  function val(k){ return parseFloat($("#pid_"+k, root).value); }
  function sim(){
    const J = val("J"), b = val("b"), kp = val("kp"), kd = val("kd"), ki = val("ki"), delay = val("delay")/1000, tmax = val("tmax"), A = rad(val("step")), mgr = val("grav");
    keys.forEach(k => { const el = $("#pid_"+k, root); const v = el.parentElement.querySelector(".v"); if (v) v.textContent = el.value; });
    const dt = 0.0002, T = 0.6, n = Math.round(T/dt), lag = Math.round(delay/dt);
    let th = 0, w = 0, I = 0; const ref = [], ths = [], taus = []; const thH = [], wH = [];
    for (let i=0;i<n;i++){
      const t = i*dt, r = t >= 0.05 ? A : 0;
      thH.push(th); wH.push(w);
      // the controller only sees the angle and speed from `delay` ago (a loop closed through the bus)
      const thm = i >= lag ? thH[i-lag] : 0, wm = i >= lag ? wH[i-lag] : 0;
      const e = r - thm; I += e*dt;
      let tau = kp*e - kd*wm + ki*I; tau = clamp(tau, -tmax, tmax);
      const acc = (tau - b*w - mgr*Math.cos(th)) / J;
      w += acc*dt; th += w*dt;
      if (i % 10 === 0){ ref.push([t, r]); ths.push([t, th]); taus.push([t, tau]); }
    }
    // metrics on the step
    const post = ths.filter(p => p[0] >= 0.05), fin = post[post.length-1][1];
    const t10 = post.find(p => p[1] >= 0.1*A), t90 = post.find(p => p[1] >= 0.9*A);
    const peak = Math.max(...post.map(p => p[1]));
    let settle = null; for (let i=post.length-1;i>=0;i--){ if (Math.abs(post[i][1]-A) > Math.max(0.02*Math.abs(A), rad(0.1))){ settle = post[i][0] - 0.05; break; } }
    const sat = taus.some(p => Math.abs(p[1]) >= tmax*0.999);
    out.textContent = `rise 10-90%: ${t10 && t90 ? ((t90[0]-t10[0])*1000).toFixed(0)+" ms" : "never reaches 90%"}   overshoot: ${Math.max(0,(peak-A)/A*100).toFixed(1)}%   settle (2%): ${settle === null ? "-" : (settle*1000).toFixed(0)+" ms"}   final error: ${deg(A-fin).toFixed(2)}°${sat ? "\nTorque hit the limit (saturation): the loop is no longer linear, so tuning rules stop applying." : ""}`
      + `\nnatural frequency ≈ ${Math.sqrt(kp/J).toFixed(0)} rad/s, damping ratio ≈ ${((kd+b)/(2*Math.sqrt(kp*J))).toFixed(2)} (ignores delay, gravity and limits)`;
    // plot
    const {ctx, w: W, h: H} = fitCanvas(c, 260); ctx.clearRect(0,0,W,H);
    const pad = 36, ymax = Math.max(A*1.6, peak*1.1, rad(1)), ymin = Math.min(0, ...ths.map(p=>p[1]))*1.1;
    const X = t => pad + (W-pad-10)*t/T, Y = v => H-24 - (H-34)*(v-ymin)/(ymax-ymin);
    ctx.strokeStyle = css("--line"); ctx.fillStyle = css("--muted"); ctx.font = "11px sans-serif"; ctx.lineWidth = 1;
    for (let t=0;t<=T+1e-9;t+=0.1){ ctx.beginPath(); ctx.moveTo(X(t), 10); ctx.lineTo(X(t), H-24); ctx.stroke(); ctx.fillText((t*1000).toFixed(0)+" ms", X(t)-14, H-8); }
    const line = (pts, col, wdt, map) => { ctx.strokeStyle = col; ctx.lineWidth = wdt; ctx.beginPath(); pts.forEach((p,i) => { const x = X(p[0]), y = map(p[1]); i ? ctx.lineTo(x,y) : ctx.moveTo(x,y); }); ctx.stroke(); };
    const tmapY = v => H-24 - (H-34)*(v+tmax)/(2*tmax);
    line(taus, css("--warn"), 1, tmapY);
    line(ref, css("--muted"), 1.5, Y); line(ths, css("--accent"), 2.5, Y);
    ctx.fillStyle = css("--accent"); ctx.fillText("angle", W-150, 20); ctx.fillStyle = css("--muted"); ctx.fillText("command", W-105, 20); ctx.fillStyle = css("--warn"); ctx.fillText("torque", W-50, 20);
  }
  keys.forEach(k => $("#pid_"+k, root).addEventListener("input", sim));
  $$("[data-pidpreset]", root).forEach(b => b.addEventListener("click", () => {
    const p = JSON.parse(b.dataset.pidpreset); Object.entries(p).forEach(([k,v]) => $("#pid_"+k, root).value = v); sim(); }));
  redrawers.push(sim); sim();
})();

/* =====================================================================
   A010 DEPTH CALCULATOR
   ===================================================================== */
(function depthLab(){
  const root = $("#depthlab"); if (!root) return;
  function upd(){
    const p = parseFloat($("#dp_p", root).value), unit = parseInt($("#dp_unit", root).value), u = parseFloat($("#dp_u", root).value), v = parseFloat($("#dp_v", root).value);
    const table = parseFloat($("#dp_table", root).value);
    const d = unit === 0 ? Math.pow(p/5.1, 2) : p*unit;
    const step = unit === 0 ? (Math.pow((p+1)/5.1,2) - d) : unit;
    const fx = 50/Math.tan(rad(35)), fy = 50/Math.tan(rad(30));
    const X = (u-49.5)*d/fx, Y = (v-49.5)*d/fy;
    const ray = Math.sqrt(1 + ((u-49.5)/fx)**2 + ((v-49.5)/fy)**2);
    $("#dp_out", root).textContent =
      `distance d = ${d.toFixed(1)} mm   (one raw step here = ${step.toFixed(1)} mm)\n`+
      `if d is depth along the optical axis: X = ${X.toFixed(1)} mm, Y = ${Y.toFixed(1)} mm, Z = ${d.toFixed(1)} mm\n`+
      `if d is the straight-line (radial) distance: Z = d / ${ray.toFixed(3)} = ${(d/ray).toFixed(1)} mm\n`+
      `object height on a table ${table} mm away (straight-down camera, axis-depth): ${(table - d).toFixed(1)} mm`;
  }
  $$("input,select", root).forEach(i => i.addEventListener("input", upd)); upd();
})();

/* =====================================================================
   LATENCY BUDGET
   ===================================================================== */
(function latLab(){
  const root = $("#latlab"); if (!root) return;
  function upd(){
    const fps = parseFloat($("#lt_fps", root).value), inf = parseFloat($("#lt_inf", root).value), link = parseFloat($("#lt_link", root).value),
      loop = parseFloat($("#lt_loop", root).value), servo = parseFloat($("#lt_servo", root).value), speed = parseFloat($("#lt_speed", root).value);
    $$(".v", root).forEach(s => { const i = s.parentElement.querySelector("input"); if (i) s.textContent = i.value; });
    const frame = 1000/fps;
    const avg = frame/2 + inf + link + loop/2 + servo, worst = frame + inf + link + loop + servo;
    $("#lt_out", root).textContent =
      `average age of the arm's motion vs the real object: ${avg.toFixed(0)} ms   (worst case ${worst.toFixed(0)} ms)\n`+
      `an object moving ${speed} mm/s is ~${(speed*avg/1000).toFixed(0)} mm ahead of where the arm is aiming\n`+
      `new information arrives every ${frame.toFixed(0)} ms, so the control loop must smooth between updates`+
      (speed*avg/1000 > 20 ? `\n→ Too much lag for a 2 cm grasp tolerance. Predict ahead (velocity estimate) or slow the object.` : `\n→ Fine for a gripper with ~2 cm tolerance.`);
  }
  $$("input", root).forEach(i => i.addEventListener("input", upd)); upd();
})();

/* =====================================================================
   TRAINING METHOD CHOOSER
   ===================================================================== */
(function chooser(){
  const root = $("#chooser"); if (!root) return;
  function upd(){
    const task = $("#ch_task", root).value, demo = $("#ch_demo", root).value, gpu = $("#ch_gpu", root).value;
    let rec = [];
    if (task === "fixed") rec.push("<b>Teach and replay.</b> Record waypoints by hand, replay with smooth timing. No learning needed, works today.");
    if (task === "vision") rec.push("<b>Classical pipeline first:</b> detect → table coordinates → IK → scripted grasp. It's debuggable and teaches you the most. Add learning only where it fails.");
    if (task === "dexterous") rec.push("<b>Imitation learning (ACT)</b> is the practical choice for messy, hard-to-script tasks like folding or stacking.");
    if (task === "reach") rec.push("<b>RL in simulation</b> (PPO in MuJoCo) is a great way to learn RL; for a real reach task, IK already solves it exactly.");
    if (task !== "fixed" && task !== "reach"){
      if (demo === "none") rec.push("You need a way to demonstrate: build a cheap <b>leader arm</b> (same joints, servos with torque off) or use gamepad teleop through IK.");
      else rec.push("Record <b>~50 demonstrations</b> with varied object positions (LeRobot's tutorial suggests at least 50, about 10 per location).");
    }
    if (task === "dexterous" || task === "vision"){
      if (gpu === "cpu") rec.push("Training ACT on a CPU is very slow. Rent an NVIDIA GPU by the hour for training, and run the policy on your PC.");
      if (gpu === "amd") rec.push("Your RX 9070 can train with PyTorch on ROCm (Linux: ROCm 6.4.1+; AMD also lists WSL2 and a Windows PyTorch edition). LeRobot doesn't document AMD, so expect some fiddling; fall back to a rented NVIDIA GPU if it fights you.");
      if (gpu === "nvidia") rec.push("A rented NVIDIA GPU trains a first ACT policy in a few hours (LeRobot's guide says several hours), depending on how many steps you run and the GPU. Hugging Face Jobs and Google Colab are the low-setup options they point to.");
    }
    $("#ch_out", root).innerHTML = rec.map(r => `<p>${r}</p>`).join("");
  }
  $$("select", root).forEach(s => s.addEventListener("input", upd)); upd();
})();

/* =====================================================================
   INTERVIEW FLASHCARDS
   ===================================================================== */
(function flash(){
  const root = $("#flash"); if (!root || !window.FLASHCARDS) return;
  const grid = $("#fc_grid", root); const known = store.get("known", {});
  let cat = "All";
  const cats = ["All", ...new Set(FLASHCARDS.map(c => c.cat))];
  const bar = $("#fc_cats", root);
  cats.forEach(c => { const b = document.createElement("button"); b.textContent = c; b.addEventListener("click", () => { cat = c; render(); }); bar.appendChild(b); });
  function render(){
    $$("button", bar).forEach(b => b.classList.toggle("on", b.textContent === cat));
    grid.innerHTML = "";
    FLASHCARDS.forEach((c, i) => { if (cat !== "All" && c.cat !== cat) return;
      const d = document.createElement("div"); d.className = "fc" + (known[i] ? " known" : ""); d.dataset.i = i;
      d.innerHTML = `<div class="cat">${c.cat}</div><div class="q"><b>${c.q}</b></div><div class="ans">${c.a}<div class="row" style="margin-top:8px"><button class="kn">${known[i] ? "Mark as not known" : "I know this"}</button></div></div>`;
      d.addEventListener("click", ev => { if (ev.target.classList.contains("kn")){ known[i] = !known[i]; store.set("known", known); render(); return; } d.classList.toggle("open"); });
      grid.appendChild(d); });
    $("#fc_count", root).textContent = `${Object.values(known).filter(Boolean).length} of ${FLASHCARDS.length} marked known`;
  }
  $("#fc_rand", root).addEventListener("click", () => {
    const pool = FLASHCARDS.map((c,i) => i).filter(i => !known[i] && (cat === "All" || FLASHCARDS[i].cat === cat));
    if (!pool.length) return; const i = pool[Math.floor(Math.random()*pool.length)];
    $("#fc_mock", root).innerHTML = `<div class="callout"><p class="small">${FLASHCARDS[i].cat}</p><p><b>${FLASHCARDS[i].q}</b></p><p class="small">Answer out loud for 60-90 seconds, then open the card below to compare.</p></div>`;
    render(); const el = grid.querySelector(`[data-i="${i}"]`); if (el){ el.scrollIntoView({block:"center"}); el.style.outline = "2px solid var(--accent)"; setTimeout(()=>el.style.outline="", 2500); }
  });
  render();
})();
})();
