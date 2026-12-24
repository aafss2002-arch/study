/* UroTrack Vision — محرك التحليل. يعمل في Web Worker وفي Node للاختبار.
   المدخل: إطارات رمادية بعرض ~960 بكسل مع زمن كل إطار. لا يقيس حجمًا ولا مل/ثانية. */
(function (root) {
'use strict';
const VERSION = '1.0.0';
const P = {            // المعاملات كلها هنا ليسهل مراجعتها
  colStep: 4,          // بكسل بين كل عمودين على مسار التيار
  half: 2,             // نصف عرض نافذة التيار
  flankIn: 9, flankOut: 14, // نافذتا الخلفية على جانبي التيار
  maxDy: 2, dyCost: 0.6,    // نعومة المسار (برمجة ديناميكية)
  minRel: 0.18,        // أدنى وفرة نسبةً إلى وسيط التيار، حتى لا يُحسب اضطراب الماء تيارًا
  absThr: 1.8,         // أدنى تباين حركي (درجة رمادية) لعدّ العمود حاضرًا
  entryFrac: 0.35,     // الجزء القريب من جهة الدخول
  onFrac: 0.22,        // نسبة الأعمدة الحاضرة لعدّ التيار موجودًا
  solidFrac: 0.75, weakFrac: 0.6,      // نسبة الأعمدة لعدّ التيار متصلًا بصريًا
  minGap: 0.20,        // أقل انقطاع يُسجَّل بالثواني
  minBranch: 0.30      // أقل مدة لتفرع مستمر
};
const med = a => { if (!a.length) return NaN; const b = Float64Array.from(a).sort(), n = b.length; return n % 2 ? b[(n - 1) / 2] : (b[n / 2 - 1] + b[n / 2]) / 2; };
const q = (a, p) => { if (!a.length) return NaN; const b = Float64Array.from(a).sort(); return b[Math.min(b.length - 1, Math.max(0, Math.round(p * (b.length - 1))))]; };
const mean = a => a.length ? a.reduce((x, y) => x + y, 0) / a.length : NaN;

/* توجيه المنطقة بحيث يدخل التيار دائمًا من اليمين */
function orient(cv, m, entry) {
  const o = new cv.Mat();
  if (entry === 'left') cv.flip(m, o, 1);
  else if (entry === 'bottom') cv.transpose(m, o);
  else if (entry === 'top') { const t = new cv.Mat(); cv.transpose(m, t); cv.flip(t, o, 1); t.delete(); }
  else m.copyTo(o);
  return o;
}
function unorient(x, y, W, H, entry) { // من إحداثيات موجّهة إلى إحداثيات المنطقة
  if (entry === 'left') return [W - 1 - x, y];
  if (entry === 'bottom') return [y, x];
  if (entry === 'top') return [y, W - 1 - x];
  return [x, y];
}

class Analyzer {
  constructor(cv, cfg) { // cfg: {w,h,roi:[x,y,w,h],water:[..]|null,entry,scale}
    this.cv = cv; this.c = Object.assign({ entry: 'right', scale: 1 }, cfg); this.rows = []; this.prev = null; this.ref = null;
    const [rx, ry, rw, rh] = this.c.roi.map(Math.round);
    this.roi = [Math.max(0, rx), Math.max(0, ry), 0, 0];
    this.roi[2] = Math.min(rw, cfg.w - this.roi[0]); this.roi[3] = Math.min(rh, cfg.h - this.roi[1]);
    const vert = this.c.entry === 'top' || this.c.entry === 'bottom';
    this.W = vert ? this.roi[3] : this.roi[2]; this.H = vert ? this.roi[2] : this.roi[3];
    this.N = Math.floor(this.W / P.colStep);
    this.waterCol = new Uint8Array(this.N); this.wm = new Uint8Array(this.W * this.H);
    if (this.c.water) { const m = cv.Mat.zeros(this.roi[3], this.roi[2], cv.CV_8U), [a, b, c, d] = this.c.water, pad = 5;
      const x0 = Math.max(0, a - this.roi[0] - pad), y0 = Math.max(0, b - this.roi[1] - pad),
        x1 = Math.min(this.roi[2], a - this.roi[0] + c + pad), y1 = Math.min(this.roi[3], b - this.roi[1] + d + pad);
      if (x1 > x0 && y1 > y0) cv.rectangle(m, new cv.Point(x0, y0), new cv.Point(x1 - 1, y1 - 1), new cv.Scalar(1), -1);
      const o = orient(cv, m, this.c.entry); this.wm.set(o.data); m.delete(); o.delete(); }
  }
  /* تتبع إزاحة المرحاض نفسه: إطار لإطار من نقاط قرب الحوض، مع تصحيح الانجراف نسبةً إلى الإطار المرجعي */
  _points(g) { const cv = this.cv, m = cv.Mat.zeros(g.rows, g.cols, cv.CV_8U), [x, y, a, b] = this.roi, [dx, dy] = this.off || [0, 0];
    cv.rectangle(m, new cv.Point(x + dx - a * .45 | 0, y + dy - b * .3 | 0), new cv.Point(x + dx + a * 1.05 | 0, y + dy + b * 1.15 | 0), new cv.Scalar(255), -1);
    const p = new cv.Mat(); cv.goodFeaturesToTrack(g, p, 140, 0.004, 8, m, 5); m.delete(); return p; }
  _flow(A, B, p) { const cv = this.cv, n = new cv.Mat(), st = new cv.Mat(), er = new cv.Mat(), o = []; if (p.rows < 6) return o;
    cv.calcOpticalFlowPyrLK(A, B, p, n, st, er, new cv.Size(21, 21), 3); for (let i = 0; i < st.rows; i++) if (st.data[i]) o.push([n.data32F[2*i] - p.data32F[2*i], n.data32F[2*i+1] - p.data32F[2*i+1]]);
    n.delete(); st.delete(); er.delete(); return o; }
  _vote(d, tol) { // أكبر تجمع متوافق من الإزاحات
    let best = []; for (const c of d) { const r = d.filter(v => Math.hypot(v[0]-c[0], v[1]-c[1]) < tol); if (r.length > best.length) best = r; }
    return { v: [med(best.map(v => v[0])), med(best.map(v => v[1]))], n: best.length, f: d.length ? best.length / d.length : 0 }; }
  _shift(g, dx, dy) { const cv = this.cv, M = cv.matFromArray(2, 3, cv.CV_64F, [1, 0, -dx, 0, 1, -dy]), o = new cv.Mat();
    cv.warpAffine(g, o, M, new cv.Size(g.cols, g.rows), cv.INTER_LINEAR, cv.BORDER_REPLICATE); M.delete(); return o; }
  _template(g) { const w = this.c.water; if (!w) return; const p = 22, x = Math.max(0, w[0] - p), y = Math.max(0, w[1] - p);
    this.tr = [x, y, Math.min(this.c.w - x, w[2] + 2 * p), Math.min(this.c.h - y, w[3] + 2 * p)]; const r = g.roi(new this.cv.Rect(...this.tr)); this.tpl = r.clone(); r.delete(); }
  _anchor(g) { // مرجع ثابت: حافة الماء إن حُددت، وإلا نقاط الإطار الأول
    if (this.tpl) { const cv = this.cv, m = 26, [x, y, a, b] = this.tr, X = Math.round(x + this.off[0]) - m, Y = Math.round(y + this.off[1]) - m;
      const x0 = Math.max(0, X), y0 = Math.max(0, Y), x1 = Math.min(g.cols, X + a + 2 * m), y1 = Math.min(g.rows, Y + b + 2 * m); if (x1 - x0 <= a || y1 - y0 <= b) return;
      const R = g.roi(new cv.Rect(x0, y0, x1 - x0, y1 - y0)), o = new cv.Mat(); cv.matchTemplate(R, this.tpl, o, cv.TM_CCOEFF_NORMED); const r = cv.minMaxLoc(o); R.delete(); o.delete(); this.anchor = r.maxVal;
      if (r.maxVal > .55) { this.off[0] += (x0 + r.maxLoc.x - x - this.off[0]) * .4; this.off[1] += (y0 + r.maxLoc.y - y - this.off[1]) * .4; }
    } else { const s = this._shift(g, ...this.off), v = this._vote(this._flow(this.ref, s, this.rp).filter(v => Math.hypot(...v) < 6), 1.2); s.delete(); if (v.n >= 12) { this.off[0] += v.v[0] * .4; this.off[1] += v.v[1] * .4; } }
  }
  _stabilize(g) {
    let f = 1; this.k = (this.k || 0) + 1;
    if (!this.ref) { this.off = [0, 0]; this.ref = g.clone(); this.rp = this._points(g); this.last = g.clone(); this.lp = this._points(g); this._template(g); }
    else { const r = this._vote(this._flow(this.last, g, this.lp), .6); f = r.f;
      this.lastRaw = this.last; const okv = r.n >= 5 && Math.hypot(...r.v) < 40; this.step = okv ? r.v : [0, 0];
      if (okv) { this.off[0] += r.v[0]; this.off[1] += r.v[1]; } else f = 0;
      this.last = g.clone(); if (this.k % 6 === 0) { this.lp.delete(); this.lp = this._points(g); }
      else { const p = this.lp.data32F; for (let i = 0; i < p.length; i += 2) { p[i] += r.n ? r.v[0] : 0; p[i+1] += r.n ? r.v[1] : 0; } }
      if (this.k % 5 === 0) this._anchor(g); }
    const [dx, dy] = this.off; this.lastM = [1, 0, -dx, 0, 1, -dy];
    return { img: this._shift(g, dx, dy), inl: f, shift: Math.hypot(dx, dy) };
  }
  push(gray, t) {
    const cv = this.cv, g = new cv.Mat(this.c.h, this.c.w, cv.CV_8U); g.data.set(gray);
    const s = this._stabilize(g); g.delete();
    const rm = s.img.roi(new cv.Rect(...this.roi)), cur = orient(cv, rm, this.c.entry); rm.delete();
    if (this.lastRaw) { // الإطار السابق بالتصحيح نفسه، فلا يظهر من الفرق إلا ما تحرك حقًا
      const p = this._shift(this.lastRaw, this.off[0] - this.step[0], this.off[1] - this.step[1]), r2 = p.roi(new cv.Rect(...this.roi)); this.prev = orient(cv, r2, this.c.entry); r2.delete(); p.delete(); this.lastRaw.delete(); this.lastRaw = null;
      this.rows.push(this._frame(cur, t, s)); this.prev.delete(); this.prev = null; }
    cur.delete(); s.img.delete();
  }
  _frame(cur, t, s) {
    const cv = this.cv, { W, H, N } = this, d = new cv.Mat(); 
    // فرق يتسامح مع إزاحة بكسل واحد، فلا تُحسب حواف الحوض الثابتة حركةً
    const k3 = cv.Mat.ones(3, 3, cv.CV_8U), hi = new cv.Mat(), lw = new cv.Mat(), a1 = new cv.Mat(), a2 = new cv.Mat(); cv.dilate(this.prev, hi, k3); cv.erode(this.prev, lw, k3); cv.subtract(cur, hi, a1); cv.subtract(lw, cur, a2); cv.max(a1, a2, d); [k3, hi, lw, a1, a2].forEach(x => x.delete());
    // إزالة الظلال الناعمة: نطرح المتوسط المحلي الواسع
    const lo = new cv.Mat(); cv.blur(d, lo, new cv.Size(31, 31)); const e = d.data, L = lo.data, wm = this.wm;
    const col = new Float32Array(H), pre = new Float32Array(H + 1), S = new Float32Array(N * H), C = P.colStep;
    for (let k = 0; k < N; k++) { // k=0 عند جهة الدخول
      const x1 = W - k * C, x0 = Math.max(0, x1 - C);
      for (let y = 0; y < H; y++) { let v = 0; for (let x = x0; x < x1; x++) v += e[y * W + x]; col[y] = v / (x1 - x0); }
      for (let y = 0; y < H; y++) pre[y + 1] = pre[y] + col[y];
      const m = (a, b) => { a = Math.max(0, a); b = Math.min(H, b); return b > a ? (pre[b] - pre[a]) / (b - a) : 1e3; };
      for (let y = 0; y < H; y++) { const c = m(y - P.half, y + P.half + 1), f1 = m(y - P.flankOut, y - P.flankIn + 1), f2 = m(y + P.flankIn, y + P.flankOut + 1);
        S[k * H + y] = (y < P.half + 1 || y > H - P.half - 2) ? 0 : c - Math.min(c, Math.max(f1 === 1e3 ? f2 : f1, f2 === 1e3 ? f1 : f2)); }
    }
    // أفضل مسار ناعم
    const D = new Float32Array(N * H), B = new Int8Array(N * H); let wc = 0;
    for (let k = 0; k < N; k++) for (let y = 0; y < H; y++) {
      const wx = Math.max(0, W - k * C - 2), w = wm[y * W + wx] ? .15 : 1, sc = Math.min(S[k * H + y], 25) * w;
      if (!k) { D[y] = sc; continue; } let b = -1e9, bi = 0;
      for (let j = -P.maxDy; j <= P.maxDy; j++) { const yy = y + j; if (yy < 0 || yy >= H) continue; const v = D[(k - 1) * H + yy] - Math.abs(j) * P.dyCost; if (v > b) { b = v; bi = j; } }
      D[k * H + y] = b + sc; B[k * H + y] = bi; }
    const ys = new Int16Array(N); let by = 0; for (let y = 1; y < H; y++) if (D[(N - 1) * H + y] > D[(N - 1) * H + by]) by = y;
    for (let k = N - 1; k >= 0; k--) { ys[k] = by; by += B[k * H + by]; }
    const con = new Float32Array(N), wat = new Uint8Array(N), wid = new Float32Array(N), br = new Float32Array(N);
    let offPix = 0, offN = 0;
    for (let k = 0; k < N; k++) { const y = ys[k], x1 = W - k * C, x0 = Math.max(0, x1 - C); con[k] = S[k * H + y]; wat[k] = wm[y * W + Math.max(0, x1 - 2)];
      // العرض عند نصف الذروة من طاقة الحركة
      let pk = 0, bg = 0; const pr = []; for (let j = -14; j <= 14; j++) { const yy = Math.min(H - 1, Math.max(0, y + j)); let v = 0; for (let x = x0; x < x1; x++) v += e[yy * W + x]; pr.push(v / (x1 - x0)); }
      bg = Math.min(q(pr.slice(0, 6), .5), q(pr.slice(23), .5)); for (let j = 10; j <= 18; j++) pk = Math.max(pk, pr[j]); const hv = bg + (pk - bg) / 2;
      let a = 14, b = 14; while (a > 0 && pr[a - 1] > hv) a--; while (b < 28 && pr[b + 1] > hv) b++; wid[k] = b - a + 1;
      // قمة ثانية منفصلة على جانب المسار
      let s2 = 0; for (let j = 7; j <= 28; j++) for (const g of [-1, 1]) { const yy = y + g * j; if (yy > 2 && yy < H - 3) s2 = Math.max(s2, S[k * H + yy]); }
      br[k] = s2;
    }
    // نقاط متناثرة بعيدة عن المسار وخارج الماء
    for (let k = 0; k < N; k += 1) { const x = Math.max(0, W - k * C - 2), y0 = ys[k]; for (let y = 2; y < H - 2; y += 2) { if (Math.abs(y - y0) < 12 || wm[y * W + x]) continue; offN++; if (e[y * W + x] - L[y * W + x] > 12) offPix++; } }
    d.delete(); lo.delete();
    return { t, inl: s.inl, shift: s.shift, M: this.lastM ? this.lastM.slice() : null, ys, con, wat, wid, br, off: offN ? offPix / offN : 0 };
  }
  finish(audio) { const r = summarize(this.rows, { N: this.N, W: this.W, H: this.H, scale: this.c.scale, entry: this.c.entry, roi: this.roi }, audio); this.dispose(); return r; }
  dispose() { for (const k of ['prev', 'lastRaw', 'ref', 'rp', 'last', 'lp', 'tpl']) if (this[k]) { this[k].delete(); this[k] = null; } }
}

function smooth(a, r) { return a.map((_, i) => med(a.slice(Math.max(0, i - r), i + r + 1))); }
function runs(ts, on) { const o = []; let s = -1; for (let i = 0; i <= on.length; i++) { if (i < on.length && on[i]) { if (s < 0) s = i; } else if (s >= 0) { o.push([ts[s], ts[i - 1], s, i - 1]); s = -1; } } return o; }

function summarize(rows, g, audio) {
  const N = g.N, ne = Math.max(4, Math.round(N * P.entryFrac)), t = rows.map(r => +r.t.toFixed(3));
  // مستوى الضجيج لكل تسجيل: الربيع الأدنى لتباين الأعمدة في كل الإطارات
  const all = []; rows.forEach((r, i) => { if (i % 5 === 0) for (let k = 1; k < ne; k += 2) if (!r.wat[k]) all.push(r.con[k]); });
  const thr = P.absThr, noise = q(all, .02);
  const F = rows.map(r => {
    let e = 0, en = 0, reach = 0, miss = 0; const pres = new Uint8Array(N), w = [];
    for (let k = 0; k < N; k++) { pres[k] = r.con[k] > thr ? 1 : 0; if (k < ne && !r.wat[k]) { en++; e += pres[k]; if (pres[k]) w.push(r.wid[k]); } }
    let last = -1, brn = 0, bn = 0; for (let k = 0; k < N; k++) { if (pres[k]) { if (!r.wat[k] || last >= k - 2) last = k; miss = 0; } else if (!r.wat[k] && ++miss > N * .14) break; }
    let lw = false; if (last >= 0) lw = !!r.wat[last];
    for (let k = 0; k < ne; k++) if (pres[k] && !r.wat[k]) { bn++; if (r.br[k] > .45 * r.con[k] && r.br[k] > thr * 1.6) brn++; }
    return { solid: en ? e / en : 0, reach: last < 0 ? 0 : (last + 1) / N * 100, lw, width: w.length >= 3 ? med(w) : NaN, energy: mean(Array.from(r.con.slice(0, ne))), low: q(Array.from(r.con.slice(1, ne)).filter((_, k) => !r.wat[k + 1]), .3), branch: bn > 5 ? brn / bn : 0, off: r.off, pres };
  });
  const solid = smooth(F.map(f => f.solid), 1), reach = smooth(F.map(f => f.reach), 2);
  const refOn = med(F.filter(f => f.solid > .6).map(f => f.energy)) || 0, es = smooth(F.map(f => f.energy), 1);
  const on = solid.map((v, i) => v > P.onFrac && es[i] > P.minRel * refOn);
  // أزل ومضات أقصر من إطارين
  let rs = runs(t, on).filter(r => r[3] - r[2] >= 1);
  const out = { version: VERSION, params: P, threshold: thr, noise, geometry: g, events: [], warnings: [] };
  const D = t.length ? t[t.length - 1] : 0, dts = t.slice(1).map((x, i) => x - t[i]);
  const step = med(dts) || 0, maxDt = dts.length ? Math.max(...dts) : 0;
  out.sampling = { frames: rows.length, step, fps: step ? 1 / step : 0, maxGap: maxDt };
  out.duration = D;
  if (rs.length) {
    const start = rs[0][0], refE = med(F.filter((f, i) => on[i]).map(f => f.energy)), refL = med(F.filter((f, i) => on[i]).map(f => f.low)) || 1;
    // التماسك = نسبة الأعمدة الحاضرة × وفرة التيار نسبةً إلى وسيطه في التسجيل نفسه
    const smoothLow = f => Math.max(0, f.low) / (P.weakFrac * refL); const coh = F.map(f => f.solid * Math.min(1, f.energy / (P.weakFrac * refE), smoothLow(f) )), sm = smooth(coh, Math.max(2, Math.round(.15 / (step || .033)))); out.coh = sm;
    // بداية المرحلة النهائية: آخر لحظة كان التيار فيها متصلًا بصريًا
    let li = -1; for (const r of runs(t, sm.map((v, i) => v >= P.solidFrac && on[i]))) if (r[1] - r[0] >= .5) li = r[3];
    const end = rs[rs.length - 1][1], main = li >= 0 ? Math.min(t[li], end) : start;
    const gaps = []; for (let i = 1; i < rs.length; i++) { const a = rs[i - 1][1], b = rs[i][0]; if (b - a - step >= P.minGap) gaps.push([a, b]); }
    for (const [a, b] of gaps) out.events.push({ type: a >= main ? 'drip_gap' : 'gap', a, b });
    const bf = runs(t, smooth(F.map(f => f.branch), 3).map((v, i) => v > .5 && t[i] <= main)).filter(r => r[1] - r[0] >= P.minBranch);
    bf.forEach(r => out.events.push({ type: 'branch', a: r[0], b: r[1] }));
    const inside = t.map((x, i) => x >= start && x <= main ? i : -1).filter(i => i >= 0);
    const offBase = q(F.map(f => f.off), .1), sp = runs(t, smooth(F.map(f => f.off), 3).map((v, i) => v > Math.max(.01, offBase * 4) && t[i] >= start && t[i] <= end)).filter(r => r[1] - r[0] >= .25);
    sp.forEach(r => out.events.push({ type: 'spray', a: r[0], b: r[1] }));
    out.start = start; out.mainEnd = main; out.end = end;
    out.cutStart = start - t[0] < .3; out.cutEnd = D - end < .3;
    const wd = inside.map(i => F[i].width).filter(isFinite), th = (a, b) => med(inside.filter(i => t[i] >= start + (main - start) * a && t[i] < start + (main - start) * b).map(i => reach[i]));
    const rm = med(inside.map(i => reach[i])); let fi = inside[0]; for (const i of inside) if (reach[i] >= .8 * rm) fi = i; const fade = t[fi];
    out.fadeStart = fade;
    out.metrics = { fade: end - fade, total: end - start, continuous: main - start, terminal: end - main, gaps: out.events.filter(e => e.type === 'gap').length,
      gapTime: out.events.filter(e => e.type === 'gap').reduce((s, e) => s + e.b - e.a, 0), widthPx: med(wd), widthIqr: [q(wd, .25), q(wd, .75)],
      reachFirst: th(0, .334), reachMid: th(.333, .667), reachLast: th(.666, 1.01), solidMed: med(inside.map(i => F[i].solid)) * 100,
      branchTime: bf.reduce((s, r) => s + r[1] - r[0], 0), sprayTime: sp.reduce((s, r) => s + r[1] - r[0], 0) };
  } else { out.metrics = null; out.warnings.push('no_stream'); }
  if (out.cutStart) out.warnings.push('cut_start'); if (out.cutEnd) out.warnings.push('cut_end');
  if (step > .06) out.warnings.push('low_fps'); if (maxDt > .25) out.warnings.push('dropped');
  const inl = med(rows.map(r => r.inl)), shifts = rows.map(r => r.shift); out.camera = { inliers: inl, shiftMax: q(shifts, .98) };
  if (inl < .12) out.warnings.push('unstable'); if (out.camera.shiftMax > 60) out.warnings.push('moved');
  const er = F.filter((f, i) => on[i]).map(f => f.energy); out.contrast = med(er); if (out.contrast < P.absThr * 2) out.warnings.push('low_contrast');
  if (audio && audio.env.length && out.metrics) { out.audio = audioCheck(audio, out); if (out.audio.reliable && Math.abs(out.audio.end - out.end) > 1) out.warnings.push('audio_mismatch'); }
  const hard = ['no_stream', 'unstable', 'low_fps'], softN = out.warnings.filter(w => ['dropped', 'moved', 'low_contrast', 'audio_mismatch'].includes(w)).length;
  out.quality = out.warnings.some(w => hard.includes(w)) ? 'reject' : softN >= 2 ? 'low' : softN || out.cutStart || out.cutEnd ? 'medium' : 'good';
    // السلاسل الزمنية ومسار التيار للعرض
  out.series = { t, solid: solid.map(v => Math.round(v * 100)), coh: (out.coh || solid).map(v => Math.round(v * 100)), reach: reach.map(v => Math.round(v)), lw: F.map(f => f.lw ? 1 : 0), width: smooth(F.map(f => isFinite(f.width) ? f.width : 0), 2).map(v => +v.toFixed(1)), energy: F.map(f => +f.energy.toFixed(2)) };
  out.paths = rows.map((r, i) => { const o = []; for (let k = 0; k < N; k += 2) { let [x, y] = unorient(g.W - k * P.colStep - 2, r.ys[k], g.W, g.H, g.entry); x += g.roi[0]; y += g.roi[1];
      if (r.M) { const M = r.M, a = M[0], b = M[3], s = a * a + b * b, u = x - M[2], v = y - M[5]; x = (a * u + b * v) / s; y = (-b * u + a * v) / s; } o.push(Math.round(x), Math.round(y), F[i].pres[k] ? 1 : 0); } return o; });
  delete out.coh; return out;
}

/* الصوت: مغلّف الطاقة فوق 1 كيلوهرتز. مساعد فقط ولا يغيّر نتيجة الصورة. */
function audioEnvelope(x, sr, hop = .1) {
  const a = Math.exp(-2 * Math.PI * 1000 / sr), n = Math.round(sr * hop), env = []; let py = 0, px = 0, p2 = 0, y2 = 0, s = 0, c = 0;
  for (let i = 0; i < x.length; i++) { const y = a * (py + x[i] - px); px = x[i]; py = y; const z = a * (y2 + y - p2); p2 = y; y2 = z; s += z * z; if (++c === n) { env.push(10 * Math.log10(s / n + 1e-12)); s = 0; c = 0; } }
  return { hop, env: env.map(v => +v.toFixed(1)) };
}
function audioCheck(au, o) {
  const at = i => (i + .5) * au.hop, post = au.env.filter((_, i) => at(i) > o.end + .4), fl = au.env.filter((_, i) => at(i) >= o.start && at(i) <= o.mainEnd);
  if (post.length < 5 || fl.length < 5) return { reliable: false, reason: 'لا يوجد صمت كافٍ بعد التوقف للمقارنة', hop: au.hop, env: au.env };
  const base = med(post), lev = med(fl), thr = base + Math.max(3, (lev - base) * .4); let e = -1; au.env.forEach((v, i) => { if (v > thr && at(i) < o.end + 3) e = i; });
  return { reliable: lev - base > 4, reason: lev - base > 4 ? '' : 'صوت التيار قريب من ضجيج الغرفة', base, level: lev, end: at(e) + au.hop / 2, hop: au.hop, env: au.env };
}

/* اقتراح أولي للمنطقة والماء وجهة الدخول؛ يراجعه المستخدم ويعدّله */
function autoCalibrate(cv, frames, w, h) { // frames: [{rgba:[a,b]}] أزواج إطارات متجاورة
  let water = null;
  const src = new cv.Mat(h, w, cv.CV_8UC4); src.data.set(frames[0].rgba[0]);
  const rgb = new cv.Mat(), hsv = new cv.Mat(), mask = new cv.Mat(); cv.cvtColor(src, rgb, cv.COLOR_RGBA2RGB); cv.cvtColor(rgb, hsv, cv.COLOR_RGB2HSV);
  const lo = new cv.Mat(h, w, hsv.type(), [15, 60, 50, 0]), hi = new cv.Mat(h, w, hsv.type(), [48, 255, 255, 255]); cv.inRange(hsv, lo, hi, mask);
  const k = cv.Mat.ones(7, 7, cv.CV_8U); cv.morphologyEx(mask, mask, cv.MORPH_CLOSE, k); cv.morphologyEx(mask, mask, cv.MORPH_OPEN, k);
  const lb = new cv.Mat(), st = new cv.Mat(), ce = new cv.Mat(), n = cv.connectedComponentsWithStats(mask, lb, st, ce); let bs = 0;
  for (let i = 1; i < n; i++) { const [x, y, ww, hh, a] = [0, 1, 2, 3, 4].map(j => st.intAt(i, j)), cx = x + ww / 2, cy = y + hh / 2, edge = x < 3 || y < 3 || x + ww > w - 3 || y + hh > h - 3;
    if (edge || a < w * h * .002 || a / (ww * hh) < .45) continue; const sc = a * (1 - Math.hypot(cx / w - .5, cy / h - .5)); if (sc > bs) { bs = sc; water = [x, y, ww, hh]; } }
  [src, rgb, hsv, mask, lo, hi, k, lb, st, ce].forEach(x => x.delete());
  let roi = [w * .12, h * .12, w * .76, h * .76];
  if (water) { const cx = water[0] + water[2] / 2, cy = water[1] + water[3] / 2, s = Math.max(water[2], water[3]); const x0 = Math.max(0, cx - 2.6 * s), x1 = Math.min(w, cx + 2.6 * s), y0 = Math.max(0, cy - 1.45 * s), y1 = Math.min(h, cy + 1.45 * s); roi = [x0, y0, x1 - x0, y1 - y0]; }
  roi = roi.map(Math.round);
  // جهة الدخول: نجرّب الجهات الأربع ونختار الأعلى تباينًا قرب الحافة
  let best = 'right', bv = -1; const score = {};
  const gray = d => { const o = new Uint8Array(w * h); for (let i = 0; i < o.length; i++) o[i] = (d[4 * i] * 77 + d[4 * i + 1] * 150 + d[4 * i + 2] * 29) >> 8; return o; };
  for (const en of ['right', 'left', 'bottom', 'top']) { let v = 0; for (const f of frames) { const a = new Analyzer(cv, { w, h, roi, water, entry: en }); a.push(gray(f.rgba[0]), 0); a.push(gray(f.rgba[1]), .033); const r = a.rows[0], ne = Math.round(a.N * .3); for (let i = 0; i < ne; i++) if (!r.wat[i] && r.con[i] > P.absThr) v += 1 / ne; a.dispose(); } score[en] = v; if (v > bv) { bv = v; best = en; } }
  return { roi, water, entry: best, score };
}
const API = { VERSION, P, Analyzer, summarize, audioEnvelope, autoCalibrate, med, q };
if (typeof module !== 'undefined' && module.exports) module.exports = API; else root.UTEngine = API;
})(typeof self !== 'undefined' ? self : globalThis);
