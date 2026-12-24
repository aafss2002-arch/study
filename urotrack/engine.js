/* UroTrack Vision — محرك التحليل. يعمل في Web Worker وفي Node للاختبار.
   المدخل: إطارات رمادية بعرض ~960 بكسل مع زمن كل إطار. لا يقيس حجمًا ولا مل/ثانية. */
(function (root) {
'use strict';
const VERSION = '1.3.0';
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

/* تحويلات تشابه 2×3: [a,b,c,d,e,f] => x'=ax+by+c, y'=dx+ey+f */
const ID = [1, 0, 0, 0, 1, 0];
const mul = (P, Q) => [P[0]*Q[0]+P[1]*Q[3], P[0]*Q[1]+P[1]*Q[4], P[0]*Q[2]+P[1]*Q[5]+P[2], P[3]*Q[0]+P[4]*Q[3], P[3]*Q[1]+P[4]*Q[4], P[3]*Q[2]+P[4]*Q[5]+P[5]];
const inv = M => { const D = M[0]*M[4]-M[1]*M[3], a = M[4]/D, b = -M[1]/D, d = -M[3]/D, e = M[0]/D; return [a, b, -(a*M[2]+b*M[5]), d, e, -(d*M[2]+e*M[5])]; };
const app = (M, x, y) => [M[0]*x+M[1]*y+M[2], M[3]*x+M[4]*y+M[5]];
function fitSimilarity(src, dst, tol) { // RANSAC حتمي: النتيجة نفسها كل مرة
  const n = src.length; if (n < 6) return null; let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const solve = I => { let mx = 0, my = 0, ux = 0, uy = 0, a = 0, b = 0, s = 0; const m = I.length; for (const i of I) { mx += src[i][0]; my += src[i][1]; ux += dst[i][0]; uy += dst[i][1]; } mx/=m; my/=m; ux/=m; uy/=m; for (const i of I) { const x = src[i][0]-mx, y = src[i][1]-my, u = dst[i][0]-ux, v = dst[i][1]-uy; a += x*u+y*v; b += x*v-y*u; s += x*x+y*y; } if (s < 25) return null; a/=s; b/=s; return [a, -b, ux-a*mx+b*my, b, a, uy-b*mx-a*my]; };
  const inl = (M, t) => { const r = []; for (let i = 0; i < n; i++) { const p = app(M, src[i][0], src[i][1]); if (Math.hypot(p[0]-dst[i][0], p[1]-dst[i][1]) < t) r.push(i); } return r; };
  let best = []; for (let k = 0; k < 90; k++) { const i = rnd()*n|0, j = rnd()*n|0; if (i === j) continue; const M = solve([i, j]); if (!M || Math.abs(Math.hypot(M[0], M[3]) - 1) > .12) continue; const r = inl(M, tol); if (r.length > best.length) { best = r; if (r.length > n * .92) break; } }
  if (best.length < 5) return null; let M = solve(best); if (!M) return null; const r = inl(M, tol * .8); if (r.length >= 5) { M = solve(r) || M; best = r; } return { M, n: best.length, f: best.length / n }; }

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
  /* التتبع: تشابه (إزاحة+دوران+تقريب) من إطار لإطار، ثم ردّ إلى إطار مرجعي ثابت، وإعادة تحديد المكان عند الضياع */
  _warp(g, M) { const cv = this.cv, m = cv.matFromArray(2, 3, cv.CV_64F, M), o = new cv.Mat(); cv.warpAffine(g, o, m, new cv.Size(g.cols, g.rows), cv.INTER_LINEAR, cv.BORDER_REPLICATE); m.delete(); return o; }
  _points(g, M) { const cv = this.cv, m = cv.Mat.zeros(g.rows, g.cols, cv.CV_8U), [x, y, a, b] = this.roi, I = inv(M), c = [[-.35, -.3], [1.05, -.3], [1.05, 1.3], [-.35, 1.3]].map(([i, j]) => app(I, x + i * a, y + j * b)), X = c.map(p => p[0]), Y = c.map(p => p[1]);
    cv.rectangle(m, new cv.Point(Math.max(0, Math.min(...X) | 0), Math.max(0, Math.min(...Y) | 0)), new cv.Point(Math.min(g.cols, Math.max(...X) | 0), Math.min(g.rows, Math.max(...Y) | 0)), new cv.Scalar(255), -1); const p = new cv.Mat(); cv.goodFeaturesToTrack(g, p, 150, 0.004, 8, m, 5); m.delete(); return p; }
  _flow(A, B, p, lv = 4) { const cv = this.cv, n = new cv.Mat(), st = new cv.Mat(), er = new cv.Mat(), s = [], d = []; if (p.rows < 6) return { s, d }; cv.calcOpticalFlowPyrLK(A, B, p, n, st, er, new cv.Size(21, 21), lv); for (let i = 0; i < st.rows; i++) if (st.data[i]) { s.push([p.data32F[2*i], p.data32F[2*i+1]]); d.push([n.data32F[2*i], n.data32F[2*i+1]]); } n.delete(); st.delete(); er.delete(); return { s, d }; }
  _small(g) { const cv = this.cv, o = new cv.Mat(); cv.resize(g, o, new cv.Size(Math.round(g.cols / 4), Math.round(g.rows / 4)), 0, 0, cv.INTER_AREA); return o; }
  setRef(g) { const cv = this.cv; this.ref = g.clone(); this.rp = this._points(g, ID); const s = this._small(g), [x, y, a, b] = this.roi, m = .06, x0 = Math.max(0, (x - a * m) / 4 | 0), y0 = Math.max(0, (y - b * m) / 4 | 0), x1 = Math.min(s.cols, (x + a * (1 + m)) / 4 | 0), y1 = Math.min(s.rows, (y + b * (1 + m)) / 4 | 0); this.tr = [x0, y0, x1 - x0, y1 - y0]; const r = s.roi(new cv.Rect(...this.tr)); this.tpl = r.clone(); r.delete(); s.delete(); }
  _locate(img, pad) { // أين يقع الحوض المرجعي في هذه الصورة؟
    const cv = this.cv, s = this._small(img), p = new cv.Mat(), o = new cv.Mat(), P = Math.round(pad / 4); cv.copyMakeBorder(s, p, P, P, P, P, cv.BORDER_REPLICATE); const [x, y, a, b] = this.tr, big = pad > 60, R = big ? p : p.roi(new cv.Rect(x, y, Math.min(p.cols - x, a + 2 * P), Math.min(p.rows - y, b + 2 * P))); cv.matchTemplate(R, this.tpl, o, cv.TM_CCOEFF_NORMED); const r = cv.minMaxLoc(o); if (!big) R.delete(); [s, p, o].forEach(q => q.delete());
    return { dx: (r.maxLoc.x - P + (big ? -x : 0)) * 4, dy: (r.maxLoc.y - P + (big ? -y : 0)) * 4, sc: r.maxVal }; }
  _refine(g, M) { // تصحيح دقيق مقابل الإطار المرجعي
    const w = this._warp(g, M), { s, d } = this._flow(this.ref, w, this.rp, 3), S = [], T = []; s.forEach((p, i) => { if (Math.hypot(d[i][0]-p[0], d[i][1]-p[1]) < 14) { S.push(d[i]); T.push(p); } }); w.delete(); const f = fitSimilarity(S, T, 1.6); return f && f.n >= 12 && f.f > .3 ? f : null; }
  _stabilize(g) {
    this.k = (this.k || 0) + 1; let F = null, f = 0, lost = false; const M0 = this.M;
    if (!this.ref) this.setRef(g);
    if (!this.last) { const L = this._locate(g, 240); this.M = L.sc > .4 ? [1, 0, -L.dx, 0, 1, -L.dy] : ID; const r = this._refine(g, this.M); if (r) this.M = mul(r.M, this.M); f = 1; }
    else { const w = this._flow(this.last, g, this.lp), q = fitSimilarity(w.d, w.s, 1); // من الحالي إلى السابق
      if (q && q.n >= 7 && q.f > .22) { F = q.M; f = q.f; this.M = mul(this.M, F); } else lost = true; }
    let img = this._warp(g, this.M);
    if (lost || this.k % 5 === 0) { let L = this._locate(img, 48); if (L.sc < .55 || lost) { const B = this._locate(g, 240); if (B.sc > Math.max(.5, L.sc + .05)) { this.M = [1, 0, -B.dx, 0, 1, -B.dy]; F = lost ? null : F; L = { dx: 0, dy: 0, sc: B.sc }; } } this.score = L.sc; if (L.sc > .5 && Math.hypot(L.dx, L.dy) > 5) this.M = mul([1, 0, -L.dx, 0, 1, -L.dy], this.M);
      const r = this._refine(g, this.M); if (lost && r && this.score > .6) { this.M = mul(r.M, this.M); F = mul(inv(M0), this.M); f = r.f; } else if (r) { const G = r.M, k = .5; this.M = mul([1 + (G[0]-1)*k, G[1]*k, G[2]*k, G[3]*k, 1 + (G[4]-1)*k, G[5]*k], this.M); } img.delete(); img = this._warp(g, this.M); }
    let prev = null; if (this.last && F) prev = this._warp(this.last, mul(this.M, inv(F))); if (this.last) { this.last.delete(); this.lp.delete(); } this.last = g.clone(); this.lp = this._points(g, this.M);
    const z = Math.hypot(this.M[0], this.M[3]); return { img, prev, inl: f, ok: !!F && (this.score ?? 1) > .3 && z > .6 && z < 1.7, shift: Math.hypot(app(this.M, g.cols/2, g.rows/2)[0] - g.cols/2, app(this.M, g.cols/2, g.rows/2)[1] - g.rows/2) };
  }
  reference(gray) { const cv = this.cv, g = new cv.Mat(this.c.h, this.c.w, cv.CV_8U); g.data.set(gray); this.setRef(g); g.delete(); }
  push(gray, t) {
    const cv = this.cv, g = new cv.Mat(this.c.h, this.c.w, cv.CV_8U); g.data.set(gray); const s = this._stabilize(g);
    if (s.prev) { const cut = m => { const r = m.roi(new cv.Rect(...this.roi)), o = orient(cv, r, this.c.entry); r.delete(); return o; }, cur = cut(s.img); this.prev = cut(s.prev); // حدة الصورة: لكشف الإطارات المموهة بالحركة
      const sm = this._small(s.img), lp = new cv.Mat(), mn = new cv.Mat(), sd = new cv.Mat(); cv.Laplacian(sm, lp, cv.CV_16S); cv.meanStdDev(lp, mn, sd); s.sharp = sd.data64F[0]; [sm, lp, mn, sd].forEach(x => x.delete());
      const r = this._frame(cur, t, s); r.sharp = s.sharp; r.ok = s.ok; this.rows.push(r); this.prev.delete(); this.prev = null; s.prev.delete(); cur.delete(); }
    else if (this.rows.length) { const q = this.rows[this.rows.length - 1]; this.rows.push({ ...q, t, ok: false, inl: 0, M: this.M.slice() }); }
    s.img.delete(); g.delete();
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
    d.delete(); lo.delete(); const I = inv(this.M), out = new Uint8Array(N); // أعمدة خارج حدود الصورة: مجهولة لا غائبة
    for (let k = 0; k < N; k++) { const [x, y] = unorient(W - k * C - 2, ys[k], W, H, this.c.entry), q = app(I, x + this.roi[0], y + this.roi[1]); if (q[0] < 2 || q[1] < 2 || q[0] > this.c.w - 3 || q[1] > this.c.h - 3) out[k] = 1; }
    return { t, inl: s.inl, shift: s.shift, M: this.M.slice(), out, ys, con, wat, wid, br, off: offN ? offPix / offN : 0 };
  }
  finish(audio) { const r = summarize(this.rows, { N: this.N, W: this.W, H: this.H, scale: this.c.scale, entry: this.c.entry, roi: this.roi }, audio); this.dispose(); return r; }
  dispose() { for (const k of ['prev', 'ref', 'rp', 'last', 'lp', 'tpl']) if (this[k]) { this[k].delete(); this[k] = null; } }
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
    for (let k = 0; k < N; k++) { pres[k] = r.con[k] > thr ? 1 : 0; if (k < ne && !r.wat[k] && !r.out[k]) { en++; e += pres[k]; if (pres[k]) w.push(r.wid[k]); } }
    let last = -1, brn = 0, bn = 0; for (let k = 0; k < N; k++) { if (pres[k]) { if (!r.wat[k] || last >= k - 2) last = k; miss = 0; } else if (!r.wat[k] && ++miss > N * .14) break; }
    let lw = false; if (last >= 0) lw = !!r.wat[last];
    for (let k = 0; k < ne; k++) if (pres[k] && !r.wat[k]) { bn++; if (r.br[k] > .45 * r.con[k] && r.br[k] > thr * 1.6) brn++; }
    return { en, solid: en ? e / en : 0, reach: last < 0 ? 0 : (last + 1) / N * 100, lw, width: w.length >= 3 ? med(w) : NaN, energy: mean(Array.from(r.con.slice(0, ne))), low: q(Array.from(r.con.slice(1, ne)).filter((_, k) => !r.wat[k + 1]), .3), branch: bn > 5 ? brn / bn : 0, off: r.off, pres };
  });
  // الإطارات المجهولة: ضاع التتبع أو تموّهت الصورة أو خرج الحوض منها. تُستكمل مما حولها ولا تُحسب انقطاعًا
  const sh = rows.map(r => r.sharp || 0), unk = rows.map((r, i) => { const m = med(sh.slice(Math.max(0, i - 15), i + 16)); return !r.ok || F[i].en < ne * .3 || sh[i] < .45 * m; });
  const known = unk.map((u, i) => !u && !(i && unk[i - 1] && sh[i - 1] < .45 * med(sh)));
  { let p = -1; for (let i = 0; i <= F.length; i++) if (i === F.length || known[i]) { if (i - p > 1) for (let j = p + 1; j < i; j++) { const a = p >= 0 ? F[p] : null, b = i < F.length ? F[i] : null, w = a && b ? (j - p) / (i - p) : a ? 0 : 1, z = k => a && b ? a[k] * (1 - w) + b[k] * w : a ? a[k] : b ? b[k] : 0; F[j] = { ...F[j], solid: z('solid'), reach: z('reach'), energy: z('energy'), low: z('low'), off: 0, branch: 0, width: NaN, unk: 1 }; } p = i; } }
  const solid = smooth(F.map(f => f.solid), 1), reach = smooth(F.map(f => f.reach), 2);
  const refOn = med(F.filter(f => f.solid > .6).map(f => f.energy)) || 0, es = smooth(F.map(f => f.energy), 1);
  const jr = rows.map((r, i) => { if (!i || !known[i] || !known[i - 1]) return 0; const z = []; for (let k = 1; k < ne; k += 2) z.push(Math.abs(r.ys[k] - rows[i - 1].ys[k])); return med(z); }), js = smooth(jr, 4);
  const on = solid.map((v, i) => v > P.onFrac && es[i] > P.minRel * refOn && js[i] <= 10);
  // أزل ومضات أقصر من إطارين
  let rs = runs(t, on).filter(r => r[3] - r[2] >= 1);
  const out = { version: VERSION, params: P, threshold: thr, noise, geometry: g, events: [], warnings: [] };
  const D = t.length ? t[t.length - 1] : 0, dts = t.slice(1).map((x, i) => x - t[i]);
  const step = med(dts) || 0, maxDt = dts.length ? Math.max(...dts) : 0;
  out.sampling = { frames: rows.length, step, fps: step ? 1 / step : 0, maxGap: maxDt };
  out.duration = D;
  const blind = runs(t, known.map(k => !k)).filter(r => r[1] - r[0] >= .4); blind.forEach(r => out.events.push({ type: 'blind', a: r[0], b: r[1] })); out.unknown = known.length ? known.filter(k => !k).length / known.length : 1;
  // ثبات المسار بين الإطارات: التيار الحقيقي يبقى في مكانه، أما بقايا الاهتزاز فتقفز
  { const J = []; for (let i = 1; i < rows.length; i++) if (solid[i] > P.onFrac && solid[i - 1] > P.onFrac && known[i] && known[i - 1]) { const z = []; for (let k = 1; k < ne; k += 2) z.push(Math.abs(rows[i].ys[k] - rows[i - 1].ys[k])); J.push(med(z)); } out.jitter = J.length ? J.reduce((x, y) => x + (y > 6 ? 1 : 0), 0) / J.length : 0; }
  if (out.jitter > .4) rs = [];
  if (rs.length) {
    const start = rs[0][0], refE = med(F.filter((f, i) => on[i]).map(f => f.energy)), refL = med(F.filter((f, i) => on[i]).map(f => f.low)) || 1;
    // التماسك = نسبة الأعمدة الحاضرة × وفرة التيار نسبةً إلى وسيطه في التسجيل نفسه
    const smoothLow = f => Math.max(0, f.low) / (P.weakFrac * refL); const coh = F.map(f => f.solid * Math.min(1, f.energy / (P.weakFrac * refE), smoothLow(f) )), sm = smooth(coh, Math.max(2, Math.round(.15 / (step || .033)))); out.coh = sm;
    // بداية المرحلة النهائية: آخر لحظة كان التيار فيها متصلًا بصريًا
    let li = -1; const sol = smooth(F.map(f => f.solid), 5); for (const r of runs(t, sm.map((v, i) => v >= P.solidFrac && on[i]))) if (r[1] - r[0] >= .5) li = r[3];
    if (li < 0) { for (const r of runs(t, sol.map((v, i) => v >= P.solidFrac && on[i]))) if (r[1] - r[0] >= .5) li = r[3]; if (li < 0) li = rs[rs.length - 1][3]; out.warnings.push('weak_texture'); }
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
    out.metrics = { fade: end - fade, total: end - start, continuous: Math.max(0, main - start - out.events.filter(e => e.type === 'gap').reduce((s, e) => s + Math.max(0, Math.min(main, e.b) - Math.min(main, e.a)), 0)), terminal: end - main, gaps: out.events.filter(e => e.type === 'gap').length,
      gapTime: out.events.filter(e => e.type === 'gap').reduce((s, e) => s + e.b - e.a, 0), widthPx: med(wd), widthIqr: [q(wd, .25), q(wd, .75)],
      reachFirst: th(0, .334), reachMid: th(.333, .667), reachLast: th(.666, 1.01), solidMed: med(inside.map(i => F[i].solid)) * 100,
      branchTime: bf.reduce((s, r) => s + r[1] - r[0], 0), sprayTime: sp.reduce((s, r) => s + r[1] - r[0], 0) };
  } else { out.metrics = null; out.warnings.push('no_stream'); }
  if (out.cutStart) out.warnings.push('cut_start'); if (out.cutEnd) out.warnings.push('cut_end');
  if (step > .15) out.warnings.push('too_few'); else if (step > .075) out.warnings.push('low_fps'); if (maxDt > .25) out.warnings.push('dropped');
  const inl = med(rows.map(r => r.inl)), shifts = rows.map(r => r.shift); out.camera = { inliers: inl, shiftMax: q(shifts, .98) };
  out.camera.shake = q(rows.slice(1).map((r, i) => Math.hypot(r.M[2] - rows[i].M[2], r.M[5] - rows[i].M[5])), .9);
  if (out.unknown > .35) out.warnings.push('unstable'); else if (out.unknown > .12) out.warnings.push('partly_blind'); if (out.camera.shake > 5) out.warnings.push('shaky');
  const er = F.filter((f, i) => on[i]).map(f => f.energy); out.contrast = med(er); if (out.contrast < P.absThr * 2) out.warnings.push('low_contrast');
  if (audio && audio.env.length && out.metrics) { out.audio = audioCheck(audio, out); if (out.audio.reliable && Math.abs(out.audio.end - out.end) > 1) out.warnings.push('audio_mismatch'); }
  const hard = ['no_stream', 'unstable', 'too_few'], softN = out.warnings.filter(w => ['dropped', 'low_fps', 'partly_blind', 'low_contrast', 'audio_mismatch'].includes(w)).length;
  out.quality = out.warnings.some(w => hard.includes(w)) ? 'reject' : softN >= 2 ? 'low' : softN || out.cutStart || out.cutEnd ? 'medium' : 'good';
    // السلاسل الزمنية ومسار التيار للعرض
  out.series = { t, solid: solid.map(v => Math.round(v * 100)), coh: (out.coh || solid).map(v => Math.round(v * 100)), reach: reach.map(v => Math.round(v)), lw: F.map(f => f.lw ? 1 : 0), width: smooth(F.map(f => isFinite(f.width) ? f.width : 0), 2).map(v => +v.toFixed(1)), energy: F.map(f => +f.energy.toFixed(2)), unk: F.map(f => f.unk ? 1 : 0) };
  out.paths = rows.map((r, i) => { const o = [], iv = inv(r.M); for (let k = 0; k < N; k += 2) { let [x, y] = unorient(g.W - k * P.colStep - 2, r.ys[k], g.W, g.H, g.entry); x += g.roi[0]; y += g.roi[1];
      [x, y] = app(iv, x, y); o.push(Math.round(x), Math.round(y), F[i].pres[k] ? 1 : 0); } return o; });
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

/* التعرف الآلي: يبحث عن الماء وعن أطول خط حركة متصل في لقطات من طول الفيديو، بلا أي ضبط من المستخدم */
function findWater(cv, rgba, w, h) {
  const src = new cv.Mat(h, w, cv.CV_8UC4); src.data.set(rgba); const rgb = new cv.Mat(), hsv = new cv.Mat(), mask = new cv.Mat(); cv.cvtColor(src, rgb, cv.COLOR_RGBA2RGB); cv.cvtColor(rgb, hsv, cv.COLOR_RGB2HSV);
  const lo = new cv.Mat(h, w, hsv.type(), [12, 55, 35, 0]), hi = new cv.Mat(h, w, hsv.type(), [50, 255, 255, 255]); cv.inRange(hsv, lo, hi, mask); const k = cv.Mat.ones(5, 5, cv.CV_8U), k2 = cv.Mat.ones(21, 21, cv.CV_8U); cv.morphologyEx(mask, mask, cv.MORPH_OPEN, k); cv.morphologyEx(mask, mask, cv.MORPH_CLOSE, k2);
  const lb = new cv.Mat(), st = new cv.Mat(), ce = new cv.Mat(), n = cv.connectedComponentsWithStats(mask, lb, st, ce); let bs = 0, best = null;
  for (let i = 1; i < n; i++) { const [x, y, a, b, c] = [0, 1, 2, 3, 4].map(j => st.intAt(i, j)), edge = x < 3 || y < 3 || x + a > w - 3 || y + b > h - 3, ar = a / b; if (edge || c < w * h * .0015 || c > w * h * .3 || c / (a * b) < .5 || ar > 2.6 || ar < .38) continue; const s = c * (1 - .6 * Math.hypot((x + a / 2) / w - .5, (y + b / 2) / h - .5)); if (s > bs) { bs = s; best = [x, y, a, b]; } }
  [src, rgb, hsv, mask, lo, hi, k, k2, lb, st, ce].forEach(x => x.delete()); return best; }
const toGray = (d, n) => { const o = new Uint8Array(n); for (let i = 0, j = 0; i < n; i++, j += 4) o[i] = (d[j] * 77 + d[j + 1] * 150 + d[j + 2] * 29) >> 8; return o; };
function autoCalibrate(cv, frames, w, h) { // frames: [{rgba:[a,b]}]
  const full = [2, 2, w - 4, h - 4], C = [], W = frames.map(f => findWater(cv, f.rgba[0], w, h)), sz = W.filter(Boolean).map(b => Math.max(b[2], b[3])), ms = med(sz);
  frames.forEach((f, i) => { const G = f.rgba.map(d => toGray(d, w * h)), wt = W[i] && Math.max(W[i][2], W[i][3]) > .7 * ms ? W[i] : null; f.gray = G[0]; f.water = wt;
    for (const en of ['right', 'bottom']) { const a = new Analyzer(cv, { w, h, roi: full, water: wt, entry: en }); a.push(G[0], 0); a.push(G[1], .033); const r = a.rows[0]; if (r && r.ok) { f.move = Math.hypot(app(a.M, w / 2, h / 2)[0] - app(a.M0 || ID, w / 2, h / 2)[0], app(a.M, w / 2, h / 2)[1] - app(a.M0 || ID, w / 2, h / 2)[1]); let b = null, s = -1, sum = 0, miss = 0, last = 0; // أطول امتداد متصل على المسار
        for (let k = 0; k <= a.N; k++) { const on = k < a.N && r.con[k] > P.absThr * 1.3, wat = k < a.N && r.wat[k]; if (on || wat) { if (s < 0) { if (wat) continue; s = k; sum = 0; } if (!wat) { sum += Math.min(8, r.con[k]); last = k; } miss = 0; } else if (s >= 0 && (++miss > 5 || k === a.N)) { if (!b || sum > b.sum) b = { s, e: last, sum }; s = -1; miss = 0; } }
        if (b && (b.e - b.s) * P.colStep > Math.min(w, h) * .14) { const pt = k => { const [x, y] = unorient(a.W - k * P.colStep - 2, r.ys[k], a.W, a.H, en); return [x + a.roi[0], y + a.roi[1]]; }; C.push({ i, en, sum: b.sum, p: pt(b.s), q: pt(b.e), ys: Array.from(r.ys.slice(b.s, b.e + 1)) }); } } a.dispose(); } });
  // الحدة: لا نختار إطارًا مموهًا مرجعًا
  const lap = frames.map(f => { const m = new cv.Mat(h, w, cv.CV_8U), l = new cv.Mat(), u = new cv.Mat(), v = new cv.Mat(); m.data.set(f.gray); cv.resize(m, m, new cv.Size(w / 4 | 0, h / 4 | 0), 0, 0, cv.INTER_AREA); cv.Laplacian(m, l, cv.CV_16S); cv.meanStdDev(l, u, v); const r = v.data64F[0]; [m, l, u, v].forEach(x => x.delete()); return r; }), L0 = med(lap);
  const ctr = b => [b[0] + b[2] / 2, b[1] + b[3] / 2], edge = z => Math.min(z[0], z[1], w - z[0], h - z[1]);
  for (const c of C) { const wt = frames[c.i].water, wd = z => wt ? Math.hypot(z[0] - ctr(wt)[0], z[1] - ctr(wt)[1]) : 0, de = edge(c.p) - edge(c.q); // المصدر هو الطرف الأقرب لحافة الصورة أو الأبعد عن الماء
    const near = Math.abs(de) > .06 * Math.min(w, h) ? de < 0 : wt ? wd(c.p) > wd(c.q) : true; c.src = near ? c.p : c.q; c.dst = near ? c.q : c.p; c.entry = c.en === 'right' ? (c.src[0] > c.dst[0] ? 'right' : 'left') : (c.src[1] > c.dst[1] ? 'bottom' : 'top');
    // خط يمر بعيدًا عن الماء ليس تيارًا يصب في الحوض
    if (wt) { const [x, y] = ctr(wt), dx = c.dst[0] - c.src[0], dy = c.dst[1] - c.src[1], far = Math.abs(dy * (x - c.src[0]) - dx * (y - c.src[1])) / (Math.hypot(dx, dy) || 1); if (far > 1.1 * Math.max(wt[2], wt[3])) c.sum *= .15; } c.sum *= Math.min(1, lap[c.i] / L0); }
  const nw = frames.filter(f => f.water).length, pool = nw >= 2 ? C.filter(c => frames[c.i].water) : C, vote = {}; pool.forEach(c => vote[c.entry] = (vote[c.entry] || 0) + c.sum); const entry = Object.keys(vote).sort((a, b) => vote[b] - vote[a])[0]; const c = pool.filter(x => x.entry === entry).sort((a, b) => b.sum - a.sum)[0]; const wi = c ? c.i : W.findIndex(Boolean);
  if (!c) return { ok: false, idx: Math.max(0, wi), roi: [w * .12, h * .12, w * .76, h * .76].map(Math.round), water: wi >= 0 ? W[wi] : null, entry: 'right' };
  const wt = frames[c.i].water, { src, dst } = c;
  let b; const hz = entry === 'right' || entry === 'left'; if (wt) { const [cx, cy] = ctr(wt), s = Math.max(wt[2], wt[3]), L = 2.6 * s, V = 1.5 * s; b = hz ? [cx - L, cy - V, cx + L, cy + V] : [cx - V, cy - L, cx + V, cy + L]; } else { const L = Math.hypot(src[0] - dst[0], src[1] - dst[1]), m = Math.max(60, .3 * L), x = [Math.min(src[0], dst[0]), Math.max(src[0], dst[0])], y = [Math.min(src[1], dst[1]), Math.max(src[1], dst[1])]; b = hz ? [x[0] - (entry === 'right' ? .3 * L : 0), y[0] - m, x[1] + (entry === 'left' ? .3 * L : 0), y[1] + m] : [x[0] - m, y[0] - (entry === 'bottom' ? .3 * L : 0), x[1] + m, y[1] + (entry === 'top' ? .3 * L : 0)]; }
  const kind = wt ? 'water' : 'path', u = b, seen = [...new Set(C.filter(x => x.entry === entry && x.sum > .2 * c.sum).map(x => x.i))].sort((p, q) => p - q), mv = frames.map(f => f.move).filter(Number.isFinite), motion = mv.length ? q(mv, .75) : 99;
  const x0 = Math.max(0, u[0]), y0 = Math.max(0, u[1]), x1 = Math.min(w, u[2]), y1 = Math.min(h, u[3]); return { ok: true, idx: c.i, roi: [x0, y0, x1 - x0, y1 - y0].map(Math.round), water: wt, entry, kind, seen, motion: +motion.toFixed(2), score: +c.sum.toFixed(0) }; }
const API = { VERSION, P, Analyzer, summarize, audioEnvelope, autoCalibrate, toGray, med, q };
if (typeof module !== 'undefined' && module.exports) module.exports = API; else root.UTEngine = API;
})(typeof self !== 'undefined' ? self : globalThis);
