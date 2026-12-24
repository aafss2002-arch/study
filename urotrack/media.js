/* قراءة ملف MOV/MP4 دون تحميله كاملًا: البيانات الوصفية ومسار الصوت AAC فقط */
const Media = (() => {
  const rd = async (f, a, n) => new DataView(await f.slice(a, a + n).arrayBuffer());
  const cc = (d, o) => String.fromCharCode(d.getUint8(o), d.getUint8(o + 1), d.getUint8(o + 2), d.getUint8(o + 3));
  const kids = (d, a, b) => { const r = []; while (a + 8 <= b) { let n = d.getUint32(a), h = 8; const t = cc(d, a + 4); if (n === 1) { n = Number(d.getBigUint64(a + 8)); h = 16; } if (n === 0) n = b - a; if (n < h) break; r.push({ t, a: a + h, b: Math.min(b, a + n) }); a += n; } return r; };
  async function parse(file) {
    let p = 0, moov = null; for (let i = 0; i < 64 && p + 8 <= file.size; i++) { const d = await rd(file, p, 16); let n = d.getUint32(0), h = 8; const t = cc(d, 4); if (n === 1) { n = Number(d.getBigUint64(8)); h = 16; } if (n === 0) n = file.size - p; if (n < 8) break; if (t === 'moov') { moov = await rd(file, p + h, n - h); break; } p += n; }
    if (!moov) return null; const o = { tracks: [] }, top = kids(moov, 0, moov.byteLength), get = (l, t) => l.find(k => k.t === t);
    const mv = get(top, 'mvhd'); if (mv) { const v1 = moov.getUint8(mv.a), s = v1 ? Number(moov.getBigUint64(mv.a + 4)) : moov.getUint32(mv.a + 4); if (s > 2082844800) o.created = new Date((s - 2082844800) * 1000); }
    for (const tr of top.filter(k => k.t === 'trak')) { const mdia = get(kids(moov, tr.a, tr.b), 'mdia'); if (!mdia) continue; const m = kids(moov, mdia.a, mdia.b), hd = get(m, 'hdlr'), mh = get(m, 'mdhd'), minf = get(m, 'minf'); if (!hd || !minf || !mh) continue;
      const stbl = get(kids(moov, minf.a, minf.b), 'stbl'); if (!stbl) continue; const s = kids(moov, stbl.a, stbl.b), sd = get(s, 'stsd'), sz = get(s, 'stsz'); if (!sd || !sz) continue;
      const v1 = moov.getUint8(mh.a), ts = moov.getUint32(mh.a + (v1 ? 20 : 12)), du = v1 ? Number(moov.getBigUint64(mh.a + 24)) : moov.getUint32(mh.a + 16);
      const T = { type: cc(moov, hd.a + 8), codec: cc(moov, sd.a + 12), ts, dur: du / ts, n: moov.getUint32(sz.a + 8), s, sd, sz }; T.fps = T.type === 'vide' && T.dur ? T.n / T.dur : 0; if (T.type === 'vide') { T.w = moov.getUint16(sd.a + 8 + 32); T.h = moov.getUint16(sd.a + 8 + 34); } o.tracks.push(T); }
    o.dv = moov; return o; }
  async function aac(file, info) {
    const T = info.tracks.find(t => t.type === 'soun' && t.codec === 'mp4a'), d = info.dv; if (!T || !T.n) return null; const g = t => T.s.find(k => k.t === t);
    // إعداد AAC من esds
    let fi = -1, ch = 1, ot = 2; for (let i = T.sd.a; i < T.sd.b - 6; i++) if (cc(d, i) === 'esds') { let q = i + 8; for (; q < T.sd.b - 3; q++) if (d.getUint8(q) === 5) { let r = q + 1; while (d.getUint8(r) & 128) r++; const n = d.getUint8(r); if (n >= 2 && n < 64) { const a = d.getUint8(r + 1), b = d.getUint8(r + 2); ot = a >> 3; fi = (a & 7) << 1 | b >> 7; ch = b >> 3 & 15; break; } } break; }
    if (fi < 0 || fi > 12) return null; if (ot > 4) ot = 2;
    const fix = d.getUint32(T.sz.a + 4), size = i => fix || d.getUint32(T.sz.a + 12 + 4 * i), co = g('stco'), c6 = g('co64'), sc = g('stsc'); const nc = d.getUint32((co || c6).a + 4), off = i => co ? d.getUint32(co.a + 8 + 4 * i) : Number(d.getBigUint64(c6.a + 8 + 8 * i));
    const ns = d.getUint32(sc.a + 4), S = Array.from({ length: ns }, (_, i) => [d.getUint32(sc.a + 8 + 12 * i), d.getUint32(sc.a + 12 + 12 * i)]); const parts = []; let k = 0, si = 0;
    for (let c = 0; c < nc && k < T.n; c++) { while (si + 1 < ns && S[si + 1][0] <= c + 1) si++; const n = Math.min(S[si][1], T.n - k), sizes = []; let tot = 0; for (let i = 0; i < n; i++) { const z = size(k++); sizes.push(z); tot += z; }
      const u = new Uint8Array(await file.slice(off(c), off(c) + tot).arrayBuffer()), out = new Uint8Array(tot + 7 * n); let a = 0, b = 0;
      for (const z of sizes) { const L = z + 7; out.set([0xff, 0xf1, (ot - 1) << 6 | fi << 2 | ch >> 2, (ch & 3) << 6 | L >> 11, L >> 3 & 255, (L & 7) << 5 | 31, 0xfc], b); out.set(u.subarray(a, a + z), b + 7); a += z; b += L; } parts.push(out); }
    return new Blob(parts).arrayBuffer(); }
  async function audio(file, info) { // يعيد عينات 16 كيلوهرتز أو null
    const C = window.OfflineAudioContext || window.webkitOfflineAudioContext; if (!C) return null; const ctx = new C(1, 16000, 16000);
    const dec = b => new Promise((ok, no) => { const p = ctx.decodeAudioData(b, ok, no); if (p && p.catch) p.then(ok, no); }); let a = null;
    try { const b = info && await aac(file, info); if (b) a = await dec(b); } catch { a = null; }
    if (!a && file.size < 120e6) try { a = await dec(await file.arrayBuffer()); } catch { a = null; }
    return a ? { x: a.getChannelData(0).slice(), sr: a.sampleRate } : null; }
  return { parse, audio };
})();
