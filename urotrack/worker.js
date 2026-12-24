importScripts('opencv.js', 'engine.js');
let CV = null, an = null, prev = null; const E = self.UTEngine;
const boot = m => { CV = m; postMessage({ k: 'ready' }); };
if (typeof cv.then === 'function' && !cv.Mat) cv.then(boot); else if (cv.Mat) boot(cv); else cv.onRuntimeInitialized = () => boot(cv);
const gray = d => { const u = new Uint8Array(d.length >> 2); for (let i = 0, j = 0; j < u.length; i += 4, j++) u[j] = (d[i] * 77 + d[i + 1] * 150 + d[i + 2] * 29) >> 8; return u; };
onmessage = e => { const m = e.data; try {
  if (m.k === 'calib') postMessage({ k: 'calib', r: E.autoCalibrate(CV, m.frames.map(f => ({ rgba: f.map(b => new Uint8ClampedArray(b)) })), m.w, m.h) });
  else if (m.k === 'start') { if (an) an.dispose(); an = new E.Analyzer(CV, m.cfg); }
  else if (m.k === 'frame') { an.push(gray(new Uint8ClampedArray(m.b)), m.t); postMessage({ k: 'ack', t: m.t }); }
  else if (m.k === 'finish') { const r = an.finish(m.audio ? E.audioEnvelope(m.audio.x, m.audio.sr) : null); an = null; postMessage({ k: 'done', r }); }
} catch (x) { postMessage({ k: 'err', m: typeof x === 'number' && CV.exceptionFromPtr ? CV.exceptionFromPtr(x).msg : String(x && x.message || x) }); } };
