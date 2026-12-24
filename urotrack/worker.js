importScripts('opencv.js', 'engine.js');
let CV = null, an = null, refs = null; const E = self.UTEngine;
const boot = m => { CV = m; postMessage({ k: 'ready' }); };
if (typeof cv.then === 'function' && !cv.Mat) cv.then(boot); else if (cv.Mat) boot(cv); else cv.onRuntimeInitialized = () => boot(cv);
onmessage = e => { const m = e.data; try {
  if (m.k === 'calib') { const F = m.frames.map(f => ({ rgba: f.map(b => new Uint8ClampedArray(b)) })), r = E.autoCalibrate(CV, F, m.w, m.h); refs = F.map(f => f.gray); postMessage({ k: 'calib', r }); }
  else if (m.k === 'start') { if (an) an.dispose(); an = new E.Analyzer(CV, m.cfg); if (refs && refs[m.ref]) an.reference(refs[m.ref]); }
  else if (m.k === 'frame') { an.push(E.toGray(new Uint8ClampedArray(m.b), m.b.byteLength >> 2), m.t); postMessage({ k: 'ack', t: m.t }); }
  else if (m.k === 'finish') { const r = an.finish(m.audio ? E.audioEnvelope(m.audio.x, m.audio.sr) : null); an = null; postMessage({ k: 'done', r }); }
} catch (x) { postMessage({ k: 'err', m: typeof x === 'number' && CV.exceptionFromPtr ? CV.exceptionFromPtr(x).msg : String(x && x.message || x) }); } };
