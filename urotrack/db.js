/* قاعدة البيانات المحلية (IndexedDB) والنسخ الاحتياطي المشفّر */
const DB = (() => {
  let db; const VER = 1;
  const open = () => new Promise((ok, no) => { const r = indexedDB.open('urotrack', VER);
    r.onupgradeneeded = () => { const d = r.result; if (!d.objectStoreNames.contains('records')) d.createObjectStore('records', { keyPath: 'id' }).createIndex('kind', 'kind');
      for (const s of ['kv', 'files']) if (!d.objectStoreNames.contains(s)) d.createObjectStore(s); };
    r.onsuccess = () => { db = r.result; db.onversionchange = () => db.close(); ok(db); }; r.onerror = () => no(r.error); });
  const tx = (store, mode, fn) => new Promise((ok, no) => { const t = db.transaction(store, mode), q = fn(t.objectStore(store)); t.oncomplete = () => ok(q && q.result); t.onerror = t.onabort = () => no(t.error || new Error('تعذر الحفظ')); });
  const api = { open,
    all: () => tx('records', 'readonly', s => s.getAll()), put: r => tx('records', 'readwrite', s => s.put(r)), del: id => tx('records', 'readwrite', s => s.delete(id)),
    get: k => tx('kv', 'readonly', s => s.get(k)), set: (k, v) => tx('kv', 'readwrite', s => s.put(v, k)),
    file: k => tx('files', 'readonly', s => s.get(k)), putFile: (k, v) => tx('files', 'readwrite', s => s.put(v, k)), delFile: k => tx('files', 'readwrite', s => s.delete(k)), fileKeys: () => tx('files', 'readonly', s => s.getAllKeys()),
    clear: async () => { for (const s of ['records', 'kv', 'files']) await tx(s, 'readwrite', o => o.clear()); } };
  const b64 = b => { const u = new Uint8Array(b); let s = ''; for (let i = 0; i < u.length; i += 32768) s += String.fromCharCode.apply(null, u.subarray(i, i + 32768)); return btoa(s); };
  const un = s => Uint8Array.from(atob(s), c => c.charCodeAt(0));
  const pack = v => v instanceof ArrayBuffer ? { $b: b64(v) } : ArrayBuffer.isView(v) ? { $b: b64(v.slice().buffer) } : Array.isArray(v) ? v.map(pack) : v && typeof v === 'object' ? Object.fromEntries(Object.entries(v).map(([k, x]) => [k, pack(x)])) : v;
  const unpack = v => v && v.$b !== undefined ? un(v.$b).buffer : Array.isArray(v) ? v.map(unpack) : v && typeof v === 'object' ? Object.fromEntries(Object.entries(v).map(([k, x]) => [k, unpack(x)])) : v;
  const key = async (pw, salt, it) => crypto.subtle.deriveKey({ name: 'PBKDF2', salt, iterations: it, hash: 'SHA-256' }, await crypto.subtle.importKey('raw', new TextEncoder().encode(pw), 'PBKDF2', false, ['deriveKey']), { name: 'AES-GCM', length: 256 }, false, ['encrypt', 'decrypt']);
  api.dump = async withFiles => { const o = { app: 'UroTrack', v: 1, at: new Date().toISOString(), records: await api.all(), kv: {}, files: {} };
    for (const k of ['profile', 'plan', 'questions', 'settings', 'setups']) { const v = await api.get(k); if (v !== undefined) o.kv[k] = v; }
    if (withFiles) for (const k of await api.fileKeys()) if (!String(k).startsWith('orig:')) o.files[k] = pack(await api.file(k)); return o; };
  api.encrypt = async (obj, pw) => { const salt = crypto.getRandomValues(new Uint8Array(16)), iv = crypto.getRandomValues(new Uint8Array(12)), it = 600000;
    const ct = await crypto.subtle.encrypt({ name: 'AES-GCM', iv }, await key(pw, salt, it), new TextEncoder().encode(JSON.stringify(obj)));
    return new Blob([JSON.stringify({ app: 'UroTrack', enc: 'AES-256-GCM', kdf: 'PBKDF2-SHA256', it, salt: b64(salt), iv: b64(iv) }) + '\n', ct]); };
  api.parse = async (buf, askPw) => { const u = new Uint8Array(buf), nl = u.indexOf(10), head = nl > 0 && nl < 1000 ? new TextDecoder().decode(u.subarray(0, nl)) : ''; let h; try { h = JSON.parse(head); } catch { h = null; }
    if (h && h.enc) { const pw = await askPw(); if (!pw) return null; try { const p = await crypto.subtle.decrypt({ name: 'AES-GCM', iv: un(h.iv) }, await key(pw, un(h.salt), h.it), u.subarray(nl + 1)); return JSON.parse(new TextDecoder().decode(p)); } catch { throw new Error('كلمة المرور غير صحيحة أو الملف تالف'); } }
    let o; try { o = JSON.parse(new TextDecoder().decode(u)); } catch { throw new Error('هذا ليس ملف UroTrack'); } if (o.app !== 'UroTrack') throw new Error('هذا ليس ملف UroTrack'); return o; };
  api.restore = async o => { let n = 0; for (const r of o.records || []) if (r && r.id && r.kind) { await api.put(r); n++; } for (const [k, v] of Object.entries(o.kv || {})) await api.set(k, v); for (const [k, v] of Object.entries(o.files || {})) await api.putFile(k, unpack(v)); return n; };
  return api;
})();
