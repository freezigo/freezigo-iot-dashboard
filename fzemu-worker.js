// fzemu-worker.js - runs fzemu.js off the page thread (build B048). Message in: { id, fwKey, bin, base, syms, inputs, seconds }.
import { loadFirmware, predictMain } from './fzemu.js';
const cache = new Map();
self.onmessage = (e) => {
  const m = e.data;
  try {
    let fw = cache.get(m.fwKey);
    if (!fw) { fw = loadFirmware(new Uint8Array(m.bin), m.base, m.syms); cache.clear(); cache.set(m.fwKey, fw); }
    const res = predictMain(fw, m.inputs, { seconds: m.seconds, onProgress: (p) => self.postMessage({ id: m.id, progress: p }) });
    self.postMessage({ id: m.id, res });
  } catch (err) {
    self.postMessage({ id: m.id, res: { ok: false, reason: String((err && err.message) || err), rows: [] } });
  }
};
