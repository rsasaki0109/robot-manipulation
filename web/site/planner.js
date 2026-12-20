// A planning worker: its own copy of the planner (WebAssembly), so the
// page can simulate several ways of a move at once, one per core.

async function loadWasm() {
  const res = await fetch('robot_manipulation_web.wasm');
  const { instance } = WebAssembly.instantiateStreaming
    ? await WebAssembly.instantiateStreaming(res, {}).catch(async () =>
        WebAssembly.instantiate(await (await fetch('robot_manipulation_web.wasm')).arrayBuffer(), {}))
    : await WebAssembly.instantiate(await res.arrayBuffer(), {});
  return instance.exports;
}

const ready = loadWasm();
const enc = new TextEncoder();
const dec = new TextDecoder();

self.onmessage = async (e) => {
  const { id, req } = e.data;
  try {
    const wasm = await ready;
    const bytes = enc.encode(JSON.stringify(req));
    const ptr = wasm.alloc(bytes.length);
    new Uint8Array(wasm.memory.buffer, ptr, bytes.length).set(bytes);
    const n = wasm.call(ptr, bytes.length);
    const reply = JSON.parse(dec.decode(new Uint8Array(wasm.memory.buffer, wasm.out_ptr(), n)));
    self.postMessage({ id, reply });
  } catch (err) {
    self.postMessage({ id, reply: { error: String(err && err.message || err) } });
  }
};
