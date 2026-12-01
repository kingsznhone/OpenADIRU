/// <reference lib="webworker" />
import type { RouteType, WorkerCommand, WorkerEvent } from '../types/telemetry';

interface OpenAdiruWasmExports extends WebAssembly.Exports {
  memory: WebAssembly.Memory;
  sim_init(seed: number): void;
  sim_step(simDtSeconds: number): void;
  sim_sample_route(idx: number, numPts: number): number;
  sim_get_route_ptr(): number;
  sim_spawn_aircraft(aircraftType: number, routeType: number): number;
  sim_spawn_random(routeType: number): number;
  sim_set_fault(idx: number, faultType: number, enabled: number): void;
  sim_set_qnh(idx: number, qnhPa: number): void;
  sim_set_imu_grade(idx: number, isMems: number): void;
  sim_get_count(): number;
  sim_get_stride(): number;
  sim_get_time_s(): number;
  sim_get_telemetry_ptr(): number;
}

const ctx = self as unknown as DedicatedWorkerGlobalScope;

let wasm: OpenAdiruWasmExports | null = null;
let timeScale = 10.0;
let paused = false;
let lastWallMs = 0;

const wasmImports: WebAssembly.Imports = {
  env: {
    sin: Math.sin,
    cos: Math.cos,
    tan: Math.tan,
    asin: Math.asin,
    atan2: Math.atan2,
    pow: Math.pow,
    log: Math.log,
  },
};

function emit(ev: WorkerEvent, transfer?: Transferable[]): void {
  if (transfer) {
    ctx.postMessage(ev, transfer);
  } else {
    ctx.postMessage(ev);
  }
}

function postRoute(idx: number): void {
  if (!wasm) return;
  const stride = wasm.sim_get_stride();
  const tPtr = wasm.sim_get_telemetry_ptr();
  const tView = new Float64Array(wasm.memory.buffer, tPtr, (idx + 1) * stride);
  const routeType = Math.round(tView[idx * stride]) as RouteType;

  const numPts = routeType === 0 ? 320 : 220;
  const actual = wasm.sim_sample_route(idx, numPts);
  if (actual <= 0) return;

  const rPtr = wasm.sim_get_route_ptr();
  const rView = new Float64Array(wasm.memory.buffer, rPtr, actual * 3);
  const copy = new Float64Array(rView);
  emit({ type: 'route', idx, routeType, points: copy }, [copy.buffer]);
}

function postAllRoutes(): void {
  if (!wasm) return;
  const count = wasm.sim_get_count();
  for (let i = 0; i < count; i++) {
    postRoute(i);
  }
}

function postTelemetry(): void {
  if (!wasm) return;
  const count = wasm.sim_get_count();
  const stride = wasm.sim_get_stride();
  const ptr = wasm.sim_get_telemetry_ptr();
  const simTime = wasm.sim_get_time_s();
  const view = new Float64Array(wasm.memory.buffer, ptr, count * stride);
  const copy = new Float64Array(view);
  emit({ type: 'frame', simTime, count, stride, data: copy }, [copy.buffer]);
}

function tick(): void {
  if (!wasm) return;
  const now = performance.now();
  const wallDt = Math.min((now - lastWallMs) / 1000, 0.1);
  lastWallMs = now;

  if (!paused && timeScale > 0) {
    wasm.sim_step(wallDt * timeScale);
  }
  postTelemetry();
}

async function init(): Promise<void> {
  const base = import.meta.env.BASE_URL;
  const wasmUrl = base.startsWith('/')
    ? `${base}openadiru_sim.wasm`
    : new URL('../openadiru_sim.wasm', self.location.href).href;
  let result: WebAssembly.WebAssemblyInstantiatedSource;
  try {
    result = await WebAssembly.instantiateStreaming(fetch(wasmUrl), wasmImports);
  } catch {
    const resp = await fetch(wasmUrl);
    const bytes = await resp.arrayBuffer();
    result = await WebAssembly.instantiate(bytes, wasmImports);
  }
  wasm = result.instance.exports as OpenAdiruWasmExports;
  wasm.sim_init(42);
  postAllRoutes();
  postTelemetry();

  lastWallMs = performance.now();
  setInterval(tick, 33);
  emit({ type: 'ready' });
}

ctx.addEventListener('message', (ev: MessageEvent<WorkerCommand>) => {
  if (!wasm) return;
  const msg = ev.data;
  switch (msg.type) {
    case 'setScale':
      timeScale = Math.max(0, Math.min(200, Number(msg.scale) || 0));
      paused = timeScale === 0;
      break;
    case 'spawn': {
      const idx = wasm.sim_spawn_aircraft(msg.aircraftType, msg.routeType);
      if (idx >= 0) postRoute(idx);
      postTelemetry();
      emit({ type: 'spawned', idx });
      break;
    }
    case 'setFault':
      wasm.sim_set_fault(msg.idx, msg.faultType, msg.enabled ? 1 : 0);
      postTelemetry();
      break;
    case 'setQnh':
      wasm.sim_set_qnh(msg.idx, msg.qnhPa);
      postTelemetry();
      break;
    case 'setImuGrade':
      wasm.sim_set_imu_grade(msg.idx, msg.isMems ? 1 : 0);
      postTelemetry();
      break;
    case 'reset':
      wasm.sim_init(Math.floor(Math.random() * 1e9) || 42);
      postAllRoutes();
      postTelemetry();
      break;
  }
});

init().catch((err: unknown) => {
  emit({ type: 'error', message: String(err) });
});
