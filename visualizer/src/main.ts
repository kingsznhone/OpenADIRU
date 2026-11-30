import './style.css';
import { GlobeScene } from './globe/globeScene';
import { HudController } from './ui/hudController';
import { initTooltips } from './ui/tooltips';
import {
  unpackTelemetry,
  type AircraftTelemetry,
  type WorkerCommand,
  type WorkerEvent,
} from './types/telemetry';

let fleet: AircraftTelemetry[] = [];
let selectedIdx = 0;
let simTime = 0;

const worker = new Worker(new URL('./sim/sim.worker.ts', import.meta.url), { type: 'module' });

function send(cmd: WorkerCommand): void {
  worker.postMessage(cmd);
}

const globeContainer = document.getElementById('globe-container');
if (!globeContainer) throw new Error('Missing #globe-container');

const selectAircraft = (idx: number): void => {
  selectedIdx = idx;
  const ac = fleet[selectedIdx];
  if (ac) globe.focusOn(ac);
  hud.render(simTime, fleet, selectedIdx);
};

const globe = new GlobeScene(globeContainer, selectAircraft);

const hud = new HudController({
  onSelectAircraft: selectAircraft,
  onSetScale: (scale) => send({ type: 'setScale', scale }),
  onSpawn: (aircraftType, routeType) => send({ type: 'spawn', aircraftType, routeType }),
  onSetFault: (faultType, enabled) => send({ type: 'setFault', idx: selectedIdx, faultType, enabled }),
  onSetQnh: (qnhPa) => send({ type: 'setQnh', idx: selectedIdx, qnhPa }),
  onToggleImuGrade: () => {
    const ac = fleet[selectedIdx];
    if (!ac) return;
    send({ type: 'setImuGrade', idx: selectedIdx, isMems: !ac.isMems });
  },
  onToggleFollow: (enabled) => globe.setFollow(enabled),
  onReset: () => {
    selectedIdx = 0;
    globe.reset();
    send({ type: 'reset' });
  },
});

void initTooltips();

worker.addEventListener('message', (ev: MessageEvent<WorkerEvent>) => {
  const msg = ev.data;
  switch (msg.type) {
    case 'ready':
      hud.setWasmStatus('live');
      break;
    case 'error':
      hud.setWasmStatus('error');
      console.error('WASM worker error:', msg.message);
      break;
    case 'spawned':
      if (msg.idx >= 0) selectedIdx = msg.idx;
      break;
    case 'route':
      globe.setPlannedRoute(msg.idx, msg.routeType, msg.points);
      break;
    case 'frame':
      simTime = msg.simTime;
      fleet = unpackTelemetry(msg.data, msg.count, msg.stride);
      if (selectedIdx >= fleet.length) selectedIdx = 0;
      globe.updateFleet(fleet, selectedIdx);
      hud.render(simTime, fleet, selectedIdx);
      break;
  }
});
