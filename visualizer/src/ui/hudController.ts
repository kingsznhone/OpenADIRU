import {
  createIcons,
  Gauge,
  Globe,
  Lock,
  Pause,
  Plus,
  Radar,
  Radio,
  RefreshCw,
  RotateCcw,
  ShieldAlert,
  Snowflake,
  Thermometer,
  TrendingUp,
  TriangleAlert,
  WifiOff,
  Wind,
} from 'lucide';
import {
  adcStatusLabel,
  aircraftClassLabel,
  bozLabel,
  getLang,
  getTooltip,
  iruStatusLabel,
  routeLabel,
  setLang,
  t,
  type UiStringKey,
} from '../i18n/i18n';
import {
  AIRCRAFT_META,
  AircraftType,
  FaultType,
  MPS_TO_FPM,
  MPS_TO_KT,
  M_TO_FT,
  ROUTE_META,
  type AircraftTelemetry,
} from '../types/telemetry';
import { drawPFD, drawWindCompass } from './pfdRenderer';

export interface HudCallbacks {
  onSelectAircraft: (idx: number) => void;
  onSetScale: (scale: number) => void;
  onSpawn: (aircraftType: AircraftType, routeType: number) => void;
  onSetFault: (fault: FaultType, enabled: boolean) => void;
  onSetQnh: (qnhPa: number) => void;
  onToggleImuGrade: () => void;
  onToggleFollow: (enabled: boolean) => void;
  onReset: () => void;
}

function el<T extends HTMLElement = HTMLElement>(id: string): T {
  const node = document.getElementById(id);
  if (!node) throw new Error(`Missing DOM element #${id}`);
  return node as T;
}

function syncSliderCSS(input: HTMLInputElement, ariaText: string): void {
  input.style.setProperty('--attr-min', input.min || '0');
  input.style.setProperty('--attr-max', input.max || '100');
  input.style.setProperty('--control-value', input.value);
  input.setAttribute('aria-valuetext', ariaText);
}

function formatClock(sec: number): string {
  const s = Math.floor(sec);
  const hh = String(Math.floor(s / 3600)).padStart(2, '0');
  const mm = String(Math.floor((s % 3600) / 60)).padStart(2, '0');
  const ss = String(s % 60).padStart(2, '0');
  return `T+ ${hh}:${mm}:${ss}`;
}

function formatMeters(m: number): string {
  const a = Math.abs(m);
  return a >= 1000 ? `${(a / 1000).toFixed(2)}km` : `${a.toFixed(1)}m`;
}

function setPill(node: HTMLElement, text: string, level: 'ok' | 'warn' | 'err'): void {
  node.textContent = text;
  node.className = `pill ${level === 'ok' ? 'pill-ok' : level === 'warn' ? 'pill-warn' : 'pill-err'}`;
}

export class HudController {
  private readonly wasmBadge = el('wasm-status');
  private readonly simClock = el('sim-clock');
  private readonly fleetCount = el('fleet-count');
  private readonly fleetList = el('fleet-list');
  private readonly scaleSlider = el<HTMLInputElement>('scale-slider');
  private readonly scaleLabel = el('scale-label');
  private readonly qnhSlider = el<HTMLInputElement>('qnh-slider');
  private readonly qnhVal = el('qnh-val');
  private readonly followChk = el<HTMLInputElement>('chk-follow');
  private readonly pfdCanvas = el<HTMLCanvasElement>('pfd-canvas');
  private readonly windCanvas = el<HTMLCanvasElement>('wind-canvas');
  private readonly langBtn = el<HTMLButtonElement>('btn-lang');
  private readonly langLabel = el('lang-label');
  private readonly spawnRouteSelect = el<HTMLSelectElement>('spawn-route-select');
  private readonly faultButtons: HTMLButtonElement[];

  private lastFleetCount = -1;
  private lastSimTime = 0;
  private lastFleet: readonly AircraftTelemetry[] = [];
  private lastSelectedIdx = 0;
  private currentSelected: AircraftTelemetry | null = null;
  private currentScale = 10;
  private wasmState: 'loading' | 'live' | 'error' = 'loading';

  constructor(private readonly cb: HudCallbacks) {
    createIcons({
      icons: {
        Radar,
        Pause,
        RotateCcw,
        Plus,
        WifiOff,
        ShieldAlert,
        Snowflake,
        Globe,
        TrendingUp,
        Radio,
        RefreshCw,
        Lock,
        Gauge,
        Thermometer,
        TriangleAlert,
        Wind,
      },
    });

    document.querySelectorAll<HTMLButtonElement>('[data-scale]').forEach((btn) => {
      btn.addEventListener('click', () => this.applyScaleUI(Number(btn.dataset.scale)));
    });
    this.scaleSlider.addEventListener('input', () => this.applyScaleUI(Number(this.scaleSlider.value)));
    syncSliderCSS(this.scaleSlider, '10x');

    document.querySelectorAll<HTMLButtonElement>('[data-spawn-ac]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const acType = Number(btn.dataset.spawnAc) as AircraftType;
        const routeType = Number(this.spawnRouteSelect.value);
        this.cb.onSpawn(acType, routeType);
      });
    });

    el('btn-reset').addEventListener('click', () => {
      this.lastFleetCount = -1;
      this.cb.onReset();
    });

    this.langBtn.addEventListener('click', () => {
      setLang(getLang() === 'zh' ? 'en' : 'zh');
      this.applyLanguage();
      if (this.lastFleet.length > 0) {
        this.render(this.lastSimTime, this.lastFleet, this.lastSelectedIdx);
      }
    });

    this.faultButtons = Array.from(document.querySelectorAll<HTMLButtonElement>('[data-fault]'));
    for (const btn of this.faultButtons) {
      btn.addEventListener('click', () => {
        if (!this.currentSelected) return;
        const fault = Number(btn.dataset.fault) as FaultType;
        const bit = 1 << fault;
        this.cb.onSetFault(fault, (this.currentSelected.faultMask & bit) === 0);
      });
    }

    el('btn-imu-grade').addEventListener('click', () => this.cb.onToggleImuGrade());

    this.qnhSlider.addEventListener('input', () => {
      const hpa = Number(this.qnhSlider.value);
      this.qnhVal.textContent = `${hpa.toFixed(1)} hPa`;
      syncSliderCSS(this.qnhSlider, `${hpa.toFixed(1)} hPa`);
      this.cb.onSetQnh(hpa * 100);
    });
    el('btn-qnh-std').addEventListener('click', () => {
      this.qnhSlider.value = '1013.25';
      this.qnhVal.textContent = '1013.3 hPa';
      syncSliderCSS(this.qnhSlider, '1013.3 hPa');
      this.cb.onSetQnh(101325);
    });
    syncSliderCSS(this.qnhSlider, '1013.3 hPa');

    this.followChk.addEventListener('change', () => this.cb.onToggleFollow(this.followChk.checked));

    // Apply initial localized labels & tooltip content synchronously before tooltip ARIA wiring
    setLang(getLang());
    this.applyLanguage();
  }

  public applyLanguage(): void {
    document.title = t('pageTitle');
    this.langLabel.textContent = t('langToggle');
    this.langBtn.setAttribute('aria-label', t('langToggleAria'));

    document.querySelectorAll<HTMLElement>('[data-i18n]').forEach((node) => {
      const key = node.dataset.i18n as UiStringKey | undefined;
      if (key) node.textContent = t(key);
    });

    // Update tooltip contents in active language
    document.querySelectorAll<HTMLElement>('.metric-tooltip[id]').forEach((tip) => {
      const entry = getTooltip(tip.id);
      if (!entry) return;
      tip.replaceChildren();
      const titleDiv = document.createElement('div');
      titleDiv.className = 'tip-title';
      titleDiv.textContent = entry.title;
      const bodyDiv = document.createElement('div');
      bodyDiv.className = 'tip-body';
      bodyDiv.textContent = entry.body;
      tip.append(titleDiv, bodyDiv);
    });

    const scaleText = this.currentScale === 0 ? t('paused') : `${this.currentScale}x`;
    this.scaleLabel.textContent = scaleText;
    syncSliderCSS(this.scaleSlider, scaleText);
    this.updateWasmBadgeText();
  }

  private updateWasmBadgeText(): void {
    if (this.wasmState === 'live') {
      this.wasmBadge.textContent = t('wasmLive');
    } else if (this.wasmState === 'error') {
      this.wasmBadge.textContent = t('wasmError');
    } else {
      this.wasmBadge.textContent = t('wasmLoading');
    }
  }

  private applyScaleUI(scale: number): void {
    this.currentScale = scale;
    this.scaleSlider.value = String(scale);
    const label = scale === 0 ? t('paused') : `${scale}x`;
    this.scaleLabel.textContent = label;
    syncSliderCSS(this.scaleSlider, label);
    document.querySelectorAll<HTMLButtonElement>('[data-scale]').forEach((b) => {
      b.classList.toggle('active', Number(b.dataset.scale) === scale);
    });
    this.cb.onSetScale(scale);
  }

  public setWasmStatus(status: 'live' | 'error'): void {
    this.wasmState = status;
    this.updateWasmBadgeText();
    if (status === 'live') {
      this.wasmBadge.style.borderColor = '#34d399';
      this.wasmBadge.style.color = '#6ee7b7';
    } else {
      this.wasmBadge.style.borderColor = '#f87171';
      this.wasmBadge.style.color = '#f87171';
    }
  }

  public render(simTime: number, fleet: readonly AircraftTelemetry[], selectedIdx: number): void {
    this.lastSimTime = simTime;
    this.lastFleet = fleet;
    this.lastSelectedIdx = selectedIdx;

    this.simClock.textContent = formatClock(simTime);
    this.fleetCount.textContent = `${fleet.length} / 24`;

    if (this.lastFleetCount !== fleet.length) {
      this.lastFleetCount = fleet.length;
      this.fleetList.innerHTML = '';
      for (const ac of fleet) {
        const meta = ROUTE_META[ac.routeType] ?? ROUTE_META[0];
        const acMeta = AIRCRAFT_META[ac.aircraftType] ?? AIRCRAFT_META[AircraftType.B737];
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = 'ac-item';
        btn.innerHTML = `
          <div class="ac-row">
            <span><span class="route-dot" style="background:${meta.css}"></span><span class="ac-tag" style="color:${acMeta.badgeCss}">${acMeta.code}</span>${ac.callsign}</span>
            <span class="ac-grade" style="color:var(--muted)">${ac.isMems ? 'MEMS' : 'RLG'}</span>
          </div>
          <div class="ac-row" style="color:var(--muted)">
            <span class="ac-env">--</span>
            <span class="ac-err">--</span>
          </div>`;
        btn.addEventListener('click', () => this.cb.onSelectAircraft(ac.idx));
        this.fleetList.appendChild(btn);
      }
    }

    const items = this.fleetList.children;
    for (let i = 0; i < fleet.length && i < items.length; i++) {
      const ac = fleet[i];
      const item = items[i] as HTMLElement;
      item.classList.toggle('selected', i === selectedIdx);
      const grade = item.querySelector('.ac-grade');
      const env = item.querySelector('.ac-env');
      const err = item.querySelector<HTMLElement>('.ac-err');
      if (grade) grade.textContent = ac.isMems ? 'MEMS' : 'RLG';
      if (env) {
        const altFt = Math.round(ac.adcPa * M_TO_FT);
        const altTxt = altFt >= 18000 ? `FL${Math.round(altFt / 100)}` : `${altFt}ft`;
        const spdTxt = ac.adcMach >= 0.55 ? `M${ac.adcMach.toFixed(2)}` : `${Math.round(ac.adcTas * MPS_TO_KT)}kt`;
        env.textContent = `${altTxt} · ${spdTxt}`;
      }
      if (err) {
        err.textContent = ac.posErr > 999 ? `${(ac.posErr / 1000).toFixed(2)}km` : `${ac.posErr.toFixed(1)}m`;
        err.style.color = ac.posErr > 20 ? '#f87171' : '#6ee7b7';
      }
    }

    const ac = fleet[selectedIdx];
    this.currentSelected = ac ?? null;
    if (!ac) return;

    const acMeta = AIRCRAFT_META[ac.aircraftType] ?? AIRCRAFT_META[AircraftType.B737];
    el('sel-title').textContent = ac.callsign;
    const selClass = el('sel-class');
    selClass.textContent = aircraftClassLabel(ac.aircraftType);
    selClass.style.color = acMeta.badgeCss;
    setPill(el('sel-route'), routeLabel(ac.routeType), 'ok');

    drawPFD(this.pfdCanvas, ac);
    drawWindCompass(this.windCanvas, ac);

    // ---- ZONE 1: OpenADIRU Core Outputs ----
    setPill(
      el('iru-status-pill'),
      iruStatusLabel(ac.iruStatus),
      ac.iruStatus === 1 ? 'ok' : ac.iruStatus === 2 ? 'warn' : 'err'
    );
    el('v-iru-lat').textContent = `${ac.iruLat.toFixed(5)}°`;
    el('v-iru-lon').textContent = `${ac.iruLon.toFixed(5)}°`;
    el('v-iru-alt').textContent = `${Math.round(ac.iruAlt)} m`;
    el('v-pos-sig').textContent = `${ac.posHSigma.toFixed(2)} m`;
    el('v-att').textContent = `${ac.iruRoll.toFixed(1)}° / ${ac.iruPitch.toFixed(1)}°`;
    el('v-hdg').textContent = `${ac.iruHdgTrue.toFixed(1)}° / ${ac.iruHdgMag.toFixed(1)}°`;
    el('v-gs').textContent = `${(ac.iruGs * MPS_TO_KT).toFixed(1)} kt`;

    const bozEl = el('v-boz');
    bozEl.textContent = bozLabel(ac.boz);
    bozEl.style.color = ac.boz === 0 ? '#6ee7b7' : ac.boz === 1 ? '#fbbf24' : '#f87171';
    el('v-gbias').textContent = `${ac.gb0.toExponential(1)}, ${ac.gb1.toExponential(1)}, ${ac.gb2.toExponential(1)}`;

    setPill(
      el('adc-status-pill'),
      adcStatusLabel(ac.adcStatus),
      ac.adcStatus === 1 ? 'ok' : ac.adcStatus === 2 ? 'warn' : 'err'
    );
    el('v-pa').textContent = `${Math.round(ac.adcPa * M_TO_FT)} ft`;
    el('v-baro').textContent = `${Math.round(ac.adcBaroAlt * M_TO_FT)} ft`;
    el('v-vsi').textContent = `${ac.adcVsi >= 0 ? '+' : ''}${Math.round(ac.adcVsi * MPS_TO_FPM)} fpm`;

    const hasAirspeed = (ac.adcValidFlags & 2) !== 0;
    const hasTempTas = (ac.adcValidFlags & 4) !== 0;
    const aoaEl = el('v-mach');
    aoaEl.textContent = hasAirspeed ? `M${ac.adcMach.toFixed(3)} / ${ac.adcAoa.toFixed(1)}°` : `${t('fault')} / ${ac.adcAoa.toFixed(1)}°`;
    aoaEl.style.color = ac.adcAoa > 16 || !hasAirspeed ? '#fbbf24' : '#f8fafc';

    el('v-spd').textContent = hasAirspeed
      ? `${Math.round(ac.adcCas * MPS_TO_KT)} / ${hasTempTas ? Math.round(ac.adcTas * MPS_TO_KT) : '--'} kt`
      : t('fault');

    const tempEl = el('v-temp');
    tempEl.textContent = hasTempTas
      ? `${(ac.adcSat - 273.15).toFixed(1)} / ${(ac.adcTat - 273.15).toFixed(1)} °C`
      : t('fault');
    tempEl.style.color = hasTempTas ? '#f8fafc' : '#fbbf24';

    const windValid = hasTempTas && hasAirspeed;
    setPill(el('wind-status-pill'), windValid ? t('windValid') : t('windLost'), windValid ? 'ok' : 'warn');
    el('v-wind').textContent = windValid ? `${(ac.windSpd * MPS_TO_KT).toFixed(1)} kt @ ${Math.round(ac.windDirTrue)}°T` : '--';
    el('v-hw').textContent = windValid ? `${(ac.headwind * MPS_TO_KT).toFixed(1)} kt` : '--';
    el('v-xw').textContent = windValid ? `${(ac.crosswind * MPS_TO_KT).toFixed(1)} kt` : '--';

    // ---- ZONE 2: External Simulator Ground Truth & Verification Errors ----
    el('v-true-lat').textContent = `${ac.trueLat.toFixed(5)}°`;
    el('v-true-lon').textContent = `${ac.trueLon.toFixed(5)}°`;

    const posErrEl = el('v-pos-err');
    posErrEl.textContent = ac.posErr > 1000 ? `${(ac.posErr / 1000).toFixed(3)} km` : `${ac.posErr.toFixed(2)} m`;
    posErrEl.style.color = ac.posErr > 20 ? '#f87171' : '#6ee7b7';

    const iruAltErr = Math.abs(ac.iruAlt - ac.trueAlt);
    const baroAltErr = Math.abs(ac.adcBaroAlt - ac.trueAlt);
    const altErrEl = el('v-alt-err');
    altErrEl.textContent = `${formatMeters(iruAltErr)} / ${formatMeters(baroAltErr)}`;
    altErrEl.style.color = iruAltErr > 30 || baroAltErr > 80 ? '#f87171' : '#6ee7b7';

    const rollErr = Math.abs(ac.iruRoll - ac.trueRoll);
    const pitchErr = Math.abs(ac.iruPitch - ac.truePitch);
    const attErrEl = el('v-att-err');
    attErrEl.textContent = `${rollErr.toFixed(2)}° / ${pitchErr.toFixed(2)}°`;
    attErrEl.style.color = rollErr > 2.0 || pitchErr > 2.0 ? '#f87171' : '#6ee7b7';

    el('v-true-wind').textContent = `${(ac.trueWindSpd * MPS_TO_KT).toFixed(1)} kt @ ${Math.round(ac.trueWindDir)}°T`;

    // ---- ZONE 3: Fault Buttons & QNH ----
    for (const btn of this.faultButtons) {
      const bit = 1 << Number(btn.dataset.fault);
      btn.classList.toggle('active', (ac.faultMask & bit) !== 0);
    }
    el('btn-imu-grade').textContent = `${t('btnImuPrefix')}: ${ac.isMems ? 'MEMS' : 'RLG'}`;

    if (document.activeElement !== this.qnhSlider) {
      const hpa = ac.adcQnh / 100;
      this.qnhSlider.value = hpa.toFixed(2);
      this.qnhVal.textContent = `${hpa.toFixed(1)} hPa`;
      syncSliderCSS(this.qnhSlider, `${hpa.toFixed(1)} hPa`);
    }
  }
}
