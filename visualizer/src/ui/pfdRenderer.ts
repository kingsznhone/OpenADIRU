import {
  AircraftType,
  BlackoutZone,
  IruStatus,
  MPS_TO_FPM,
  MPS_TO_KT,
  M_TO_FT,
  type AircraftTelemetry,
} from '../types/telemetry';

interface SpeedEnvelope {
  readonly vmoKt: number;
  readonly vsKt: number;
}

const SPEED_LIMITS: Record<AircraftType, SpeedEnvelope> = {
  [AircraftType.C172]: { vmoKt: 129, vsKt: 48 },
  [AircraftType.KingAir]: { vmoKt: 263, vsKt: 92 },
  [AircraftType.B737]: { vmoKt: 340, vsKt: 128 },
  [AircraftType.B777]: { vmoKt: 360, vsKt: 136 },
  [AircraftType.SR71]: { vmoKt: 460, vsKt: 160 },
};

function wrapDeg180(deg: number): number {
  let d = ((deg + 180) % 360 + 360) % 360 - 180;
  if (d === -180) d = 180;
  return d;
}

function wrapDeg360(deg: number): number {
  return ((deg % 360) + 360) % 360;
}

/**
 * Nonlinear Boeing 737 MAX VSI scale:
 * 0..1000 fpm uses 48% of half-scale, 1000..2000 uses 28%, 2000..6000 uses 24%.
 */
function vsiFpmToNorm(fpm: number): number {
  const s = fpm < 0 ? -1 : 1;
  const a = Math.min(6000, Math.abs(fpm));
  if (a <= 1000) return s * (a / 1000) * 0.48;
  if (a <= 2000) return s * (0.48 + ((a - 1000) / 1000) * 0.28);
  return s * (0.76 + ((a - 2000) / 4000) * 0.24);
}

interface PfdFilterState {
  acIdx: number;
  lastMs: number;
  roll: number;
  pitch: number;
  hdgTrue: number;
  hdgMag: number;
  trkTrue: number;
  casKt: number;
  tasKt: number;
  mach: number;
  casRateKt: number;
  baroFt: number;
  paFt: number;
  baroM: number;
  vsiFpm: number;
  aoa: number;
  fpaDeg: number;
  gsKt: number;
  windSpdKt: number;
  windDirTrue: number;
  vsiDigitalOn: boolean;
  trendOn: boolean;
}

let pfdState: PfdFilterState | null = null;

function damp(curr: number, target: number, dt: number, tau: number): number {
  const alpha = 1 - Math.exp(-dt / tau);
  return curr + (target - curr) * alpha;
}

function dampAngle(curr: number, target: number, dt: number, tau: number): number {
  const diff = wrapDeg180(target - curr);
  const alpha = 1 - Math.exp(-dt / tau);
  return wrapDeg360(curr + diff * alpha);
}

function updatePfdDamping(ac: AircraftTelemetry): PfdFilterState {
  const now = performance.now();
  const targetCasKt = ac.adcCas * MPS_TO_KT;
  const targetTasKt = ac.adcTas * MPS_TO_KT;
  const targetCasRateKt = ac.adcCasRate * MPS_TO_KT;
  const targetBaroFt = ac.adcBaroAlt * M_TO_FT;
  const targetPaFt = ac.adcPa * M_TO_FT;
  const targetVsiFpm = ac.adcVsi * MPS_TO_FPM;
  const targetFpaDeg = (Math.atan2(ac.iruVs, Math.max(12, ac.iruGs)) * 180) / Math.PI;
  const targetGsKt = ac.iruGs * MPS_TO_KT;
  const targetWindSpdKt = ac.windSpd * MPS_TO_KT;

  if (!pfdState || pfdState.acIdx !== ac.idx || now - pfdState.lastMs > 1000) {
    pfdState = {
      acIdx: ac.idx,
      lastMs: now,
      roll: ac.iruRoll,
      pitch: ac.iruPitch,
      hdgTrue: ac.iruHdgTrue,
      hdgMag: ac.iruHdgMag,
      trkTrue: ac.iruTrkTrue,
      casKt: targetCasKt,
      tasKt: targetTasKt,
      mach: ac.adcMach,
      casRateKt: targetCasRateKt,
      baroFt: targetBaroFt,
      paFt: targetPaFt,
      baroM: ac.adcBaroAlt,
      vsiFpm: targetVsiFpm,
      aoa: ac.adcAoa,
      fpaDeg: targetFpaDeg,
      gsKt: targetGsKt,
      windSpdKt: targetWindSpdKt,
      windDirTrue: ac.windDirTrue,
      vsiDigitalOn: Math.abs(targetVsiFpm) >= 400,
      trendOn: Math.abs(targetCasRateKt * 10) >= 5,
    };
    return pfdState;
  }

  const dt = Math.max(0.005, Math.min(0.15, (now - pfdState.lastMs) / 1000));
  pfdState.lastMs = now;

  pfdState.roll = damp(pfdState.roll, ac.iruRoll, dt, 0.08);
  pfdState.pitch = damp(pfdState.pitch, ac.iruPitch, dt, 0.09);
  pfdState.hdgTrue = dampAngle(pfdState.hdgTrue, ac.iruHdgTrue, dt, 0.09);
  pfdState.hdgMag = dampAngle(pfdState.hdgMag, ac.iruHdgMag, dt, 0.09);
  pfdState.trkTrue = dampAngle(pfdState.trkTrue, ac.iruTrkTrue, dt, 0.12);
  pfdState.casKt = damp(pfdState.casKt, targetCasKt, dt, 0.14);
  pfdState.tasKt = damp(pfdState.tasKt, targetTasKt, dt, 0.16);
  pfdState.mach = damp(pfdState.mach, ac.adcMach, dt, 0.16);
  pfdState.casRateKt = damp(pfdState.casRateKt, targetCasRateKt, dt, 0.35);
  pfdState.baroFt = damp(pfdState.baroFt, targetBaroFt, dt, 0.14);
  pfdState.paFt = damp(pfdState.paFt, targetPaFt, dt, 0.14);
  pfdState.baroM = damp(pfdState.baroM, ac.adcBaroAlt, dt, 0.14);
  pfdState.vsiFpm = damp(pfdState.vsiFpm, targetVsiFpm, dt, 0.35);
  pfdState.aoa = damp(pfdState.aoa, ac.adcAoa, dt, 0.22);
  pfdState.fpaDeg = damp(pfdState.fpaDeg, targetFpaDeg, dt, 0.22);
  pfdState.gsKt = damp(pfdState.gsKt, targetGsKt, dt, 0.15);
  pfdState.windSpdKt = damp(pfdState.windSpdKt, targetWindSpdKt, dt, 0.25);
  pfdState.windDirTrue = dampAngle(pfdState.windDirTrue, ac.windDirTrue, dt, 0.25);

  if (pfdState.vsiDigitalOn) {
    if (Math.abs(pfdState.vsiFpm) < 250) pfdState.vsiDigitalOn = false;
  } else if (Math.abs(pfdState.vsiFpm) >= 400) {
    pfdState.vsiDigitalOn = true;
  }

  const trend10s = Math.abs(pfdState.casRateKt * 10);
  if (pfdState.trendOn) {
    if (trend10s < 2.5) pfdState.trendOn = false;
  } else if (trend10s >= 4.5) {
    pfdState.trendOn = true;
  }

  return pfdState;
}

/**
 * Draws a Boeing 737 MAX Outboard Display Unit style PFD:
 * - Full-bleed panoramic sky/ground artificial horizon spanning behind translucent tapes
 * - Translucent smoky-gray scrolling CAS speed tape (10/20 kt, Vmo barber pole, rolling unit drum, Mach)
 * - Translucent smoky-gray scrolling Baro Altitude tape (100/200/1000 ft, 20-ft rolling drum + Metric M box + STD/QNH)
 * - Translucent trapezoidal VSI gauge floating over sky/ground
 * - Top 3-cell FMA bar floating over sky + CMD/status annunciation + green FPV bird
 * - Lower black ND/Compass panel: GS/TAS + rotating Wind Vector Arrow (left), 737 MAX gray compass dome + TRK line (center),
 *   WMM declination / AOA (right), and bottom HDG MAG/TRU readout
 */
export function drawPFD(canvas: HTMLCanvasElement, ac: AircraftTelemetry): void {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const cssW = canvas.clientWidth || 440;
  const cssH = canvas.clientHeight || 332;
  if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
    canvas.width = Math.round(cssW * dpr);
    canvas.height = Math.round(cssH * dpr);
  }
  const ctx = canvas.getContext('2d');
  if (!ctx) return;

  // Render in crisp 380-wide virtual coordinate space scaled uniformly to fill the wider MFD panel
  const w = 380;
  const scale = cssW / w;
  const h = cssH / scale;

  ctx.save();
  ctx.scale(dpr * scale, dpr * scale);

  const s = updatePfdDamping(ac);
  const mono = 'ui-monospace, "Cascadia Code", Consolas, monospace';
  const hasAirspeed = (ac.adcValidFlags & 2) !== 0;
  const hasTempTas = (ac.adcValidFlags & 4) !== 0;
  const isSupersonic = hasAirspeed && s.mach >= 1.0;

  // Split: upper 66.5% = full-bleed 737 MAX sky/ground PFD, lower 33.5% = black compass & GS/TAS/Wind panel
  const upperH = Math.round(h * 0.665);
  const lowerY = upperH;
  const lowerH = h - lowerY;

  // Center of attitude sphere (slightly left of center because VSI sits on far right, matching 737 MAX)
  const cx = Math.round(w * 0.465);
  const cy = Math.round(upperH * 0.54);

  // Tape geometry floating directly over full-bleed sky/ground
  const spdX = 24;
  const spdW = 48;
  const altW = 58;
  const vsiW = 32;
  const vsiX = w - vsiW - 6;
  const altX = vsiX - altW - 5;
  const tapeTop = 26;
  const tapeH = upperH - 46;

  // ============================================================================
  // 1. FULL-BLEED 737 MAX SKY & GROUND ATTITUDE BACKGROUND
  // ============================================================================
  const rollRad = (s.roll * Math.PI) / 180;
  const pxPerDeg = 3.4;

  ctx.save();
  ctx.beginPath();
  ctx.rect(0, 0, w, upperH);
  ctx.clip();

  // Rotating full-width sky & ochre-brown ground
  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(-rollRad);
  ctx.translate(0, s.pitch * pxPerDeg);

  // Authentic 737 MAX vivid cerulean sky
  const skyGrad = ctx.createLinearGradient(0, -upperH * 1.5, 0, 0);
  skyGrad.addColorStop(0, '#0068b8');
  skyGrad.addColorStop(1, '#0482db');
  ctx.fillStyle = skyGrad;
  ctx.fillRect(-w * 2, -upperH * 3, w * 4, upperH * 3);

  // Authentic 737 MAX warm ochre-brown ground
  const gndGrad = ctx.createLinearGradient(0, 0, 0, upperH * 1.5);
  gndGrad.addColorStop(0, '#966114');
  gndGrad.addColorStop(1, '#75490b');
  ctx.fillStyle = gndGrad;
  ctx.fillRect(-w * 2, 0, w * 4, upperH * 3);

  // Crisp full-width white horizon line
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.moveTo(-w * 2, 0);
  ctx.lineTo(w * 2, 0);
  ctx.stroke();
  ctx.restore();

  // Clipped center ADI pitch ladder (does not bleed under tapes or FMA)
  ctx.save();
  ctx.beginPath();
  ctx.rect(spdX + spdW + 4, 24, altX - (spdX + spdW) - 8, upperH - 36);
  ctx.clip();

  ctx.save();
  ctx.translate(cx, cy);
  ctx.rotate(-rollRad);
  ctx.translate(0, s.pitch * pxPerDeg);

  ctx.strokeStyle = '#ffffff';
  ctx.fillStyle = '#ffffff';
  ctx.font = `700 9px ${mono}`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';

  for (let deg = -30; deg <= 30; deg += 2.5) {
    if (deg === 0) continue;
    const y = -deg * pxPerDeg;
    const absD = Math.abs(deg);
    const isTen = absD % 10 === 0;
    const isFive = absD % 5 === 0;

    if (isTen) {
      const halfLen = 28;
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(-halfLen, y);
      ctx.lineTo(halfLen, y);
      ctx.stroke();
      ctx.fillText(String(absD), -halfLen - 11, y);
      ctx.fillText(String(absD), halfLen + 11, y);
    } else if (isFive) {
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.moveTo(-14, y);
      ctx.lineTo(14, y);
      ctx.stroke();
    } else if (absD < 15) {
      ctx.lineWidth = 1.0;
      ctx.beginPath();
      ctx.moveTo(-6, y);
      ctx.lineTo(6, y);
      ctx.stroke();
    }
  }
  ctx.restore();

  // Green Flight Path Vector (FPV / "Bird") showing real drift & flight path angle
  const driftDeg = wrapDeg180(s.trkTrue - s.hdgTrue);
  const fpvPitchOff = Math.max(-16, Math.min(16, s.pitch - s.fpaDeg));
  const fpvYawOff = Math.max(-18, Math.min(18, driftDeg));
  const fpvX = cx + fpvYawOff * 2.8;
  const fpvY = cy + fpvPitchOff * pxPerDeg;

  ctx.strokeStyle = '#4ade80';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.arc(fpvX, fpvY, 4.2, 0, Math.PI * 2);
  ctx.moveTo(fpvX - 12, fpvY);
  ctx.lineTo(fpvX - 4.2, fpvY);
  ctx.moveTo(fpvX + 4.2, fpvY);
  ctx.lineTo(fpvX + 12, fpvY);
  ctx.moveTo(fpvX, fpvY - 4.2);
  ctx.lineTo(fpvX, fpvY - 9);
  ctx.stroke();

  ctx.restore(); // End center pitch ladder clip

  // ============================================================================
  // 2. BANK SCALE TICKS + 737 MAX SKY POINTER + CMD ANNUNCIATOR + BORESIGHT
  // ============================================================================
  const bankR = 60;
  ctx.save();
  ctx.translate(cx, cy);

  // Fixed 0° white hollow inverted triangle (737 MAX style)
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.3;
  ctx.beginPath();
  ctx.moveTo(0, -bankR - 1);
  ctx.lineTo(-4.5, -bankR - 7.5);
  ctx.lineTo(4.5, -bankR - 7.5);
  ctx.closePath();
  ctx.stroke();

  // Crisp white bank tick marks (no connecting arc line, authentic 737 MAX look!)
  for (const bank of [-60, -45, -30, -20, -10, 10, 20, 30, 45, 60]) {
    const a = -Math.PI / 2 + (bank * Math.PI) / 180;
    const isMajor = Math.abs(bank) === 30 || Math.abs(bank) === 60;
    const len = isMajor ? 8 : Math.abs(bank) === 45 ? 5.5 : 4.5;
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = isMajor ? 1.5 : 1.1;
    ctx.beginPath();
    ctx.moveTo(Math.cos(a) * bankR, Math.sin(a) * bankR);
    ctx.lineTo(Math.cos(a) * (bankR + len), Math.sin(a) * (bankR + len));
    ctx.stroke();
  }

  // Rotating 737 MAX Sky Pointer + Slip/Skid Trapezoid
  ctx.rotate(-rollRad);
  const excessiveBank = Math.abs(s.roll) > 35;
  ctx.strokeStyle = excessiveBank ? '#fbbf24' : '#ffffff';
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  ctx.moveTo(0, -bankR + 1);
  ctx.lineTo(-5.5, -bankR + 9);
  ctx.lineTo(5.5, -bankR + 9);
  ctx.closePath();
  ctx.stroke();
  ctx.strokeRect(-6, -bankR + 11, 12, 2.8);
  ctx.restore();

  // Green CMD / DR status right above bank pointer (exact 737 MAX position)
  const cmdText =
    ac.iruStatus === IruStatus.DeadReckoning
      ? 'IRS DR'
      : ac.iruStatus === IruStatus.Fault
        ? 'FAULT'
        : 'CMD';
  ctx.fillStyle = ac.iruStatus === IruStatus.Nav ? '#4ade80' : '#fbbf24';
  ctx.font = `700 10px ${mono}`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(cmdText, cx, 26);

  // Classic 737 MAX Fixed Aircraft Symbol (black-filled, crisp white-bordered bars + center square)
  ctx.fillStyle = '#030712';
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.5;

  // Left wing bar
  ctx.beginPath();
  ctx.moveTo(cx - 38, cy - 2);
  ctx.lineTo(cx - 12, cy - 2);
  ctx.lineTo(cx - 12, cy + 7.5);
  ctx.lineTo(cx - 16, cy + 7.5);
  ctx.lineTo(cx - 16, cy + 2);
  ctx.lineTo(cx - 38, cy + 2);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  // Right wing bar
  ctx.beginPath();
  ctx.moveTo(cx + 38, cy - 2);
  ctx.lineTo(cx + 12, cy - 2);
  ctx.lineTo(cx + 12, cy + 7.5);
  ctx.lineTo(cx + 16, cy + 7.5);
  ctx.lineTo(cx + 16, cy + 2);
  ctx.lineTo(cx + 38, cy + 2);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  // Center boresight square
  ctx.fillRect(cx - 2.5, cy - 2.5, 5, 5);
  ctx.strokeRect(cx - 2.5, cy - 2.5, 5, 5);

  // ============================================================================
  // 3. TOP 3-CELL FMA BAR FLOATING OVER BLUE SKY (737 MAX STYLE)
  // ============================================================================
  const fmaX = spdX + spdW + 6;
  const fmaW = altX - fmaX - 6;
  const fmaY = 3;
  const fmaH = 15;

  ctx.fillStyle = 'rgba(40, 44, 52, 0.65)';
  ctx.fillRect(fmaX, fmaY, fmaW, fmaH);

  const cellW = fmaW / 3;
  ctx.strokeStyle = 'rgba(226, 232, 240, 0.75)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(fmaX + cellW, fmaY + 1);
  ctx.lineTo(fmaX + cellW, fmaY + fmaH - 1);
  ctx.moveTo(fmaX + cellW * 2, fmaY + 1);
  ctx.lineTo(fmaX + cellW * 2, fmaY + fmaH - 1);
  ctx.stroke();

  const drawFmaCell = (idx: number, text: string, color: string, boxColor?: string) => {
    const x0 = fmaX + idx * cellW;
    const midX = x0 + cellW * 0.5;
    const midY = fmaY + fmaH * 0.5 + 0.5;
    if (boxColor) {
      ctx.strokeStyle = boxColor;
      ctx.lineWidth = 1.2;
      ctx.strokeRect(x0 + 2, fmaY + 1.5, cellW - 4, fmaH - 3);
    }
    ctx.fillStyle = color;
    ctx.font = `700 8.5px ${mono}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, midX, midY);
  };

  if (!hasAirspeed) {
    drawFmaCell(0, 'SPD FLT', '#fbbf24', '#fbbf24');
  } else if (!hasTempTas) {
    drawFmaCell(0, 'TAT FLT', '#fbbf24', '#fbbf24');
  } else if (isSupersonic) {
    drawFmaCell(0, `M${s.mach.toFixed(1)}`, '#38bdf8');
  } else {
    drawFmaCell(0, 'ADR SPD', '#4ade80');
  }

  if (ac.iruStatus === IruStatus.DeadReckoning) {
    drawFmaCell(1, 'IRS DR', '#fbbf24', '#fbbf24');
  } else if (ac.iruStatus === IruStatus.Fault) {
    drawFmaCell(1, 'IRU FLT', '#f87171', '#f87171');
  } else if ((ac.faultMask & 2) !== 0) {
    drawFmaCell(1, 'CHI2 REJ', '#fbbf24', '#fbbf24');
  } else {
    drawFmaCell(1, 'ESKF', '#4ade80');
  }

  if (ac.boz === BlackoutZone.Unreliable) {
    drawFmaCell(2, 'MAG BOZ', '#f87171', '#f87171');
  } else if (ac.boz === BlackoutZone.Caution) {
    drawFmaCell(2, 'BOZ CTN', '#fbbf24', '#fbbf24');
  } else {
    drawFmaCell(2, ac.isMems ? 'MEMS' : 'RLG', '#4ade80');
  }

  // ============================================================================
  // 4. LEFT TRANSLUCENT 737 MAX AIRSPEED TAPE (FLOATING OVER SKY/GROUND)
  // ============================================================================
  const env = SPEED_LIMITS[ac.aircraftType] ?? SPEED_LIMITS[AircraftType.B737];

  // Top magenta Mach/target speed box (classic 737 MAX `.790` box above speed tape)
  if (hasAirspeed) {
    ctx.fillStyle = '#030712';
    ctx.fillRect(spdX + 2, 4, spdW - 4, 15);
    ctx.fillStyle = '#e879f9';
    ctx.font = `700 10px ${mono}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    const machTopStr = s.mach >= 1.0 ? `M${s.mach.toFixed(2)}` : `.${Math.round(s.mach * 1000).toString().padStart(3, '0')}`;
    ctx.fillText(machTopStr, spdX + spdW * 0.5, 12);
  }

  // Translucent smoky-gray speed tape (no harsh border box, authentic 737 MAX style)
  ctx.fillStyle = 'rgba(42, 46, 54, 0.62)';
  ctx.fillRect(spdX, tapeTop, spdW, tapeH);

  if (hasAirspeed) {
    const casKt = s.casKt;
    const pxPerKt = 1.65;

    ctx.save();
    ctx.beginPath();
    ctx.rect(spdX, tapeTop, spdW, tapeH);
    ctx.clip();

    // Vmo Red/Black Barber Pole on right edge of tape
    const vmoY = cy - (env.vmoKt - casKt) * pxPerKt;
    if (vmoY > tapeTop) {
      const barH = Math.min(tapeTop + tapeH, vmoY) - tapeTop;
      if (barH > 0) {
        const bx = spdX + spdW - 4;
        ctx.fillStyle = '#ef4444';
        ctx.fillRect(bx, tapeTop, 4, barH);
        ctx.fillStyle = '#030712';
        for (let sy = Math.floor(tapeTop / 7) * 7; sy < tapeTop + barH; sy += 7) {
          ctx.fillRect(bx, sy, 4, 3.5);
        }
      }
    }

    // Low-speed amber/red hook band on right edge
    const vsY = cy - (env.vsKt - casKt) * pxPerKt;
    if (vsY < tapeTop + tapeH) {
      ctx.fillStyle = '#fbbf24';
      ctx.fillRect(spdX + spdW - 3.5, Math.max(tapeTop, vsY), 3.5, tapeTop + tapeH - Math.max(tapeTop, vsY));
    }

    // White scrolling ticks (10 kt minor, 20 kt labeled major)
    const minSpd = Math.max(0, Math.floor((casKt - 50) / 10) * 10);
    const maxSpd = Math.ceil((casKt + 50) / 10) * 10;
    ctx.strokeStyle = '#ffffff';
    ctx.fillStyle = '#ffffff';
    ctx.font = `700 10px ${mono}`;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';

    for (let k = minSpd; k <= maxSpd; k += 10) {
      const y = cy - (k - casKt) * pxPerKt;
      if (y < tapeTop - 6 || y > tapeTop + tapeH + 6) continue;
      const isMajor = k % 20 === 0;
      ctx.lineWidth = isMajor ? 1.3 : 0.9;
      ctx.beginPath();
      ctx.moveTo(spdX + spdW - 1, y);
      ctx.lineTo(spdX + spdW - (isMajor ? 7 : 4.5), y);
      ctx.stroke();
      if (isMajor) {
        ctx.fillText(String(k), spdX + spdW - 10, y);
      }
    }

    // Magenta 10s CAS Trend Vector Arrow (with hysteresis)
    const trendKt = s.casRateKt * 10;
    const trendPx = Math.max(-tapeH * 0.44, Math.min(tapeH * 0.44, -trendKt * pxPerKt));
    if (s.trendOn && Math.abs(trendPx) > 4) {
      const tx = spdX + spdW - 2;
      ctx.strokeStyle = '#e879f9';
      ctx.fillStyle = '#e879f9';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(tx, cy);
      ctx.lineTo(tx, cy + trendPx);
      ctx.stroke();
      const dir = trendPx < 0 ? -1 : 1;
      ctx.beginPath();
      ctx.moveTo(tx, cy + trendPx + dir * 2);
      ctx.lineTo(tx - 3, cy + trendPx - dir * 3);
      ctx.lineTo(tx + 3, cy + trendPx - dir * 3);
      ctx.closePath();
      ctx.fill();
    }
    ctx.restore();

    // 737 MAX Black Speed Pointer Box (extends slightly left of tape, rolling last digit drum!)
    const boxL = spdX - 8;
    const boxR = spdX + spdW - 5;
    const tipX = spdX + spdW + 1;
    const boxH = 22;
    ctx.fillStyle = '#030712';
    ctx.strokeStyle = casKt > env.vmoKt ? '#ef4444' : '#ffffff';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(boxL, cy - boxH * 0.5);
    ctx.lineTo(boxR, cy - boxH * 0.5);
    ctx.lineTo(boxR, cy - 4);
    ctx.lineTo(tipX, cy);
    ctx.lineTo(boxR, cy + 4);
    ctx.lineTo(boxR, cy + boxH * 0.5);
    ctx.lineTo(boxL, cy + boxH * 0.5);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Rolling 1-kt unit drum on the right digit (authentic 737 MAX speed box!)
    ctx.save();
    ctx.beginPath();
    ctx.rect(boxL + 1, cy - boxH * 0.5 + 1.5, boxR - boxL - 2, boxH - 3);
    ctx.clip();

    const snappedSpd = Math.max(0, Math.round(casKt));
    const tensAndHundreds = Math.floor(snappedSpd / 10);
    const drumX = boxR - 7;
    ctx.fillStyle = casKt > env.vmoKt ? '#f87171' : '#ffffff';
    ctx.font = `700 12px ${mono}`;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    ctx.fillText(String(tensAndHundreds).padStart(2, '0'), drumX - 5, cy + 0.5);

    const centerKt = Math.round(casKt);
    const fracKt = casKt - centerKt;
    ctx.font = `700 11px ${mono}`;
    ctx.textAlign = 'center';
    for (let d = -1; d <= 1; d++) {
      const digit = (((centerKt + d) % 10) + 10) % 10;
      const y = cy + 0.5 - (d - fracKt) * 12;
      ctx.fillText(String(digit), drumX, y);
    }
    ctx.restore();

    // Bottom crisp white Mach readout (exact 737 MAX `.789` below speed tape)
    ctx.fillStyle = '#ffffff';
    ctx.font = `700 10.5px ${mono}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    const machBotStr = s.mach >= 1.0 ? `M${s.mach.toFixed(2)}` : `.${Math.round(s.mach * 1000).toString().padStart(3, '0')}`;
    ctx.fillText(machBotStr, spdX + spdW * 0.5, tapeTop + tapeH + 10);
  } else {
    // Classic Boeing Amber SPD Fault Flag
    ctx.fillStyle = '#030712';
    ctx.strokeStyle = '#fbbf24';
    ctx.lineWidth = 1.5;
    ctx.fillRect(spdX + 4, cy - 11, spdW - 8, 22);
    ctx.strokeRect(spdX + 4, cy - 11, spdW - 8, 22);
    ctx.fillStyle = '#fbbf24';
    ctx.font = `700 11px ${mono}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('SPD', spdX + spdW * 0.5, cy + 0.5);
  }

  // ============================================================================
  // 5. RIGHT TRANSLUCENT 737 MAX ALTITUDE TAPE + METRIC BOX + TRAPEZOIDAL VSI
  // ============================================================================
  const baroFt = s.baroFt;
  const paFt = s.paFt;
  const vsiFpm = s.vsiFpm;

  // Top magenta flight-level / pressure alt target block (exact 737 MAX style)
  ctx.fillStyle = '#030712';
  ctx.fillRect(altX, 3, altW, 20);
  ctx.fillStyle = '#e879f9';
  ctx.font = `700 8.5px ${mono}`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(`${Math.round(ac.adcPa)}M`, altX + altW * 0.5, 8.5);
  ctx.font = `700 9.5px ${mono}`;
  ctx.fillText(paFt >= 18000 ? `FL${Math.round(paFt / 100)}` : `${Math.round(paFt / 10) * 10}`, altX + altW * 0.5, 18);

  // Translucent smoky-gray altitude tape floating directly over sky/ground
  ctx.fillStyle = 'rgba(42, 46, 54, 0.62)';
  ctx.fillRect(altX, tapeTop, altW, tapeH);

  const pxPerFt = 0.095;
  ctx.save();
  ctx.beginPath();
  ctx.rect(altX, tapeTop, altW, tapeH);
  ctx.clip();

  const minAlt = Math.floor((baroFt - 750) / 100) * 100;
  const maxAlt = Math.ceil((baroFt + 750) / 100) * 100;
  ctx.strokeStyle = '#ffffff';
  ctx.fillStyle = '#ffffff';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';

  for (let a = minAlt; a <= maxAlt; a += 100) {
    const y = cy - (a - baroFt) * pxPerFt;
    if (y < tapeTop - 8 || y > tapeTop + tapeH + 8) continue;
    const isThousand = a % 1000 === 0;
    const isEvenHundred = a % 200 === 0;
    ctx.lineWidth = isThousand ? 1.5 : isEvenHundred ? 1.0 : 0.8;
    ctx.beginPath();
    ctx.moveTo(altX, y);
    ctx.lineTo(altX + (isThousand ? 7 : isEvenHundred ? 5 : 3.5), y);
    ctx.stroke();

    if (isThousand) {
      const kStr = String(a / 1000);
      ctx.font = `700 10px ${mono}`;
      ctx.fillText(kStr, altX + 9, y);
      const kW = ctx.measureText(kStr).width;
      ctx.font = `600 8px ${mono}`;
      ctx.fillText('000', altX + 10 + kW, y + 0.5);
      ctx.lineWidth = 0.9;
      ctx.beginPath();
      ctx.moveTo(altX + 8, y - 6.5);
      ctx.lineTo(altX + altW - 2, y - 6.5);
      ctx.moveTo(altX + 8, y + 6.5);
      ctx.lineTo(altX + altW - 2, y + 6.5);
      ctx.stroke();
    } else if (isEvenHundred) {
      const th = Math.floor(Math.abs(a) / 1000);
      const rem = String(((a % 1000) + 1000) % 1000).padStart(3, '0');
      ctx.font = `700 9px ${mono}`;
      ctx.fillText(String(th), altX + 9, y);
      const thW = ctx.measureText(String(th)).width;
      ctx.font = `600 8px ${mono}`;
      ctx.fillStyle = '#e2e8f0';
      ctx.fillText(rem, altX + 10 + thW, y + 0.5);
      ctx.fillStyle = '#ffffff';
    }
  }
  ctx.restore();

  // 737 MAX Metric Altitude Box perched directly ON TOP of the rolling feet box (`10056M`)
  const altBoxH = 24;
  const altTipX = altX - 1;
  const altBoxL = altX + 6;
  const altBoxR = altX + altW + 7;

  const metricH = 13;
  ctx.fillStyle = '#030712';
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.2;
  ctx.fillRect(altBoxL + 4, cy - altBoxH * 0.5 - metricH, altBoxR - altBoxL - 4, metricH);
  ctx.strokeRect(altBoxL + 4, cy - altBoxH * 0.5 - metricH, altBoxR - altBoxL - 4, metricH);
  ctx.fillStyle = '#ffffff';
  ctx.font = `700 8.5px ${mono}`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(`${Math.round(s.baroM)}M`, altBoxL + 4 + (altBoxR - altBoxL - 4) * 0.5, cy - altBoxH * 0.5 - metricH * 0.5 + 0.5);

  // 737 MAX Altitude Pointer Box (left chevron + 20-ft rolling last-two-digit drum)
  ctx.fillStyle = '#030712';
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.4;
  ctx.beginPath();
  ctx.moveTo(altBoxR, cy - altBoxH * 0.5);
  ctx.lineTo(altBoxL, cy - altBoxH * 0.5);
  ctx.lineTo(altBoxL, cy - 4);
  ctx.lineTo(altTipX, cy);
  ctx.lineTo(altBoxL, cy + 4);
  ctx.lineTo(altBoxL, cy + altBoxH * 0.5);
  ctx.lineTo(altBoxR, cy + altBoxH * 0.5);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  const snapped20 = Math.round(baroFt / 20) * 20;
  const altSign = snapped20 < 0 ? '-' : '';
  const absSnapped = Math.abs(snapped20);
  const thousands = Math.floor(absSnapped / 1000);
  const hundreds = Math.floor((absSnapped % 1000) / 100);
  const altDrumX = altBoxR - 10;
  const altFixedR = altDrumX - 9;

  ctx.save();
  ctx.beginPath();
  ctx.rect(altBoxL + 1, cy - altBoxH * 0.5 + 1.5, altBoxR - altBoxL - 2, altBoxH - 3);
  ctx.clip();

  ctx.fillStyle = '#ffffff';
  ctx.textBaseline = 'middle';
  if (thousands > 0) {
    ctx.font = `700 12px ${mono}`;
    ctx.textAlign = 'right';
    ctx.fillText(`${altSign}${thousands}`, altFixedR - 7, cy + 0.5);
    ctx.font = `600 9.5px ${mono}`;
    ctx.fillText(String(hundreds), altFixedR, cy + 0.5);
  } else {
    ctx.font = `600 10px ${mono}`;
    ctx.textAlign = 'right';
    ctx.fillText(`${altSign}${hundreds}`, altFixedR, cy + 0.5);
  }

  const slot20 = baroFt / 20;
  const centerSlot = Math.round(slot20);
  const fracSlot = slot20 - centerSlot;
  ctx.font = `600 9px ${mono}`;
  ctx.textAlign = 'center';
  for (let d = -1; d <= 1; d++) {
    const val = (((centerSlot + d) * 20) % 100 + 100) % 100;
    const y = cy + 0.5 - (d - fracSlot) * 11.5;
    ctx.fillText(String(val).padStart(2, '0'), altDrumX, y);
  }
  ctx.restore();

  // Bottom green STD / QNH baro reference (exact 737 MAX position over brown ground)
  const isStd = Math.abs(ac.adcQnh - 101325) < 15;
  const baroWarn = !isStd && paFt > 18000;
  ctx.fillStyle = baroWarn ? '#fbbf24' : '#4ade80';
  ctx.font = `700 10.5px ${mono}`;
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(isStd ? 'STD' : `${(ac.adcQnh / 100).toFixed(0)}`, altX + altW * 0.5, tapeTop + tapeH + 10);

  // Translucent 737 MAX Trapezoidal VSI floating directly over sky/ground
  const vsiTop = tapeTop + 14;
  const vsiH = tapeH - 28;
  const vsiHalfH = vsiH * 0.5;
  const vsiRightCut = 10;

  ctx.fillStyle = 'rgba(42, 46, 54, 0.62)';
  ctx.beginPath();
  ctx.moveTo(vsiX, vsiTop);
  ctx.lineTo(vsiX + vsiW - vsiRightCut, vsiTop);
  ctx.lineTo(vsiX + vsiW, vsiTop + 18);
  ctx.lineTo(vsiX + vsiW, vsiTop + vsiH - 18);
  ctx.lineTo(vsiX + vsiW - vsiRightCut, vsiTop + vsiH);
  ctx.lineTo(vsiX, vsiTop + vsiH);
  ctx.closePath();
  ctx.fill();

  ctx.strokeStyle = '#ffffff';
  ctx.fillStyle = '#ffffff';
  ctx.font = `700 8px ${mono}`;
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';

  for (const val of [-6000, -2000, -1000, -500, 0, 500, 1000, 2000, 6000]) {
    const y = cy - vsiFpmToNorm(val) * (vsiHalfH - 6);
    const isLabeled = Math.abs(val) === 1000 || Math.abs(val) === 2000 || Math.abs(val) === 6000;
    const isZero = val === 0;
    ctx.lineWidth = isZero ? 1.8 : isLabeled ? 1.2 : 0.8;
    ctx.beginPath();
    ctx.moveTo(vsiX + 1, y);
    ctx.lineTo(vsiX + (isZero ? 7 : isLabeled ? 5.5 : 4), y);
    ctx.stroke();
    if (isLabeled) {
      ctx.fillText(String(Math.abs(val) / 1000), vsiX + 7.5, y);
    }
  }

  // White VSI pointer needle
  const vsiNeedleY = cy - vsiFpmToNorm(vsiFpm) * (vsiHalfH - 6);
  ctx.save();
  ctx.beginPath();
  ctx.rect(vsiX, vsiTop, vsiW, vsiH);
  ctx.clip();
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(vsiX + vsiW + 16, cy);
  ctx.lineTo(vsiX + 13, vsiNeedleY);
  ctx.stroke();
  ctx.restore();

  // Digital VSI Readout (737 MAX hysteresis >=400 on / <250 off, 50 fpm steps)
  if (s.vsiDigitalOn) {
    const vsiTextY = vsiFpm > 0 ? vsiTop - 7 : vsiTop + vsiH + 8;
    const dispVsi = Math.round(vsiFpm / 50) * 50;
    ctx.fillStyle = '#ffffff';
    ctx.font = `700 8.5px ${mono}`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(`${dispVsi > 0 ? '+' : ''}${dispVsi}`, vsiX + vsiW * 0.5, vsiTextY);
  }

  ctx.restore(); // End upper full-bleed sky/ground clip

  // ============================================================================
  // 6. LOWER BLACK 737 MAX COMPASS DOME + GS/TAS/WIND VECTOR + BOTTOM STATUS
  // ============================================================================
  ctx.fillStyle = '#02040a';
  ctx.fillRect(0, lowerY, w, lowerH);

  // Subtle divider line between brown ground and black lower compass panel
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(0, lowerY + 0.5);
  ctx.lineTo(w, lowerY + 0.5);
  ctx.stroke();

  const useTrueHdg = ac.boz === BlackoutZone.Unreliable;
  const activeHdg = useTrueHdg ? s.hdgTrue : s.hdgMag;

  // 737 MAX Smoky-Gray Semicircular Compass Dome
  const compR = Math.min(72, Math.max(58, lowerH - 18));
  const compTop = lowerY + 10;
  const compCy = compTop + compR;

  ctx.save();
  ctx.beginPath();
  ctx.rect(0, lowerY + 1, w, lowerH - 14);
  ctx.clip();

  // Radial smoky-gray compass dome (matching the exact 737 MAX photo!)
  const domeGrad = ctx.createRadialGradient(cx, compCy, 10, cx, compCy, compR);
  domeGrad.addColorStop(0, 'rgba(65, 70, 78, 0.25)');
  domeGrad.addColorStop(0.75, 'rgba(82, 88, 98, 0.65)');
  domeGrad.addColorStop(1, 'rgba(105, 112, 124, 0.78)');
  ctx.fillStyle = domeGrad;
  ctx.beginPath();
  ctx.arc(cx, compCy, compR, Math.PI, Math.PI * 2);
  ctx.fill();

  // Rotating 5° & 10° compass ticks + 30° labels
  const startDeg = Math.floor((activeHdg - 80) / 5) * 5;
  const endDeg = Math.ceil((activeHdg + 80) / 5) * 5;

  for (let d = startDeg; d <= endDeg; d += 5) {
    const diff = d - activeHdg;
    const rad = ((diff - 90) * Math.PI) / 180;
    const deg360 = Math.round(wrapDeg360(d));
    const isTen = deg360 % 10 === 0;
    const isThirty = deg360 % 30 === 0;
    const tickLen = isTen ? 6.5 : 3.5;

    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = isTen ? 1.3 : 0.9;
    ctx.beginPath();
    ctx.moveTo(cx + Math.cos(rad) * compR, compCy + Math.sin(rad) * compR);
    ctx.lineTo(cx + Math.cos(rad) * (compR - tickLen), compCy + Math.sin(rad) * (compR - tickLen));
    ctx.stroke();

    if (isThirty) {
      const lbl = deg360 === 0 ? '36' : String(deg360 / 10);
      ctx.save();
      ctx.translate(cx + Math.cos(rad) * (compR - 14), compCy + Math.sin(rad) * (compR - 14));
      ctx.rotate((diff * Math.PI) / 180);
      ctx.fillStyle = '#ffffff';
      ctx.font = `700 9px ${mono}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(lbl, 0, 0);
      ctx.restore();
    }
  }

  // Vertical dashed magenta + solid white TRK line from compass center to rim
  const trkRad = ((driftDeg - 90) * Math.PI) / 180;
  ctx.strokeStyle = '#e879f9';
  ctx.lineWidth = 1.4;
  ctx.setLineDash([4, 3]);
  ctx.beginPath();
  ctx.moveTo(cx, compCy);
  ctx.lineTo(cx + Math.cos(trkRad) * compR, compCy + Math.sin(trkRad) * compR);
  ctx.stroke();
  ctx.setLineDash([]);

  ctx.restore(); // End compass dome clip

  // Fixed white inverted lubber triangle at top of compass dome
  ctx.fillStyle = '#02040a';
  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.3;
  ctx.beginPath();
  ctx.moveTo(cx, compTop + 2);
  ctx.lineTo(cx - 4.5, compTop - 6);
  ctx.lineTo(cx + 4.5, compTop - 6);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  // LEFT CORNER (exact 737 MAX ND corner): GS / TAS + Wind Dir/Spd + Rotating Wind Arrow!
  const windValid = hasAirspeed && hasTempTas;
  ctx.fillStyle = '#ffffff';
  ctx.font = `700 9.5px ${mono}`;
  ctx.textAlign = 'left';
  ctx.textBaseline = 'top';
  ctx.fillText(`GS ${Math.round(s.gsKt)}  TAS ${windValid ? Math.round(s.tasKt) : '---'}`, 6, lowerY + 5);

  if (windValid) {
    const wDirStr = Math.round(wrapDeg360(s.windDirTrue)).toString().padStart(3, '0');
    const wSpdStr = Math.round(s.windSpdKt);
    ctx.fillText(`${wDirStr}°/${wSpdStr}`, 6, lowerY + 18);

    // Rotating white wind arrow (points in wind TO direction relative to aircraft heading!)
    if (s.windSpdKt > 1.5) {
      const relWindToDeg = wrapDeg180(s.windDirTrue + 180 - s.hdgTrue);
      const arrowRad = ((relWindToDeg - 90) * Math.PI) / 180;
      const ax = 24;
      const ay = lowerY + 45;
      const halfLen = 11;
      const x1 = ax - Math.cos(arrowRad) * halfLen;
      const y1 = ay - Math.sin(arrowRad) * halfLen;
      const x2 = ax + Math.cos(arrowRad) * halfLen;
      const y2 = ay + Math.sin(arrowRad) * halfLen;

      ctx.strokeStyle = '#ffffff';
      ctx.fillStyle = '#ffffff';
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();

      const headLen = 5;
      ctx.beginPath();
      ctx.moveTo(x2, y2);
      ctx.lineTo(x2 - Math.cos(arrowRad - 0.5) * headLen, y2 - Math.sin(arrowRad - 0.5) * headLen);
      ctx.lineTo(x2 - Math.cos(arrowRad + 0.5) * headLen, y2 - Math.sin(arrowRad + 0.5) * headLen);
      ctx.closePath();
      ctx.fill();
    }
  } else {
    ctx.fillStyle = '#fbbf24';
    ctx.fillText('---°/--', 6, lowerY + 18);
  }

  // BOTTOM-LEFT & BOTTOM-RIGHT green 737 MAX corner data (AOA & WMM Declination)
  const botTextY1 = h - 22;
  const botTextY2 = h - 10;
  ctx.font = `700 8.5px ${mono}`;
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  ctx.fillStyle = s.aoa > 18 ? '#f87171' : s.aoa > 14 ? '#fbbf24' : '#4ade80';
  ctx.fillText(`AOA ${s.aoa.toFixed(1)}°`, 6, botTextY2);

  const declDeg = wrapDeg180(s.hdgTrue - s.hdgMag);
  const declSign = declDeg >= 0 ? 'E' : 'W';
  ctx.textAlign = 'right';
  ctx.fillStyle = useTrueHdg ? '#f87171' : '#4ade80';
  ctx.fillText(`VAR ${Math.abs(declDeg).toFixed(1)}°${declSign}`, w - 6, botTextY1);
  ctx.fillStyle = '#94a3b8';
  ctx.fillText(`TRK ${Math.round(wrapDeg360(s.trkTrue)).toString().padStart(3, '0')}°T`, w - 6, botTextY2);

  // BOTTOM-CENTER: classic 737 MAX `HDG 086 MAG` (or amber `TRU` in Arctic BOZ)
  const hdgDisp = Math.round(wrapDeg360(activeHdg)).toString().padStart(3, '0');
  ctx.textAlign = 'center';
  ctx.font = `700 9.5px ${mono}`;
  ctx.fillStyle = '#e879f9';
  ctx.fillText(`HDG ${hdgDisp}`, cx - 14, botTextY2);
  ctx.fillStyle = useTrueHdg ? '#fbbf24' : '#4ade80';
  ctx.fillText(useTrueHdg ? 'TRU' : 'MAG', cx + 26, botTextY2);

  // Outer crisp display bezel
  ctx.strokeStyle = 'rgba(71, 85, 105, 0.55)';
  ctx.lineWidth = 1;
  ctx.strokeRect(0.5, 0.5, w - 1, h - 1);

  ctx.restore();
}

export function drawWindCompass(canvas: HTMLCanvasElement, ac: AircraftTelemetry): void {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const size = canvas.clientWidth || 82;
  if (canvas.width !== Math.round(size * dpr) || canvas.height !== Math.round(size * dpr)) {
    canvas.width = Math.round(size * dpr);
    canvas.height = Math.round(size * dpr);
  }
  const ctx = canvas.getContext('2d');
  if (!ctx) return;

  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, size, size);

  const cx = size / 2;
  const cy = size / 2;
  const r = size * 0.42;

  ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(cx, cy, r, 0, Math.PI * 2);
  ctx.stroke();

  ctx.fillStyle = '#94a3b8';
  ctx.font = '700 9px ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText('N', cx, cy - r - 5);

  const hdgA = ((ac.iruHdgTrue - 90) * Math.PI) / 180;
  ctx.strokeStyle = '#38bdf8';
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(cx + Math.cos(hdgA) * (r * 0.85), cy + Math.sin(hdgA) * (r * 0.85));
  ctx.stroke();

  const trkA = ((ac.iruTrkTrue - 90) * Math.PI) / 180;
  ctx.strokeStyle = '#34d399';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(cx + Math.cos(trkA) * (r * 0.72), cy + Math.sin(trkA) * (r * 0.72));
  ctx.stroke();

  if (ac.windSpd > 0.5) {
    const toA = ((ac.windDirTrue + 180 - 90) * Math.PI) / 180;
    const len = Math.min(r * 0.85, Math.max(10, ac.windSpd * 0.9));
    ctx.strokeStyle = '#fbbf24';
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(cx - Math.cos(toA) * len * 0.5, cy - Math.sin(toA) * len * 0.5);
    ctx.lineTo(cx + Math.cos(toA) * len * 0.5, cy + Math.sin(toA) * len * 0.5);
    ctx.stroke();
  }
  ctx.restore();
}
