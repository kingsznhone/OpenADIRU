import { MPS_TO_FPM, MPS_TO_KT, M_TO_FT, type AircraftTelemetry } from '../types/telemetry';

export function drawPFD(canvas: HTMLCanvasElement, ac: AircraftTelemetry): void {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth || 320;
  const h = canvas.clientHeight || 205;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext('2d');
  if (!ctx) return;

  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, w, h);

  const cx = w * 0.5;
  const cy = h * 0.45;
  const horizonW = w * 0.54;
  const horizonH = h * 0.68;
  const hx = cx - horizonW * 0.5;
  const hy = cy - horizonH * 0.5;

  const rollRad = (ac.iruRoll * Math.PI) / 180;
  const pxPerDeg = horizonH / 46;

  // 1. Artificial Horizon
  ctx.save();
  ctx.beginPath();
  ctx.roundRect(hx, hy, horizonW, horizonH, 8);
  ctx.clip();

  ctx.translate(cx, cy);
  ctx.rotate(-rollRad);
  ctx.translate(0, ac.iruPitch * pxPerDeg);

  const skyGrad = ctx.createLinearGradient(0, -horizonH * 2, 0, 0);
  skyGrad.addColorStop(0, '#0a3a6e');
  skyGrad.addColorStop(1, '#1d75c2');
  ctx.fillStyle = skyGrad;
  ctx.fillRect(-horizonW * 2, -horizonH * 2.5, horizonW * 4, horizonH * 2.5);

  const gndGrad = ctx.createLinearGradient(0, 0, 0, horizonH * 2);
  gndGrad.addColorStop(0, '#784820');
  gndGrad.addColorStop(1, '#3d220e');
  ctx.fillStyle = gndGrad;
  ctx.fillRect(-horizonW * 2, 0, horizonW * 4, horizonH * 2.5);

  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.moveTo(-horizonW * 2, 0);
  ctx.lineTo(horizonW * 2, 0);
  ctx.stroke();

  ctx.strokeStyle = 'rgba(255,255,255,0.85)';
  ctx.fillStyle = '#ffffff';
  ctx.font = '600 9px ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  for (let deg = -30; deg <= 30; deg += 5) {
    if (deg === 0) continue;
    const y = -deg * pxPerDeg;
    const isMajor = deg % 10 === 0;
    const halfLen = isMajor ? 24 : 11;
    ctx.lineWidth = isMajor ? 1.4 : 1.0;
    ctx.beginPath();
    ctx.moveTo(-halfLen, y);
    ctx.lineTo(halfLen, y);
    ctx.stroke();
    if (isMajor) {
      ctx.fillText(String(Math.abs(deg)), -halfLen - 11, y);
      ctx.fillText(String(Math.abs(deg)), halfLen + 11, y);
    }
  }
  ctx.restore();

  ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.roundRect(hx, hy, horizonW, horizonH, 8);
  ctx.stroke();

  // Bank scale & pointer
  ctx.save();
  ctx.translate(cx, cy);
  const arcR = horizonH * 0.44;
  ctx.strokeStyle = 'rgba(255,255,255,0.6)';
  ctx.lineWidth = 1.2;
  ctx.beginPath();
  ctx.arc(0, 0, arcR, -Math.PI * 0.78, -Math.PI * 0.22);
  ctx.stroke();
  for (const bank of [-45, -30, -20, -10, 0, 10, 20, 30, 45]) {
    const a = -Math.PI / 2 + (bank * Math.PI) / 180;
    const len = bank % 30 === 0 ? 7 : 4;
    ctx.beginPath();
    ctx.moveTo(Math.cos(a) * arcR, Math.sin(a) * arcR);
    ctx.lineTo(Math.cos(a) * (arcR + len), Math.sin(a) * (arcR + len));
    ctx.stroke();
  }
  ctx.rotate(-rollRad);
  ctx.fillStyle = '#fbbf24';
  ctx.beginPath();
  ctx.moveTo(0, -arcR + 1);
  ctx.lineTo(-4, -arcR + 8);
  ctx.lineTo(4, -arcR + 8);
  ctx.closePath();
  ctx.fill();
  ctx.restore();

  // Fixed boresight wings
  ctx.strokeStyle = '#fbbf24';
  ctx.lineWidth = 2.4;
  ctx.beginPath();
  ctx.moveTo(cx - 28, cy);
  ctx.lineTo(cx - 10, cy);
  ctx.lineTo(cx - 10, cy + 5);
  ctx.moveTo(cx + 28, cy);
  ctx.lineTo(cx + 10, cy);
  ctx.lineTo(cx + 10, cy + 5);
  ctx.stroke();
  ctx.fillStyle = '#fbbf24';
  ctx.fillRect(cx - 2.5, cy - 2.5, 5, 5);

  // 2. Left Airspeed Tape
  const tapeW = w * 0.19;
  const spdX = 6;
  ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
  ctx.fillRect(spdX, hy, tapeW, horizonH);
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
  ctx.strokeRect(spdX, hy, tapeW, horizonH);

  const hasAirspeed = (ac.adcValidFlags & 2) !== 0;
  if (hasAirspeed) {
    const casKt = ac.adcCas * MPS_TO_KT;
    const trendPx = Math.max(-horizonH * 0.4, Math.min(horizonH * 0.4, -(ac.adcCasRate * MPS_TO_KT * 10) * 1.4));
    if (Math.abs(trendPx) > 2) {
      ctx.strokeStyle = '#d946ef';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(spdX + tapeW - 4, cy);
      ctx.lineTo(spdX + tapeW - 4, cy + trendPx);
      ctx.stroke();
    }
    ctx.fillStyle = '#0f172a';
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 1.2;
    ctx.fillRect(spdX + 2, cy - 11, tapeW - 4, 22);
    ctx.strokeRect(spdX + 2, cy - 11, tapeW - 4, 22);
    ctx.fillStyle = '#f8fafc';
    ctx.font = '700 12px ui-monospace, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(Math.round(casKt).toString().padStart(3, '0'), spdX + tapeW * 0.5, cy);

    ctx.fillStyle = '#38bdf8';
    ctx.font = '600 10px ui-monospace, monospace';
    ctx.fillText(`M${ac.adcMach.toFixed(2)}`, spdX + tapeW * 0.5, hy + horizonH - 12);
    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 9px ui-monospace, monospace';
    ctx.fillText('CAS KT', spdX + tapeW * 0.5, hy + 10);
  } else {
    ctx.fillStyle = '#ef4444';
    ctx.font = '700 11px ui-monospace, monospace';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('SPD', spdX + tapeW * 0.5, cy - 7);
    ctx.fillText('FAULT', spdX + tapeW * 0.5, cy + 7);
  }

  // 3. Right Altitude Tape
  const altX = w - tapeW - 6;
  ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
  ctx.fillRect(altX, hy, tapeW, horizonH);
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
  ctx.strokeRect(altX, hy, tapeW, horizonH);

  const baroFt = ac.adcBaroAlt * M_TO_FT;
  const vsiFpm = ac.adcVsi * MPS_TO_FPM;
  ctx.fillStyle = '#0f172a';
  ctx.strokeStyle = '#34d399';
  ctx.lineWidth = 1.2;
  ctx.fillRect(altX + 2, cy - 11, tapeW - 4, 22);
  ctx.strokeRect(altX + 2, cy - 11, tapeW - 4, 22);
  ctx.fillStyle = '#f8fafc';
  ctx.font = '700 11px ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(Math.round(baroFt).toString(), altX + tapeW * 0.5, cy);

  ctx.fillStyle = '#94a3b8';
  ctx.font = '600 9px ui-monospace, monospace';
  ctx.fillText('ALT FT', altX + tapeW * 0.5, hy + 10);

  ctx.fillStyle = Math.abs(vsiFpm) > 300 ? '#34d399' : '#cbd5e1';
  ctx.fillText(`${vsiFpm >= 0 ? '+' : ''}${Math.round(vsiFpm)} fpm`, altX + tapeW * 0.5, hy + horizonH - 24);
  ctx.fillStyle = '#fbbf24';
  ctx.fillText(`Q${(ac.adcQnh / 100).toFixed(0)}`, altX + tapeW * 0.5, hy + horizonH - 10);

  // 4. Bottom Heading Tape
  const hdgY = hy + horizonH + 8;
  const hdgH = h - hdgY - 6;
  ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
  ctx.fillRect(hx, hdgY, horizonW, hdgH);
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
  ctx.strokeRect(hx, hdgY, horizonW, hdgH);

  ctx.fillStyle = '#f8fafc';
  ctx.font = '700 11px ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  const hdgT = Math.round(ac.iruHdgTrue).toString().padStart(3, '0');
  const hdgM = Math.round(ac.iruHdgMag).toString().padStart(3, '0');
  const trkT = Math.round(ac.iruTrkTrue).toString().padStart(3, '0');
  ctx.fillText(`HDG ${hdgT}°T / ${hdgM}°M   TRK ${trkT}°T`, cx, hdgY + hdgH * 0.5);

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
