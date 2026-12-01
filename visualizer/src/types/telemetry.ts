export const MPS_TO_KT = 1.9438444924;
export const M_TO_FT = 3.28084;
export const MPS_TO_FPM = 196.8503937;

export const enum RouteType {
  GreatCircle = 0,
  Figure8 = 1,
  ClimbDescent = 2,
  Orbit = 3,
}

export const enum AircraftType {
  C172 = 0,
  KingAir = 1,
  B737 = 2,
  B777 = 3,
  SR71 = 4,
}

export const enum IruStatus {
  Uninitialized = 0,
  Nav = 1,
  DeadReckoning = 2,
  Fault = 3,
}

export const enum AdcStatus {
  Uninitialized = 0,
  Normal = 1,
  Degraded = 2,
  Fault = 3,
}

export const enum BlackoutZone {
  Normal = 0,
  Caution = 1,
  Unreliable = 2,
}

export const enum FaultType {
  GpsOutage = 0,
  GpsSpoof = 1,
  PitotIce = 2,
  StaticBlock = 3,
  PitotTrapped = 4,
  TatFault = 5,
  AoaJam = 6,
  GpsRamp = 7,
  GyroRunaway = 8,
  GnssJamming = 9,
  WindShear = 10,
}

export interface RouteMeta {
  readonly name: string;
  readonly short: string;
  readonly color: number;
  readonly css: string;
}

export const ROUTE_META: readonly RouteMeta[] = [
  { name: 'GREAT CIRCLE', short: '大圆', color: 0x38bdf8, css: '#38bdf8' },
  { name: 'FIGURE-8',     short: '8字',  color: 0xe879f9, css: '#e879f9' },
  { name: 'CLIMB / DESC', short: '升降', color: 0x34d399, css: '#34d399' },
  { name: 'ORBIT',        short: '盘旋', color: 0xfbbf24, css: '#fbbf24' },
];

export interface AircraftMeta {
  readonly code: string;
  readonly badgeCss: string;
  readonly scaleMult: number;
}

export const AIRCRAFT_META: readonly AircraftMeta[] = [
  { code: 'C172', badgeCss: '#a3e635', scaleMult: 0.78 },
  { code: 'BE35', badgeCss: '#2dd4bf', scaleMult: 0.90 },
  { code: 'B737', badgeCss: '#38bdf8', scaleMult: 1.00 },
  { code: 'B777', badgeCss: '#818cf8', scaleMult: 1.22 },
  { code: 'SR71', badgeCss: '#f43f5e', scaleMult: 1.18 },
];

const PRESET_CALLSIGNS: readonly string[] = [
  'SR71-01 GLOBAL',
  'B777-101 PEK-JFK',
  'B777-102 LHR-ARC',
  'B777-103 SYD-SCL',
  'B737-201 SHA-DOM',
  'B737-202 HND-ORB',
  'BE35-301 ZRH-XC',
  'BE35-302 ARC-BOZ',
  'C172-401 LAX-TRN',
  'C172-402 SIN-TRN',
];

export interface AircraftTelemetry {
  readonly idx: number;
  readonly callsign: string;
  readonly routeType: RouteType;
  readonly aircraftType: AircraftType;
  readonly isMems: boolean;

  readonly trueLat: number;
  readonly trueLon: number;
  readonly trueAlt: number;
  readonly trueRoll: number;
  readonly truePitch: number;
  readonly trueHdg: number;
  readonly trueGs: number;
  readonly trueTas: number;
  readonly trueWindSpd: number;
  readonly trueWindDir: number;

  readonly iruLat: number;
  readonly iruLon: number;
  readonly iruAlt: number;
  readonly iruRoll: number;
  readonly iruPitch: number;
  readonly iruHdgTrue: number;
  readonly iruHdgMag: number;
  readonly iruGs: number;
  readonly iruVs: number;
  readonly iruTrkTrue: number;
  readonly posErr: number;
  readonly iruStatus: IruStatus;
  readonly boz: BlackoutZone;
  readonly posHSigma: number;
  readonly gb0: number;
  readonly gb1: number;
  readonly gb2: number;

  readonly adcPa: number;
  readonly adcBaroAlt: number;
  readonly adcVsi: number;
  readonly adcMach: number;
  readonly adcCas: number;
  readonly adcEas: number;
  readonly adcTas: number;
  readonly adcCasRate: number;
  readonly adcSat: number;
  readonly adcTat: number;
  readonly adcAoa: number;
  readonly adcQnh: number;
  readonly adcStatus: AdcStatus;
  readonly adcValidFlags: number;

  readonly windSpd: number;
  readonly windDirTrue: number;
  readonly headwind: number;
  readonly crosswind: number;
  readonly faultMask: number;
  readonly routeProgress: number;
  readonly lapsCompleted: number;
}

export type WorkerCommand =
  | { type: 'setScale'; scale: number }
  | { type: 'spawn'; aircraftType: AircraftType; routeType: number }
  | { type: 'setFault'; idx: number; faultType: FaultType; enabled: boolean }
  | { type: 'setQnh'; idx: number; qnhPa: number }
  | { type: 'setImuGrade'; idx: number; isMems: boolean }
  | { type: 'reset' };

export type WorkerEvent =
  | { type: 'ready' }
  | { type: 'error'; message: string }
  | { type: 'spawned'; idx: number }
  | { type: 'route'; idx: number; routeType: RouteType; points: Float64Array }
  | { type: 'frame'; simTime: number; count: number; stride: number; data: Float64Array };

export function unpackTelemetry(data: Float64Array, count: number, stride: number): AircraftTelemetry[] {
  const list: AircraftTelemetry[] = [];
  for (let i = 0; i < count; i++) {
    const o = i * stride;
    const aircraftType = (stride > 50 ? Math.round(data[o + 50]) : AircraftType.B737) as AircraftType;
    const acMeta = AIRCRAFT_META[aircraftType] ?? AIRCRAFT_META[AircraftType.B737];
    list.push({
      idx: i,
      callsign: PRESET_CALLSIGNS[i] ?? `${acMeta.code}-${500 + i}`,
      routeType: Math.round(data[o + 0]) as RouteType,
      aircraftType,
      isMems: data[o + 1] > 0.5,
      trueLat: data[o + 2], trueLon: data[o + 3], trueAlt: data[o + 4],
      trueRoll: data[o + 5], truePitch: data[o + 6], trueHdg: data[o + 7],
      trueGs: data[o + 8], trueTas: data[o + 9],
      trueWindSpd: data[o + 10], trueWindDir: data[o + 11],
      iruLat: data[o + 12], iruLon: data[o + 13], iruAlt: data[o + 14],
      iruRoll: data[o + 15], iruPitch: data[o + 16],
      iruHdgTrue: data[o + 17], iruHdgMag: data[o + 18],
      iruGs: data[o + 19], iruVs: data[o + 20], iruTrkTrue: data[o + 21],
      posErr: data[o + 22],
      iruStatus: Math.round(data[o + 23]) as IruStatus,
      boz: Math.round(data[o + 24]) as BlackoutZone,
      posHSigma: data[o + 25],
      gb0: data[o + 26], gb1: data[o + 27], gb2: data[o + 28],
      adcPa: data[o + 29], adcBaroAlt: data[o + 30], adcVsi: data[o + 31],
      adcMach: data[o + 32], adcCas: data[o + 33], adcEas: data[o + 34],
      adcTas: data[o + 35], adcCasRate: data[o + 36],
      adcSat: data[o + 37], adcTat: data[o + 38], adcAoa: data[o + 39],
      adcQnh: data[o + 40],
      adcStatus: Math.round(data[o + 41]) as AdcStatus,
      adcValidFlags: Math.round(data[o + 42]),
      windSpd: data[o + 43], windDirTrue: data[o + 44],
      headwind: data[o + 45], crosswind: data[o + 46],
      faultMask: Math.round(data[o + 47]),
      routeProgress: data[o + 48],
      lapsCompleted: data[o + 49],
    });
  }
  return list;
}
