import { AdcStatus, AircraftType, BlackoutZone, IruStatus, RouteType } from '../types/telemetry';

export type Lang = 'zh' | 'en';

const STORAGE_KEY = 'openadiru-lang';

function detectInitialLang(): Lang {
  try {
    const saved = window.localStorage.getItem(STORAGE_KEY);
    if (saved === 'zh' || saved === 'en') return saved;
  } catch {
    // Ignore storage access errors in restricted contexts
  }
  return navigator.language.toLowerCase().startsWith('zh') ? 'zh' : 'en';
}

let currentLang: Lang = detectInitialLang();

export function getLang(): Lang {
  return currentLang;
}

export function setLang(lang: Lang): void {
  currentLang = lang;
  document.documentElement.lang = lang === 'zh' ? 'zh-CN' : 'en';
  try {
    window.localStorage.setItem(STORAGE_KEY, lang);
  } catch {
    // Ignore storage access errors
  }
}

export const UI_STRINGS = {
  zh: {
    pageTitle: 'OpenADIRU 3D 航电可视化器 (ISO C23 WebAssembly + TypeScript)',
    brandTitle: 'OpenADIRU 3D 可视化器',
    wasmLoading: 'WASM 加载中...',
    wasmLive: 'C23 WASM 运行中',
    wasmError: 'WASM 加载失败',
    pause: '暂停',
    paused: '已暂停',
    speed: '倍速',
    reset: '重置',
    langToggle: 'EN',
    langToggleAria: '切换为英文界面',
    activeFleet: '在飞编队',
    routeAuto: '航线: 自动匹配机型',
    spawnGc: '大圆航线',
    spawnFig8: '8字机动',
    spawnClimb: '爬升下降',
    spawnOrbit: '盘旋待命',
    spawnC172: 'C172 训练',
    spawnKingAir: 'KingAir',
    spawnB737: 'B737 国内',
    spawnB777: 'B777 洲际',
    spawnSr71: 'SR-71 环球',
    legendGc: '大圆',
    legendFig8: '8字',
    legendClimb: '爬升/下降',
    legendOrbit: '盘旋',
    legendBoz: '极区磁盲区',
    followAircraft: '跟随选中飞机',
    cardIru: 'IRU · 15状态 ESKF + WMM-2025',
    cardAdr: 'ADR · 有状态大气数据计算机',
    cardWind: '风三角形解算 (IRU + ADR)',
    cardFaults: '故障注入与环境激励控制',
    zoneCore: 'OpenADIRU 算法核心输出 (libopenadiru)',
    zoneSim: '仿真真值与外部误差评估 (SIM ORACLE)',
    windValid: '有效',
    windLost: '缺少TAS',
    fgIru: 'IRU / GNSS 惯导与卫星故障',
    fgAdr: 'ADR / 大气探头与风切变',
    trueWindPrefix: '真风',
    fault: '故障',
    // Metric labels
    kIruLat: 'IRU 纬度',
    kIruLon: 'IRU 经度',
    kIruAlt: 'IRU 高度',
    kTrueLat: '真值纬度',
    kTrueLon: '真值经度',
    kPosErr: '水平定位误差',
    kAltErr: '高度误差 (IRU/气压)',
    kAttErr: '姿态误差 (横滚/俯仰)',
    kTrueWind: '仿真真风',
    kEskfSigma: 'ESKF 1σ',
    kAtt: '横滚 / 俯仰',
    kHdg: '真航向 / 磁航向',
    kGs: '地速',
    kBoz: 'WMM 磁盲区',
    kGbias: '估计陀螺零偏 (rad/s)',
    kPa: '气压高度',
    kBaro: '修正海压高度',
    kVsi: '气压垂直速度',
    kMach: '马赫数 / 迎角',
    kSpd: 'CAS / TAS',
    kTemp: 'SAT / TAT',
    kWind: '解算风向风速',
    kHw: '顶风分量',
    kXw: '侧风 (右为正)',
    // Fault buttons
    btnGpsOut: 'GPS 失锁',
    btnGpsSpoof: '500m 阶跃欺骗',
    btnGpsRamp: '慢速拉偏欺骗',
    btnGnssJam: 'GNSS 强干扰',
    btnGyroRun: '陀螺突发漂移',
    btnPitotIce: '皮托管结冰',
    btnPitotTrap: '皮托管全堵',
    btnStaticBlk: '静压孔堵塞',
    btnTatFlt: '总温探头故障',
    btnAoaJam: '迎角叶片卡死',
    btnWindShear: '突发强风切变',
    btnImuPrefix: 'IMU 级',
    qnhLabel: 'QNH',
    qnhStd: '标准压',
  },
  en: {
    pageTitle: 'OpenADIRU 3D Globe Visualizer (ISO C23 WebAssembly + TypeScript)',
    brandTitle: 'OpenADIRU 3D Visualizer',
    wasmLoading: 'WASM LOADING...',
    wasmLive: 'C23 WASM LIVE',
    wasmError: 'WASM ERROR',
    pause: 'Pause',
    paused: 'PAUSED',
    speed: 'Speed',
    reset: 'Reset',
    langToggle: '中文',
    langToggleAria: 'Switch interface to Chinese',
    activeFleet: 'Active Fleet',
    routeAuto: 'Route: Auto by Class',
    spawnGc: 'Great Circle',
    spawnFig8: 'Figure-8',
    spawnClimb: 'Climb / Desc',
    spawnOrbit: 'Orbit Hold',
    spawnC172: 'C172 Local',
    spawnKingAir: 'King Air',
    spawnB737: 'B737 Dom.',
    spawnB777: 'B777 Intl.',
    spawnSr71: 'SR-71 M3.2',
    legendGc: 'Great Circle',
    legendFig8: 'Figure-8',
    legendClimb: 'Climb/Desc',
    legendOrbit: 'Orbit',
    legendBoz: 'Polar BOZ',
    followAircraft: 'Follow Selected',
    cardIru: 'IRU · 15-State ESKF + WMM-2025',
    cardAdr: 'ADR · Stateful Air Data',
    cardWind: 'Wind Triangle (IRU + ADR)',
    cardFaults: 'Fault Injection & Environment Controls',
    zoneCore: 'OpenADIRU Core Outputs (libopenadiru)',
    zoneSim: 'Simulator Ground Truth & Verification (Oracle)',
    windValid: 'VALID',
    windLost: 'NO TAS',
    fgIru: 'IRU / GNSS Faults',
    fgAdr: 'ADR / Air Data & Wind Shear',
    trueWindPrefix: 'True',
    fault: 'FAULT',
    // Metric labels
    kIruLat: 'IRU Lat',
    kIruLon: 'IRU Lon',
    kIruAlt: 'IRU Alt',
    kTrueLat: 'True Lat',
    kTrueLon: 'True Lon',
    kPosErr: 'Pos Error',
    kAltErr: 'Alt Err (IRU/Baro)',
    kAttErr: 'Att Err (R/P)',
    kTrueWind: 'True Wind',
    kEskfSigma: 'ESKF 1σ',
    kAtt: 'Roll / Pitch',
    kHdg: 'HDG T / M',
    kGs: 'Ground Spd',
    kBoz: 'WMM BOZ',
    kGbias: 'Est Gyro Bias (rad/s)',
    kPa: 'Press Alt',
    kBaro: 'Baro Alt',
    kVsi: 'Baro VSI',
    kMach: 'Mach / AOA',
    kSpd: 'CAS / TAS',
    kTemp: 'SAT / TAT',
    kWind: 'Solved Wind',
    kHw: 'Headwind',
    kXw: 'Crosswind (R+)',
    // Fault buttons
    btnGpsOut: 'GPS Outage',
    btnGpsSpoof: '500m Step Spoof',
    btnGpsRamp: 'Slow-Ramp Spoof',
    btnGnssJam: 'GNSS Jamming',
    btnGyroRun: 'Gyro Runaway',
    btnPitotIce: 'Pitot Icing',
    btnPitotTrap: 'Pitot Trapped',
    btnStaticBlk: 'Static Blockage',
    btnTatFlt: 'TAT Probe Fault',
    btnAoaJam: 'AOA Vane Jam',
    btnWindShear: 'Wind Shear',
    btnImuPrefix: 'IMU',
    qnhLabel: 'QNH',
    qnhStd: 'STD',
  },
} as const;

export type UiStringKey = keyof typeof UI_STRINGS.zh;

export function t(key: UiStringKey): string {
  return UI_STRINGS[currentLang][key];
}

export function routeLabel(routeType: RouteType): string {
  const map: Record<Lang, readonly string[]> = {
    zh: ['大圆 · GREAT CIRCLE', '8字 · FIGURE-8', '升降 · CLIMB / DESC', '盘旋 · ORBIT'],
    en: ['GREAT CIRCLE', 'FIGURE-8', 'CLIMB / DESC', 'ORBIT'],
  };
  return map[currentLang][routeType] ?? map[currentLang][0];
}

export function aircraftClassLabel(acType: AircraftType): string {
  const map: Record<Lang, readonly string[]> = {
    zh: [
      'C172 本场训练机',
      'King Air 350 跨区涡桨',
      'B737-800 国内干线',
      'B777-300ER 洲际宽体',
      'SR-71 黑鸟高空高速',
    ],
    en: [
      'C172 Local Trainer',
      'King Air 350 XC',
      'B737-800 Domestic',
      'B777-300ER Intercont.',
      'SR-71 Blackbird M3.2',
    ],
  };
  return map[currentLang][acType] ?? map[currentLang][AircraftType.B737];
}

export function iruStatusLabel(status: IruStatus): string {
  const map: Record<Lang, readonly string[]> = {
    zh: ['未初始化', '惯导导航', '纯惯性推算', '故障'],
    en: ['UNINIT', 'NAV', 'DEAD RECKONING', 'FAULT'],
  };
  return map[currentLang][status] ?? 'UNK';
}

export function adcStatusLabel(status: AdcStatus): string {
  const map: Record<Lang, readonly string[]> = {
    zh: ['未初始化', '正常', '降级', '故障'],
    en: ['UNINIT', 'NORMAL', 'DEGRADED', 'FAULT'],
  };
  return map[currentLang][status] ?? 'UNK';
}

export function bozLabel(boz: BlackoutZone): string {
  const map: Record<Lang, readonly string[]> = {
    zh: ['正常', '警戒区', '不可靠'],
    en: ['NORMAL', 'CAUTION', 'UNRELIABLE'],
  };
  return map[currentLang][boz] ?? map[currentLang][0];
}

export interface TooltipEntry {
  readonly title: string;
  readonly body: string;
}

export const METRIC_TOOLTIPS: Record<string, Record<Lang, TooltipEntry>> = {
  'tip-iru-lat': {
    zh: {
      title: 'IRU 纬度 (惯性融合解算)',
      body: 'OpenADIRU 通过 IMU 惯性力学编排与 15 状态误差状态卡尔曼滤波（ESKF）融合 GNSS 后输出的当前估计纬度。',
    },
    en: {
      title: 'IRU Estimated Latitude',
      body: 'Geodetic latitude estimated by OpenADIRU by fusing IMU inertial mechanization with GNSS updates in the 15-state ESKF.',
    },
  },
  'tip-iru-lon': {
    zh: {
      title: 'IRU 经度 (惯性融合解算)',
      body: 'OpenADIRU 融合解算得到的 WGS-84 经度；在 GPS 失锁时仅靠 IMU 推算，会出现舒勒周期振荡与漂移。',
    },
    en: {
      title: 'IRU Estimated Longitude',
      body: 'WGS-84 longitude from the ESKF inertial solution. During GPS outage it coasts on pure IMU dead reckoning and drifts over time.',
    },
  },
  'tip-iru-alt': {
    zh: {
      title: 'IRU 椭球高度 (惯导解算)',
      body: 'OpenADIRU 惯性垂直通道融合 GNSS 高度后输出的几何高度（米），独立于大气静压传感器——静压孔堵塞时 IRU 高度仍保持准确。',
    },
    en: {
      title: 'IRU Geodetic Altitude',
      body: 'Inertial-GNSS fused geometric altitude (meters), independent of static pressure ports — stays accurate even during static port blockage.',
    },
  },
  'tip-alt-err': {
    zh: {
      title: '外部真值高度误差 (IRU / 气压)',
      body: '由外部仿真器计算：左侧为 |IRU 高度 − 仿真真值高度|，右侧为 |ADR 气压高度 − 仿真真值高度|。注入「静压孔堵塞」并在爬升/下降时，可直观看到右侧气压误差迅速飙升而左侧惯导高度保持正常。',
    },
    en: {
      title: 'Ground-Truth Altitude Error (IRU / Baro)',
      body: 'Computed by the simulator oracle: left is |IRU Alt − Truth|, right is |Baro Alt − Truth|. During Static Port Blockage in climb/descent, Baro error diverges while IRU remains true.',
    },
  },
  'tip-att-err': {
    zh: {
      title: '外部真值姿态误差 (横滚 / 俯仰)',
      body: '由外部仿真器计算：IRU 输出的横滚角/俯仰角与仿真真值姿态的偏差。注入「陀螺突发漂移」配合「GPS 失锁」时，可定量观察姿态发散速度。',
    },
    en: {
      title: 'Ground-Truth Attitude Error (Roll / Pitch)',
      body: 'Computed by the simulator oracle: |IRU Roll − Truth| / |IRU Pitch − Truth|. Watch attitude drift when combining Gyro Runaway with GPS Outage.',
    },
  },
  'tip-true-wind': {
    zh: {
      title: '仿真环境真风 (外部基准)',
      body: '模拟器大气风场模型施加在当前飞机位置的真实来风风向与风速，用于与上方 OpenADIRU 解算出的风三角形结果做外部对照。',
    },
    en: {
      title: 'Simulated Ground-Truth Wind (Oracle)',
      body: 'Actual ambient wind vector applied by the simulator at the aircraft location, for verifying the OpenADIRU wind triangle output above.',
    },
  },
  'tip-true-lat': {
    zh: {
      title: '真值纬度 (仿真基准)',
      body: '虚拟飞行器运动学模型产生的无误差地理真值纬度，仅用于对比评估 OpenADIRU 解算精度，不直接输入库中。',
    },
    en: {
      title: 'Truth Latitude (Sim Reference)',
      body: 'Ground-truth geodetic latitude from the kinematics generator, shown only to evaluate OpenADIRU accuracy.',
    },
  },
  'tip-true-lon': {
    zh: {
      title: '真值经度 (仿真基准)',
      body: '虚拟飞行器运动学模型产生的地理真值经度，用于与 IRU 估计经度对比计算定位误差。',
    },
    en: {
      title: 'Truth Longitude (Sim Reference)',
      body: 'Ground-truth geodetic longitude from the kinematics generator, compared against IRU output to measure navigation error.',
    },
  },
  'tip-pos-err': {
    zh: {
      title: '实时定位误差 (Vincenty 测地距离)',
      body: 'IRU 估计位置与飞行器真值位置之间的 WGS-84 椭球表面真实距离。正常 GNSS 辅助下通常小于 5 米；GPS 失锁或切换为 MEMS 级 IMU 时会显著增大。',
    },
    en: {
      title: 'Position Error (WGS-84 Geodesic)',
      body: 'Surface distance between the IRU estimate and ground truth. Typically < 5 m with GNSS aiding, growing rapidly during GPS outage or on MEMS-grade IMUs.',
    },
  },
  'tip-eskf-sigma': {
    zh: {
      title: 'ESKF 1σ（水平位置一倍标准差不确定度）',
      body: '由 15 状态误差状态卡尔曼滤波器（ESKF）协方差矩阵 P 的北/东向位置方差开方合成（√(P_NN + P_EE)）。它代表滤波器自身认为当前水平定位误差的 1σ 置信半径：GNSS 正常时收敛至数米；GPS 失锁进入纯惯性推算时持续发散，可直观反映导航可信度。',
    },
    en: {
      title: 'ESKF 1σ (Horizontal Position Uncertainty)',
      body: '1-sigma horizontal position standard deviation √(P_NN + P_EE) extracted from the 15-state Error-State Kalman Filter covariance matrix P. Reflects how confident the filter is: stays a few meters with GNSS and grows steadily during dead reckoning.',
    },
  },
  'tip-att': {
    zh: {
      title: '横滚角 / 俯仰角 (Roll / Pitch)',
      body: 'IRU 通过四元数姿态积分与加速度计重力观测解算出的机体姿态角（右倾为正，抬头为正）。',
    },
    en: {
      title: 'Roll / Pitch Attitude',
      body: 'Aircraft Euler roll (right wing down positive) and pitch (nose up positive) estimated via quaternion strapdown mechanization.',
    },
  },
  'tip-hdg': {
    zh: {
      title: '真航向 / 磁航向 (HDG True / Mag)',
      body: '左侧为相对地理真北的真航向；右侧由 OpenADIRU 内置 NOAA WMM-2025 地磁球谐模型实时计算磁偏角换算为磁航向。',
    },
    en: {
      title: 'True / Magnetic Heading',
      body: 'Left: heading relative to True North. Right: Magnetic Heading derived by subtracting real-time NOAA WMM-2025 magnetic declination.',
    },
  },
  'tip-gs': {
    zh: {
      title: '地速 (Ground Speed)',
      body: '飞机相对地球表面的水平速度（节，kt），由 IRU 北向与东向速度矢量合成，包含风速影响。',
    },
    en: {
      title: 'Ground Speed (GS)',
      body: 'Horizontal speed over the Earth surface in knots, computed from IRU North/East velocity components including wind.',
    },
  },
  'tip-boz': {
    zh: {
      title: 'WMM 磁盲区告警 (Blackout Zone)',
      body: 'NOAA WMM-2025 定义的高纬磁盲区状态：地磁水平分量 H < 6000 nT 进入警戒区（CAUTION），H < 2000 nT 磁罗盘不可靠（UNRELIABLE），极地航线必须切用真航向。',
    },
    en: {
      title: 'WMM Polar Blackout Zone (BOZ)',
      body: 'NOAA WMM-2025 magnetic reliability status: CAUTION when horizontal field H < 6000 nT, UNRELIABLE when H < 2000 nT near magnetic poles.',
    },
  },
  'tip-gbias': {
    zh: {
      title: '在线估计陀螺零偏 (Estimated Gyro Bias)',
      body: 'ESKF 实时在线辨识出的 X/Y/Z 三轴陀螺仪常值漂移（rad/s）。在 8 字或盘旋机动中可观测性增强，滤波器能更快锁定真实零偏并自动补偿。',
    },
    en: {
      title: 'Estimated Gyroscope Bias (X, Y, Z)',
      body: 'Online 3-axis gyro drift (rad/s) estimated by the ESKF. Dynamic turns (Figure-8 / Orbit) improve observability and speed up bias convergence.',
    },
  },
  'tip-pa': {
    zh: {
      title: '气压高度 (Pressure Altitude)',
      body: '以国际标准大气海平面气压 1013.25 hPa 为基准，由静压 Ps 按 ISA 气压高度公式解算的标准高度（高空飞行层 FL 使用）。',
    },
    en: {
      title: 'Pressure Altitude (PA)',
      body: 'Altitude computed from static pressure Ps referenced to standard ISA sea-level pressure (1013.25 hPa / 29.92 inHg), used for Flight Levels.',
    },
  },
  'tip-baro': {
    zh: {
      title: '修正海压高度 (Baro-Corrected Altitude)',
      body: '根据当前拨定的修正海平面气压 QNH 补偿后的气压高度。拖动下方 QNH 滑块可实时观察修正高度变化。',
    },
    en: {
      title: 'Baro-Corrected Altitude',
      body: 'Altitude referenced to local QNH altimeter setting. Adjust the QNH slider below to see live barometric altitude shifts.',
    },
  },
  'tip-vsi': {
    zh: {
      title: '气压垂直速度 (Baro VSI)',
      body: '有状态 ADR 模块对气压高度做自适应低通微分滤波得到的爬升/下降率（ft/min，英尺每分钟）。',
    },
    en: {
      title: 'Barometric Vertical Speed (VSI)',
      body: 'Climb/descent rate in feet per minute (fpm) filtered from pressure altitude rate inside the stateful ADR computer.',
    },
  },
  'tip-mach': {
    zh: {
      title: '马赫数 / 迎角 (Mach / AOA)',
      body: '马赫数由动压与静压比（qc/Ps）经可压缩圣维南公式求得；迎角为机翼弦线与相对气流的夹角。皮托管结冰时动压失效，马赫数标故障。',
    },
    en: {
      title: 'Mach Number & Angle of Attack',
      body: 'Mach is solved from impact-to-static pressure ratio (qc/Ps) via compressible flow equations; AOA is airflow incidence. Marked FAULT on pitot icing.',
    },
  },
  'tip-spd': {
    zh: {
      title: '校准空速 / 真空速 (CAS / TAS)',
      body: 'CAS 为海平面标准密度下的等效动压空速（决定气动失速与结构限制）；TAS 为考虑高空低密度与温度后的真实相对空气速度。',
    },
    en: {
      title: 'Calibrated / True Airspeed (CAS / TAS)',
      body: 'CAS reflects dynamic pressure (aerodynamic limits); TAS corrects for altitude air density and temperature to give actual speed through the airmass.',
    },
  },
  'tip-temp': {
    zh: {
      title: '静温 / 总温 (SAT / TAT)',
      body: 'TAT 为探头测得的含气动压缩增温的总温；SAT 为 ADR 按马赫数与恢复系数反推出的外界真实大气静温（℃）。',
    },
    en: {
      title: 'Static / Total Air Temperature (SAT / TAT)',
      body: 'TAT includes ram-air compression heating on the probe; SAT is the true ambient outside air temperature recovered using Mach and recovery factor.',
    },
  },
  'tip-wind': {
    zh: {
      title: '解算风向风速 (Solved Wind)',
      body: '由 IRU 地速矢量减去 ADR 真空速矢量解算出的高空风速（节）与气象来风真方向（°T）。可与右上角仿真真风对比。',
    },
    en: {
      title: 'Solved Wind Speed & Direction',
      body: 'Aloft wind vector computed by subtracting the ADR true airspeed vector from the IRU ground velocity vector (knots @ meteorological FROM °True).',
    },
  },
  'tip-hw': {
    zh: {
      title: '顶风分量 (Headwind)',
      body: '沿航向投影的风速分量：正值为顶风（减速），负值为顺风（增速）。',
    },
    en: {
      title: 'Headwind Component',
      body: 'Wind component along aircraft heading: positive is headwind (reduces ground speed), negative is tailwind.',
    },
  },
  'tip-xw': {
    zh: {
      title: '侧风分量 (Crosswind)',
      body: '垂直于飞机纵轴的风速分量：正值表示右侧来风（将飞机推向左侧）。',
    },
    en: {
      title: 'Crosswind Component (Right Positive)',
      body: 'Wind component perpendicular to the fuselage: positive means wind blowing from the right.',
    },
  },
  'tip-gps-out': {
    zh: {
      title: '注入 GPS 失锁故障',
      body: '切断当前选中飞机的 GNSS 观测更新，迫使 IRU 退化为纯惯性推算（DEAD RECKONING），可观察 ESKF 1σ 膨胀与误差漂移。',
    },
    en: {
      title: 'Inject GPS Outage',
      body: 'Cuts GNSS updates for the selected aircraft, forcing pure IMU dead reckoning so you can observe ESKF 1σ growth and inertial drift.',
    },
  },
  'tip-gps-spoof': {
    zh: {
      title: '注入 GPS 500m 位置欺骗',
      body: '在 GNSS 位置观测量中叠加 500m 阶跃跳变，用于测试 ESKF 的马氏距离（χ²）新息门控如何自动拒收异常 GPS 欺骗点。',
    },
    en: {
      title: 'Inject 500m GPS Spoofing',
      body: 'Adds a 500 m position jump to GNSS measurements to test the ESKF chi-squared innovation gate rejecting spoofed fixes.',
    },
  },
  'tip-pitot-ice': {
    zh: {
      title: '注入皮托管结冰故障 (Pt < Ps)',
      body: '模拟空速管进气口结冰堵塞而排水孔畅通，总压 Pt 跌破静压 Ps；ADR 监控立即检测异常并将空速/马赫数标为故障（PFD 弹出琥珀色 SPD 旗）。',
    },
    en: {
      title: 'Inject Pitot Tube Icing (Pt < Ps)',
      body: 'Simulates a blocked ram inlet with open drain hole causing Pt < Ps; ADR monitors detect the fault and raise the amber SPD flag on the PFD.',
    },
  },
  'tip-pitot-trap': {
    zh: {
      title: '注入皮托管+排水孔全堵 (高度计化空速表)',
      body: '还原法航 AF447 / 伯根航空经典机理：总压 Pt 冻结在触发瞬间。在爬升/下降航线上，静压 Ps 变化而 Pt 不变，导致空速表像高度表一样爬升虚高（冲进超速红带）而单通道阈值不会报错。',
    },
    en: {
      title: 'Inject Pitot + Drain Fully Trapped (AF447 Mode)',
      body: 'Freezes total pressure Pt while Ps keeps changing. In climbs, CAS falsely rises like an altimeter toward Vmo without triggering a simple Pt < Ps threshold.',
    },
  },
  'tip-static-blk': {
    zh: {
      title: '注入静压孔堵塞 (秘鲁 603 经典故障)',
      body: '冻结静压 Ps 在当前高度。爬升/下降时气压高度与 VSI 卡死，但真实总压 Pt 仍在变化，导致空速表反向失真（爬升虚低、下降虚高），同时下方「外部高度误差」会飙升。',
    },
    en: {
      title: 'Inject Static Port Blockage',
      body: 'Freezes static pressure Ps. Baro altitude and VSI freeze while changing Pt makes CAS read backwards (low in climb, high in descent), diverging from Truth Altitude.',
    },
  },
  'tip-tat-flt': {
    zh: {
      title: '注入总温探头失联故障',
      body: '停止向 ADR 喂送总温 TAT 样本，触发超时降级（DEGRADED）。可直观验证模块化故障隔离：CAS、马赫数与高度全部保持有效，但 SAT/TAT、TAS 及依赖 TAS 的风三角形自动置无效。',
    },
    en: {
      title: 'Inject TAT Probe Failure (Timeout)',
      body: 'Stops TAT updates to trigger ADR DEGRADED timeout. Demonstrates clean fault isolation: CAS, Mach, and Altitude remain valid while SAT/TAT, TAS, and Wind Triangle invalidate.',
    },
  },
  'tip-aoa-jam': {
    zh: {
      title: '注入迎角叶片卡死 (+21.5° 偏置)',
      body: '将迎角传感器输出锁定在 +21.5° 虚假高迎角（737 MAX / QF72 经典单通道 AOA 失效场景），PFD 左下角 AOA 读数立即变红警示。',
    },
    en: {
      title: 'Inject Stuck-High AOA Vane (+21.5°)',
      body: 'Locks AOA sensor output at a false +21.5° high incidence (classic single-channel vane jam); PFD AOA readout turns red immediately.',
    },
  },
  'tip-gps-ramp': {
    zh: {
      title: '注入慢速拉偏 GPS 欺骗 (4 m/s 渐进偏移)',
      body: '不同于 500m 阶跃跳变会被 χ² 门控拒收，慢速欺骗以 4 m/s 持续悄悄拉偏 GPS 坐标与速度——可观察到 ESKF 1σ 依然很小，但下方外部「水平定位误差」与地球仪红线持续拉长。',
    },
    en: {
      title: 'Inject Slow-Ramp GPS Spoofing (4 m/s)',
      body: 'Gradually pulls GNSS position & velocity at 4 m/s to slip beneath the chi-squared gate: ESKF 1σ stays confident while external Truth Pos Error steadily grows.',
    },
  },
  'tip-gyro-run': {
    zh: {
      title: '注入陀螺仪突发零偏漂移',
      body: '给横滚轴 (+0.46°/s) 与偏航轴 (-0.29°/s) 突然叠加异常陀螺漂移。有 GPS 时可观察「估计陀螺零偏」迅速收敛并拉正姿态；若同时开启「GPS 失锁」，PFD 天地线会明显倾斜翻滚。',
    },
    en: {
      title: 'Inject Sudden Gyro Bias Runaway',
      body: 'Injects +0.46°/s roll and -0.29°/s yaw bias. With GNSS active, Est Gyro Bias adapts to compensate; combine with GPS Outage to watch the PFD horizon visibly roll off.',
    },
  },
  'tip-gnss-jam': {
    zh: {
      title: '注入 GNSS 强干扰与多径高噪声',
      body: '将卫星定位噪声与申报精度放大至 55m/70m 并注入 45% 随机丢包。可观察 ESKF 如何依据观测协方差 R 自动降权卫星、依靠 IMU 惯性平滑掉剧烈跳动。',
    },
    en: {
      title: 'Inject GNSS Jamming & High-Noise Multipath',
      body: 'Inflates GNSS noise & h_acc to 55 m with 45% packet loss. Shows how ESKF dynamically down-weights noisy GNSS fixes and relies on IMU smoothing.',
    },
  },
  'tip-wind-shear': {
    zh: {
      title: '施加突发强风切变 (75 kt 强侧风 + 阵风)',
      body: '在大气环境中注入 75 kt 强侧风与周期性顺逆风阵风切变。737 MAX PFD 上的绿色 FPV「小鸟」、洋红 10s 速度趋势箭头与左下角白色风矢量箭头将产生剧烈实时响应。',
    },
    en: {
      title: 'Apply Severe Wind Shear (75 kt Crosswind + Gusts)',
      body: 'Injects a 75 kt crosswind and oscillating longitudinal shear. Watch the green 737 MAX FPV bird swing off-center, magenta CAS trend surge, and wind arrow rotate.',
    },
  },
  'tip-imu-grade': {
    zh: {
      title: '切换 IMU 器件等级 (RLG / MEMS)',
      body: '在航空级环形激光陀螺（RLG，极低零偏漂移）与消费级 MEMS 惯性单元之间切换，对比 GPS 失锁后纯惯性推算的漂移速度差异。',
    },
    en: {
      title: 'Toggle IMU Grade (RLG / MEMS)',
      body: 'Switches between aviation-grade Ring Laser Gyro (RLG) and noisy MEMS IMU parameters to compare dead-reckoning drift rates.',
    },
  },
  'tip-qnh': {
    zh: {
      title: '修正海平面气压 (QNH)',
      body: '机场管制发布的当地修正海压（hPa），用于把静压传感器读数换算为相对海平面的修正气压高度（Baro Alt）。点击 STD 恢复 1013.25 hPa 标准气压。',
    },
    en: {
      title: 'QNH Altimeter Setting (hPa)',
      body: 'Local sea-level pressure reference used to compute Baro-Corrected Altitude. Click STD to reset to standard ISA 1013.25 hPa.',
    },
  },
};

export function getTooltip(id: string): TooltipEntry | undefined {
  return METRIC_TOOLTIPS[id]?.[currentLang];
}
