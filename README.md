<div align="center">

# OpenADIRU

**Zero-Dependency ISO C23 Air Data Inertial Reference Unit (ADIRU) & 3D WebAssembly Visualizer**

[![ISO C23](https://img.shields.io/badge/Standard-ISO%20C23-00599C?style=flat-square&logo=c&logoColor=white)](https://en.cppreference.com/w/c/23)
[![WebAssembly](https://img.shields.io/badge/WASM-Zero--Emscripten-654FF0?style=flat-square&logo=webassembly&logoColor=white)](visualizer/)
[![Three.js + TypeScript](https://img.shields.io/badge/Visualizer-Three.js%20%2B%20TS-3178C6?style=flat-square&logo=typescript&logoColor=white)](visualizer/)
[![NOAA WMM-2025](https://img.shields.io/badge/Geomagnetic-NOAA%20WMM--2025-0EA5E9?style=flat-square)](include/openadiru/wmm.h)
[![CMake](https://img.shields.io/badge/Build-CMake%20%7C%20Ninja-064F8C?style=flat-square&logo=cmake&logoColor=white)](CMakeLists.txt)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-10B981?style=flat-square)](LICENSE)

[![Live 3D Demo](https://img.shields.io/badge/Live%20Demo-3D%20Globe%20%26%20737%20MAX%20PFD-F43F5E?style=for-the-badge&logo=githubpages&logoColor=white)](https://kingsznhone.github.io/OpenADIRU/)

**English** · [简体中文](README.zh-CN.md)

</div>

---

**OpenADIRU** is a zero-dependency **ISO C23** library replicating the core physics and estimation algorithms of a modern airliner **ADIRU (Air Data Inertial Reference Unit)**, accompanied by a **WebAssembly + Three.js 3D Globe & Boeing 737 MAX-style PFD Visualizer** running the real C23 library directly in the browser.

Designed as clean, hardware-agnostic C23 modules, OpenADIRU integrates seamlessly with real avionics sensors (RLG/FOG/MEMS IMU, GNSS, flux-valve magnetometer, pitot-static/TAT/AOA probes) or flight simulators.

---

## Interactive 3D Globe Visualizer (C23 WebAssembly)

> Launch the static site directly on GitHub Pages: **[https://kingsznhone.github.io/OpenADIRU/](https://kingsznhone.github.io/OpenADIRU/)**

The `visualizer/` app compiles the actual C23 OpenADIRU library and a 50 Hz multi-aircraft physics simulator to a standalone ~66 KB `.wasm` module using bare `clang --target=wasm32 -std=c23` (zero Emscripten required):

- **5 Flight Envelopes & Bespoke 3D Silhouettes**:
  - **C172** (Local airfield training, ~4,000 ft, 113 kt, MEMS IMU)
  - **King Air 350** (Cross-country turboprop & Arctic BOZ patrol, FL200–250, ~300 kt)
  - **B737-800** (Domestic trunk climb/descent & regional holding, FL280–350, M0.72–0.78)
  - **B777-300ER** (Intercontinental & polar Great Circle routes, FL380–390, M0.84–0.85)
  - **SR-71 Blackbird** (Stratospheric supersonic global cruise, **FL800 / 24.4 km, Mach 3.2, TAT ~370 °C**)
- **Boeing 737 MAX-Style PFD**: Full-bleed sky/ground horizon, translucent scrolling CAS/Altitude tapes, authentic **20 ft rolling altitude drum** + metric altitude box (`M`), nonlinear trapezoidal VSI with hysteresis, green Flight Path Vector (FPV "bird"), rotating smoky-gray compass dome with dashed TRK line, and rotating relative wind arrow.
- **Core Output vs. Simulator Oracle Separation**: Strictly separates pure `libopenadiru` algorithm outputs (`IRU / ADR / Wind Triangle`) from external simulator ground truth and verification errors (`Pos Error`, `IRU/Baro Alt Err`, `Roll/Pitch Att Err`, `True Wind`).
- **11 Real-World Fault & Environment Injections**: GPS Outage, 500 m Step Spoof ($\chi^2$ gate test), Slow-Ramp GPS Spoof, GNSS Jamming/Multipath, Gyro Bias Runaway, RLG/MEMS Switch, Pitot Icing ($P_t < P_s$), Pitot+Drain Trapped (AF447 mode), Static Port Blockage (Aeroperú 603 mode), TAT Probe Failure (graceful ADR degradation), Stuck-High AOA Vane, and Severe 75 kt Crosswind Shear.
- **Bilingual UI & Metric Tooltips**: One-click `中文 / EN` toggle and accessible `interestfor` + `popover="hint"` explanations for every telemetry metric and fault mode.

---

## Core Library Features

### Air Data Reference ([`adc.h`](include/openadiru/adc.h))
- [x] Full multi-layer **USSA 1976 / ICAO Doc 7488** ISA atmosphere (`0–84.852 km`, exact C⁰ continuity across all layer boundaries, forward `get_isa_atmosphere()` & inverse `get_pressure_altitude()`)
- [x] Local Speed of Sound & Static Air Temperature (configurable TAT probe recovery factor, supersonic ceiling up to `850 K`)
- [x] Subsonic Saint-Venant & bracketed Newton-Raphson **Rayleigh Normal-Shock Pitot Solver** (exact analytical derivative, verified Mach `1–10` & FL800)
- [x] Calibrated Airspeed (CAS), Equivalent Airspeed (EAS), True Airspeed (TAS)
- [x] **Static Source Error Correction (SSEC)** via optional `ADC_SsecFn` callback & built-in 2D bilinear `Mach × AOA` lookup table (`adc_ssec_lut_eval`), with automatic graceful fallback on pitot fault
- [x] Stateful ADR context (`ADC_Context`): asynchronous multi-rate probe updates, variable-`dt` LPF, barometric VSI (immune to QNH knob changes), CAS trend rate, pitot blockage & probe staleness fault isolation

### Inertial Reference Unit ([`iru.h`](include/openadiru/iru.h))
- [x] **Singularity-free Wander-Azimuth** strapdown INS mechanization on WGS-84 (`q_we`, `q_bw`, `vel_w`, Earth rotation, ellipsoidal transport rate, Coriolis, Somigliana normal gravity) supporting direct North/South Pole overflight with `wander_angle_deg` and continuous `grid_heading_deg`
- [x] Strictly orthogonal $SO(3)$ Hamilton quaternion kinematics with **Savage two-sample coning, rotational, and sculling** compensation
- [x] Full **15-state Wander-Azimuth Error-State Kalman Filter (ESKF)** (`δp, δv, δψ, δb_a, δb_g`) with zero polar `tan(lat)` singularity, Schuler coupling, Joseph-form scalar/row updates, **IMU–GNSS lever-arm compensation** (`gnss_lever_arm_b` with attitude-coupled Jacobians), innovation gating, and **kinematically self-consistent Tier-1 re-acquisition** preserving converged IMU biases
- [x] **Two-stage static self-alignment** (`iru_align_init`, `iru_align_feed_imu`, `iru_align_feed_mag`, `iru_align_get_status`): analytic gravity leveling + Earth-rate gyrocompassing (RLG/FOG) or WMM magnetometer aiding (MEMS), latitude cross-check (`CHECK IRS POS`), tarmac motion restart & high-latitude guards, and ZUPT ESKF fine alignment
- [x] Generic push API supporting instantaneous rate (`RATE`) and pre-integrated delta (`DELTA`) IMUs, flexible GNSS `valid_flags` (position / altitude / 3D NED velocity / GS + track), flux-valve magnetic heading & barometric vertical damping, and automatic `DEAD_RECKONING` fallback
- [x] Built-in sensor noise presets (`iru_config_default_rlg`, `iru_config_default_mems`) and zero-global-state multi-instance support (upper-layer callers can instantiate independent ADIRU 1/2/3 channels for external voting/FDIR)

### World Magnetic Model ([`wmm.h`](include/openadiru/wmm.h))
- [x] Degree-12 spherical harmonic **NOAA WMM-2025** (2025.0–2030.0) with altitude & secular variation support
- [x] Official NOAA Blackout Zone classification (`NORMAL` / `CAUTION` / `UNRELIABLE`)
- [x] Runtime NOAA `WMM.COF` file & string loader for future epochs (WMM-2030+)

### Auxiliary Navigation Utilities
- [x] Wind Triangle solver ([`wind.h`](include/openadiru/wind.h)): wind speed, meteorological true/magnetic direction, headwind & crosswind components combining `ADC` + `IRU`
- [x] WGS-84 Earth geometry & quaternion/DCM/Euler math ([`geo.h`](include/openadiru/geo.h))
- [x] Vincenty ellipsoid direct & inverse geodesic solver ([`vincenty.h`](include/openadiru/vincenty.h))
- [x] Aviation unit conversions ([`converter.h`](include/openadiru/converter.h))

### Architecture Scope & Completed Milestones
- [x] Full USSA 1976 / ICAO Doc 7488 multi-layer ISA atmosphere & Static Source Error Correction (SSEC)
- [x] Polar wander-azimuth mechanization & continuous grid heading mode
- [x] Two-stage static gyrocompassing & ZUPT self-alignment (`iru_align_feed_imu`)
- **Single-Channel Core Boundary**: Like a real aircraft ADIRU, `libopenadiru` intentionally focuses on self-contained single-channel physics and estimation; multi-channel TMR voting and cross-bus FDIR belong to upper-layer flight control / display integrators instantiating multiple independent `ADC_Context` / `IRU_Context` channels.

---

## Project Structure

```text
OpenADIRU/
├── .github/workflows/
│   └── deploy-pages.yml     # Manual workflow_dispatch CI: CTest + C23 WASM + GitHub Pages
├── CMakeLists.txt           # ISO C23 static/shared build, install rules & CTest
├── CMakePresets.json        # Ready-to-use Ninja presets (Clang C23 & MSVC)
├── include/openadiru/
│   ├── openadiru.h          # Umbrella header
│   ├── export.h             # OPENADIRU_API visibility & C23 compatibility macros
│   ├── adc.h                # Air Data physics + stateful ADR module
│   ├── iru.h                # Strapdown INS + 15-state ESKF module
│   ├── wmm.h                # NOAA WMM-2025 spherical harmonic model
│   ├── wind.h               # Wind triangle helper (ADC + IRU)
│   ├── geo.h                # WGS-84 ellipsoid & quaternion math
│   ├── vincenty.h           # Geodesic direct/inverse solver
│   └── converter.h          # Aviation unit conversions
├── src/
│   ├── adc/                 # adc_math.c, adc.c
│   ├── iru/                 # iru.c, iru_mech.c, iru_eskf.c, iru_align.c, iru_internal.h
│   ├── wmm/                 # wmm.c, wmm2025_data.h
│   └── geo.c, wind.c, vincenty.c, converter.c
├── examples/demo.c          # End-to-end ADR + IRU + Wind CLI demo
├── tests/                   # Per-module CTest suites (5/5 passing)
└── visualizer/              # Vite + TypeScript + Three.js + Bare-Clang WASM 3D Visualizer
    ├── build_wasm.ps1       # Windows Clang wasm32 build script
    ├── build_wasm.sh        # Linux/macOS Clang wasm32 build script
    ├── wasm/                # sim_engine.c, wasm_shim.c, freestanding compat headers
    └── src/                 # Three.js globe, 737 MAX PFD, Web Worker, zh/en i18n, tooltips
```

---

## Build & Run

### 1. Native ISO C23 Library & Unit Tests (CMake)

Requires **CMake ≥ 3.25**, **Ninja**, and a **C23 compiler** (Clang ≥ 19, GCC ≥ 14, or MSVC `/std:clatest`).

```bash
# Configure, build, and test with Clang (full native ISO C23)
cmake --preset clang-debug
cmake --build --preset clang-debug
ctest --preset clang-debug --output-on-failure

# Or build & install as a shared library (.dll / .so) with CMake + pkg-config exports
cmake -S . -B build/shared -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENADIRU_BUILD_SHARED=ON
cmake --build build/shared
ctest --test-dir build/shared --output-on-failure
sudo cmake --install build/shared --prefix /usr/local
```

Downstream Linux/macOS consumers can then link via **CMake** (`openadiru::openadiru` automatically propagates `c_std_23`) or **`pkg-config`** (explicit `-std=c23` required for C, C++17+ for C++):

```bash
# pkg-config (relocatable openadiru.pc)
clang -std=c23 main.c $(pkg-config --cflags --libs openadiru) -o my_app
```

```cmake
# CMake find_package(OpenADIRU REQUIRED)
find_package(OpenADIRU REQUIRED)
target_link_libraries(my_app PRIVATE openadiru::openadiru)
```

### 2. 3D Globe Visualizer (WASM + Vite)

Requires **Node.js ≥ 20** and **Clang ≥ 18** with `wasm-ld` (`lld`).

```bash
cd visualizer
npm install

# Compile C23 OpenADIRU + simulator to public/openadiru_sim.wasm
bash ./build_wasm.sh          # Linux / macOS
# or: npm run build:wasm      # Windows PowerShell

# Start local dev server (http://127.0.0.1:5173)
npm run dev

# Typecheck + production static bundle
npm run build
```

To publish to GitHub Pages, enable **Settings → Pages → Source: GitHub Actions** and trigger **Actions → Deploy 3D Visualizer to GitHub Pages → Run workflow** manually.

---

## Quick C23 API Usage

```c
#include <openadiru/openadiru.h>

/* 1. Feed air-data probes into stateful ADR */
ADC_Context adc = {};
(void)adc_init(&adc, nullptr);
ADC_ProbeSample probe = {
    .timestamp_us = 10'000ULL,
    .valid_flags = ADC_HAS_STATIC_P | ADC_HAS_TOTAL_P | ADC_HAS_TAT,
    .static_pressure_pa = 30'000.0,
    .total_pressure_pa = 44'500.0,
    .tat_k = 245.15
};
(void)adc_feed_probe(&adc, &probe);
ADC_Output adc_out = {};
(void)adc_get_output(&adc, &adc_out);

/* 2. Feed IMU, GNSS & Magnetometer into 15-state ESKF IRU */
IRU_Context iru = {};
IRU_InitState init = {.lat_deg = 40.0, .lon_deg = 116.0, .alt_m = adc_out.pressure_altitude_m};
(void)iru_init(&iru, nullptr, &init);
// iru_feed_imu(&iru, &imu_sample);
// iru_feed_gnss(&iru, &gnss_sample);
// iru_feed_mag(&iru, &mag_sample);
IRU_Output iru_out = {};
(void)iru_get_output(&iru, &iru_out);

/* 3. Solve wind triangle from IRU + ADR outputs */
Wind_Result wind = {};
(void)wind_compute_from_adiru(&iru_out, &adc_out, &wind);
```

See [`examples/demo.c`](examples/demo.c) for a complete runnable example.

---

## References & Public Standards

All physical equations and estimation models in OpenADIRU are derived from open literature and public government standards:

- **Savage, P. G. (1998)** — *Strapdown Inertial Navigation Integration Algorithm Design* (Coning, Sculling & Wander-Azimuth mechanization)
- **Groves, P. D.** — *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*
- **Solà, J.** — *Quaternion kinematics for the error-state Kalman filter* (`arXiv:1711.02508`)
- **NASA RP-1046** — *Measurement of Aircraft Speed and Altitude* (Saint-Venant & Rayleigh supersonic pitot equations)
- **ICAO Doc 7488** — *Manual of the ICAO Standard Atmosphere*
- **NOAA / NCEI WMM-2025** — *World Magnetic Model 2025–2030 Technical Report & Coefficient Set*
- **NGA.STND.0036 (WGS-84)** & **Vincenty, T. (1975)** — *Direct and Inverse Solutions of Geodesics on the Ellipsoid*

---

## License

Licensed under the **GNU General Public License v3.0 (GPLv3)**. See [LICENSE](LICENSE) for details.

## Star History

[![Star History Chart](https://api.star-history.com/chart?repos=kingsznhone/OpenADIRU&type=date&legend=top-left)](https://www.star-history.com/?repos=kingsznhone%2FOpenADIRU&type=date&legend=top-left)
