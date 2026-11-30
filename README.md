# OpenADIRU

**OpenADIRU** is a zero-dependency **ISO C23** library replicating the core algorithms of a modern airliner **ADIRU (Air Data Inertial Reference Unit)**, cleanly separated into hardware-agnostic modules that can integrate with real avionics sensors (RLG/FOG/MEMS IMU, GNSS, pitot-static/TAT probes) or flight simulators.

---

## Features & Progress

### Air Data Reference (`adc.h`)
- [x] ISA Pressure & QNH Barometric Altitude (continuous across the 11 km tropopause)
- [x] Local Speed of Sound & Static Air Temperature (configurable TAT probe recovery factor)
- [x] Subsonic & Supersonic Mach Number (Rayleigh pitot-tube solver)
- [x] Calibrated Airspeed (CAS), Equivalent Airspeed (EAS), True Airspeed (TAS)
- [x] Stateful ADR context (`ADC_Context`): asynchronous multi-rate probe updates, variable-`dt` LPF, barometric VSI (immune to QNH knob changes), CAS trend rate, pitot blockage & staleness fault detection

### Inertial Reference Unit (`iru.h`)
- [x] Strapdown INS mechanization on WGS-84 (Earth rotation rate, transport rate, Coriolis, Somigliana normal gravity)
- [x] Scalar-first Hamilton quaternion attitude kinematics (FRD body → NED navigation)
- [x] Full **15-state Error-State Kalman Filter (ESKF)** (`δp, δv, δψ, δb_a, δb_g`) with Schuler coupling, Joseph-form sequential updates, and innovation gating
- [x] Generic push API supporting both instantaneous rate (`RATE`) and pre-integrated delta (`DELTA`) IMUs, flexible GNSS `valid_flags` (position / altitude / 3D NED velocity / GS + track), optional magnetic heading & barometric vertical damping, and automatic `DEAD_RECKONING` fallback
- [x] Built-in sensor noise presets (`iru_config_default_rlg`, `iru_config_default_mems`) and multi-instance support (ADIRU 1/2/3 redundancy)

### World Magnetic Model (`wmm.h`)
- [x] Degree-12 spherical harmonic **NOAA WMM-2025** (2025.0–2030.0) with altitude & secular variation support
- [x] Official NOAA Blackout Zone classification (`NORMAL` / `CAUTION` / `UNRELIABLE`)
- [x] Runtime NOAA `WMM.COF` file & string loader for future epochs (WMM-2030+)

### Auxiliary Navigation Utilities
- [x] Wind Triangle solver (`wind.h`): wind speed, meteorological true/magnetic direction, headwind & crosswind components combining `ADC` + `IRU`
- [x] WGS-84 Earth geometry & quaternion/DCM/Euler math (`geo.h`)
- [x] Vincenty ellipsoid direct & inverse geodesic solver (`vincenty.h`)
- [x] Aviation unit conversions (`converter.h`)

### Future Roadmap
- [ ] Static gyrocompassing alignment (`iru_align_feed_imu`)
- [ ] Triple-modular redundancy (TMR) ADIRU 1/2/3 voting layer
- [ ] Polar wander-azimuth / grid heading mode

---

## Project Structure

```text
OpenADIRU/
├── CMakeLists.txt           # C23 static/shared build, install rules & CTest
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
│   ├── iru/                 # iru.c, iru_mech.c, iru_eskf.c, iru_internal.h
│   ├── wmm/                 # wmm.c, wmm2025_data.h
│   ├── geo.c, wind.c, vincenty.c, converter.c
├── examples/demo.c          # End-to-end ADR + IRU + Wind demo
└── tests/                   # Per-module CTest suites (test_adc, test_iru, test_wmm, test_wind, test_vincenty)
```

---

## Build & Test (CMake + VS Code)

Requires **CMake ≥ 3.25**, **Ninja**, and a **C23 compiler** (Clang ≥ 18, GCC ≥ 14, or MSVC `/std:clatest`).

```bash
# Configure, build, and test with Clang (full native ISO C23)
cmake --preset clang-debug
cmake --build --preset clang-debug
ctest --preset clang-debug --output-on-failure

# Or build with default compiler (e.g. MSVC on Windows)
cmake --preset ninja-debug
cmake --build --preset debug
ctest --preset debug --output-on-failure

# Build as a shared library (.dll / .so)
cmake -S . -B build/shared -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENADIRU_BUILD_SHARED=ON
cmake --build build/shared
ctest --test-dir build/shared --output-on-failure
```

In **VS Code**, install the **CMake Tools** extension and open the repository root; presets from `CMakePresets.json` are detected automatically (with `compile_commands.json` exported for `clangd`).

---

## Quick Usage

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

/* 2. Feed IMU & GNSS into 15-state ESKF IRU */
IRU_Context iru = {};
IRU_InitState init = {.lat_deg = 40.0, .lon_deg = 116.0, .alt_m = adc_out.pressure_altitude_m};
(void)iru_init(&iru, nullptr, &init);
// iru_feed_imu(&iru, &imu_sample);
// iru_feed_gnss(&iru, &gnss_sample);
IRU_Output iru_out = {};
(void)iru_get_output(&iru, &iru_out);

/* 3. Solve wind triangle from IRU + ADR outputs */
Wind_Result wind = {};
(void)wind_compute_from_adiru(&iru_out, &adc_out, &wind);
```

See [examples/demo.c](examples/demo.c) for a complete runnable example.

---

## License

Licensed under the **GPLv3**. See [LICENSE](LICENSE) for details.
