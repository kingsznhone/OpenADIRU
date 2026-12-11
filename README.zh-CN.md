<div align="center">

# OpenADIRU

**零依赖 ISO C23 大气数据惯性基准单元（ADIRU）核心库 & 3D WebAssembly 航电可视化器**

[![ISO C23](https://img.shields.io/badge/Standard-ISO%20C23-00599C?style=flat-square&logo=c&logoColor=white)](https://en.cppreference.com/w/c/23)
[![WebAssembly](https://img.shields.io/badge/WASM-Zero--Emscripten-654FF0?style=flat-square&logo=webassembly&logoColor=white)](visualizer/)
[![Three.js + TypeScript](https://img.shields.io/badge/Visualizer-Three.js%20%2B%20TS-3178C6?style=flat-square&logo=typescript&logoColor=white)](visualizer/)
[![NOAA WMM-2025](https://img.shields.io/badge/Geomagnetic-NOAA%20WMM--2025-0EA5E9?style=flat-square)](include/openadiru/wmm.h)
[![CMake](https://img.shields.io/badge/Build-CMake%20%7C%20Ninja-064F8C?style=flat-square&logo=cmake&logoColor=white)](CMakeLists.txt)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-10B981?style=flat-square)](LICENSE)

[![Live 3D Demo](https://img.shields.io/badge/在线体验-3D%20地球仪%20%26%20737%20MAX%20PFD-F43F5E?style=for-the-badge&logo=githubpages&logoColor=white)](https://kingsznhone.github.io/OpenADIRU/)

[English](README.md) · **简体中文**

</div>

---

**OpenADIRU** 是一个零外部依赖的 **ISO C23** 航电算法库，完整复现现代民航客机 **ADIRU（大气数据惯性基准单元）** 的核心物理与状态估计链路，并配套基于 **WebAssembly + Three.js 的 3D 全球航电可视化器与波音 737 MAX 风格 PFD 仪表**，在浏览器中直接运行原生 C23 算法库。

各模块均按硬件无关方式解耦，既可接入真实传感器（RLG/FOG/MEMS IMU、GNSS、磁通门、静压/总压/总温/迎角探头），也可直接集成至飞行模拟器。

---

## 3D 全球航电可视化器（C23 WebAssembly）

> 在线静态演示页面（GitHub Pages）：**[https://kingsznhone.github.io/OpenADIRU/](https://kingsznhone.github.io/OpenADIRU/)**

`visualizer/` 直接使用 `clang --target=wasm32 -std=c23` 将真实的 OpenADIRU C23 核心库与 50 Hz 多机仿真引擎编译为约 66 KB 的独立 `.wasm` 模块（无需 Emscripten）：

- **5 类覆盖全飞行包线的机型与专属 3D 剪影**：
  - **C172**：本场低空训练（~4,000 ft，113 kt，MEMS IMU，8 字/盘旋起落航线）
  - **King Air 350**：跨区涡桨巡航与北极磁盲区巡逻（FL200–250，~300 kt）
  - **B737-800**：国内干线跨对流层顶爬升/下降与区域待命（FL280–350，M0.72–0.78）
  - **B777-300ER**：洲际与极地大圆航线（FL380–390，M0.84–0.85）
  - **SR-71 黑鸟**：平流层高空高速环球巡航（**FL800 / 24.4 km，Mach 3.2，气动总温 ~370 °C**）
- **波音 737 MAX 风格 PFD**：全宽贯通天地背景、半透明烟灰滚动空速/高度带、波音真实 **`20 ft` 滚轮高度鼓** + 顶部公制高度框（`M`）、非线性梯形 VSI 指针表与防闪迟滞、绿色 FPV 飞行航迹矢量（“小鸟”）、半圆烟灰旋转罗盘穹顶与品红虚线 TRK 航迹、左下角 `GS / TAS` 与实时旋转风矢量箭头。
- **核心输出与外部真值严格分区**：将 `libopenadiru` 纯算法输出（`IRU / ADR / 风三角形`）与外部仿真基准评估（`水平定位误差`、`IRU/气压高度误差`、`横滚/俯仰姿态误差`、`仿真真风`）清晰隔离。
- **11 项经典航电故障与环境激励**：GPS 失锁、500m 阶跃欺骗（测试 $\chi^2$ 门控）、慢速拉偏 GPS 欺骗、GNSS 强干扰/多径噪声、陀螺突发零偏漂移、RLG/MEMS 切换、皮托管结冰（$P_t < P_s$）、皮托管+排水孔全堵（AF447 高度计化空速表）、静压孔堵塞（秘鲁 603 机理）、总温探头故障（优雅降级隔离）、迎角叶片卡死（+21.5°）以及突发 75 kt 强风切变。
- **中英文双语与全指标 Tooltip**：支持顶部一键切换 `中文 / EN`，所有遥测字段（如 `ESKF 1σ`、`WMM 磁盲区`、`估计陀螺零偏`）与故障按钮均支持悬停/点击查看原理解释。

---

## 核心库功能清单

### 大气数据基准 ADR（[`adc.h`](include/openadiru/adc.h)）
- [x] 完整多段 **USSA 1976 / ICAO Doc 7488** 标准大气模型（`0–84.852 km`，各层边界严格 $C^0$ 连续，提供正向 `get_isa_atmosphere()` 与反算 `get_pressure_altitude()`）
- [x] 音速与外界静温 SAT 解算（支持自定义 TAT 探头恢复系数，支持超声速高总温至 `850 K`）
- [x] 亚声速圣维南公式 & 带区间保护的**瑞利正激波皮托管求解器**（解析导数，已覆盖 Mach `1–10` 与 FL800 验证）
- [x] 校准空速（CAS）、当量空速（EAS）、真空速（TAS）
- [x] **静压源误差修正（SSEC）**：支持自定义 `ADC_SsecFn` 回调与内置零堆分配二维 `Mach × AOA` 双线性查表（`adc_ssec_lut_eval`），皮托管故障时自动平滑降级归零
- [x] 有状态 ADR 模块（`ADC_Context`）：异步多速率探头输入、变步长一阶低通滤波、抗 QNH 旋钮干扰的气压 VSI、CAS 变化率趋势、皮托管堵塞与探头超时故障隔离

### 惯性基准单元 IRU（[`iru.h`](include/openadiru/iru.h)）
- [x] **无奇点游移方位（Wander-Azimuth）** WGS-84 椭球捷联惯导力学编排（`q_we`、`q_bw`、`vel_w`、地球自转、椭球输运率、科氏加速度、Somigliana 正常重力），支持正北/正南极点直飞穿越并输出 `wander_angle_deg` 与极区连续的 `grid_heading_deg`
- [x] 严格正交 $SO(3)$ Hamilton 四元数姿态/速度更新，内置 **Savage 双子样圆锥、旋转与划桨误差补偿**
- [x] 完整 **15 状态游移方位 ESKF**（`δp, δv, δψ, δb_a, δb_g`），彻底消除极区 `tan(lat)` 奇异；含舒勒耦合、Joseph 稳定标量/行向量更新、**IMU–GNSS 杆臂补偿**（`gnss_lever_arm_b` 含姿态耦合量测雅可比）、新息门控与**带运动学自洽校验的 Tier-1 协方差重捕获**（默认保留已收敛的加计/陀螺零偏）
- [x] **两阶段静态自对准**（`iru_align_init`、`iru_align_feed_imu`、`iru_align_feed_mag`、`iru_align_get_status`）：解析重力调平 + 地球自转陀螺罗盘寻北（RLG/FOG）或 WMM 磁罗盘辅助（MEMS），含真机级 `CHECK IRS POS` 纬度交叉自检、地面晃动重启与高纬保护，以及 5 Hz ZUPT ESKF 精对准
- [x] 通用推送接口：同时支持角速率/比力（`RATE`）与角增量/速度增量（`DELTA`）IMU，灵活 GNSS `valid_flags`（位置 / 高度 / 三维速度 / 地速+航迹），支持磁通门航向与气压高度垂直通道阻尼，断星自动切换 `DEAD_RECKONING`
- [x] 内置 `iru_config_default_rlg` / `iru_config_default_mems` 器件噪声预设，全库无全局可变状态，便于上层调用方实例化多路独立 ADIRU 1/2/3 通道做外部表决与余度管理

### 世界地磁模型 WMM（[`wmm.h`](include/openadiru/wmm.h)）
- [x] 12 阶施密特半归一化球谐 **NOAA WMM-2025**（2025.0–2030.0），支持高度与长期变化率修正
- [x] NOAA 官方极区磁盲区告警分级（`NORMAL` / `CAUTION` / `UNRELIABLE`）
- [x] 支持运行时加载未来历元 NOAA `WMM.COF` 系数文件/字符串（WMM-2030+）

### 辅助导航工具
- [x] 风三角形解算（[`wind.h`](include/openadiru/wind.h)）：结合 `IRU` 与 `ADR` 解算高空风速、真/磁来风方向、顶风与侧风分量
- [x] WGS-84 椭球几何与四元数/方向余弦阵/欧拉角数学库（[`geo.h`](include/openadiru/geo.h)）
- [x] Vincenty 椭球大地线正反解（[`vincenty.h`](include/openadiru/vincenty.h)）
- [x] 航空常用单位换算（[`converter.h`](include/openadiru/converter.h)）

### 架构边界与里程碑
- [x] 完整 USSA 1976 / ICAO Doc 7488 分层大气模型与静压源误差修正（SSEC）
- [x] 极区无奇点游移方位（Wander-Azimuth）编排与连续网格航向模式
- [x] 两阶段静基座陀螺罗经 + ZUPT 自对准（`iru_align_feed_imu`）
- **单通道核心职责边界**：参照真实机载 ADIRU 架构，`libopenadiru` 专注做好独立单通道物理链路与状态估计；三余度（TMR）中值表决与跨通道 FDIR 由上层飞控/显示集成方实例化多组 `ADC_Context` / `IRU_Context` 承担。

---

## 目录结构

```text
OpenADIRU/
├── .github/workflows/
│   └── deploy-pages.yml     # 手动触发 CI：CTest + C23 WASM 编译 + 发布 GitHub Pages
├── CMakeLists.txt           # ISO C23 静态/动态库构建、安装规则与 CTest
├── CMakePresets.json        # 开箱即用的 Ninja 预设（Clang C23 与 MSVC）
├── include/openadiru/
│   ├── openadiru.h          # 统一汇总头文件
│   ├── export.h             # OPENADIRU_API 导出宏与 C23 兼容层
│   ├── adc.h                # 大气数据物理公式 + 有状态 ADR 模块
│   ├── iru.h                # 捷联惯导编排 + 15 状态 ESKF 模块
│   ├── wmm.h                # NOAA WMM-2025 球谐地磁模型
│   ├── wind.h               # 风三角形解算（ADR + IRU）
│   ├── geo.h                # WGS-84 椭球与四元数数学
│   ├── vincenty.h           # Vincenty 测地线正反解
│   └── converter.h          # 航空单位换算
├── src/
│   ├── adc/                 # adc_math.c, adc.c
│   ├── iru/                 # iru.c, iru_mech.c, iru_eskf.c, iru_align.c, iru_internal.h
│   ├── wmm/                 # wmm.c, wmm2025_data.h
│   └── geo.c, wind.c, vincenty.c, converter.c
├── examples/demo.c          # 端到端 ADR + IRU + Wind 命令行示例
├── tests/                   # 按模块拆分的 CTest 单元测试（5/5 全部通过）
└── visualizer/              # Vite + TypeScript + Three.js + 裸 Clang WASM 3D 可视化器
    ├── build_wasm.ps1       # Windows PowerShell Clang wasm32 构建脚本
    ├── build_wasm.sh        # Linux / macOS Clang wasm32 构建脚本
    ├── wasm/                # sim_engine.c, wasm_shim.c, freestanding 兼容头
    └── src/                 # 3D 地球仪、737 MAX PFD、Worker、中英文 i18n、Tooltip
```

---

## 编译与运行

### 1. 原生 ISO C23 核心库与单元测试（CMake）

需要 **CMake ≥ 3.25**、**Ninja** 以及 **C23 编译器**（Clang ≥ 18、GCC ≥ 14 或 MSVC `/std:clatest`）。

```bash
# 使用 Clang 配置、编译并运行全部 CTest 单元测试（完整原生 ISO C23）
cmake --preset clang-debug
cmake --build --preset clang-debug
ctest --preset clang-debug --output-on-failure

# 编译并安装为动态库（.dll / .so），同时导出 CMake 与 pkg-config 配置
cmake -S . -B build/shared -G Ninja -DCMAKE_BUILD_TYPE=Release -DOPENADIRU_BUILD_SHARED=ON
cmake --build build/shared
ctest --test-dir build/shared --output-on-failure
sudo cmake --install build/shared --prefix /usr/local
```

安装后，Linux 下游项目可通过 **CMake**（链接 `openadiru::openadiru` 会自动传播 `c_std_23`）或 **`pkg-config`** 直接消费（C 需显式 `-std=c23`，C++ 需 C++17+）：

```bash
# pkg-config（支持可重定位 openadiru.pc）
clang -std=c23 main.c $(pkg-config --cflags --libs openadiru) -o my_app
```

```cmake
# CMake find_package(OpenADIRU REQUIRED)
find_package(OpenADIRU REQUIRED)
target_link_libraries(my_app PRIVATE openadiru::openadiru)
```

### 2. 3D 地球仪可视化器（WASM + Vite）

需要 **Node.js ≥ 20** 及带 `wasm-ld`（`lld`）的 **Clang ≥ 18**。

```bash
cd visualizer
npm install

# 编译 OpenADIRU C23 核心 + 仿真引擎为 public/openadiru_sim.wasm
bash ./build_wasm.sh          # Linux / macOS
# 或 Windows PowerShell: npm run build:wasm

# 启动本地开发服务器（http://127.0.0.1:5173）
npm run dev

# 类型检查并构建生产静态页面
npm run build
```

若需部署至 GitHub Pages，在仓库 **Settings → Pages → Source** 中选择 **GitHub Actions**，之后在 **Actions → Deploy 3D Visualizer to GitHub Pages** 手动点击 **Run workflow** 即可自动编译发布。

---

## 快速上手（C23 API）

```c
#include <openadiru/openadiru.h>

/* 1. 向有状态 ADR 喂送大气探头采样 */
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

/* 2. 向 15 状态 ESKF 惯导喂送 IMU / GNSS / 磁罗盘 */
IRU_Context iru = {};
IRU_InitState init = {.lat_deg = 40.0, .lon_deg = 116.0, .alt_m = adc_out.pressure_altitude_m};
(void)iru_init(&iru, nullptr, &init);
// iru_feed_imu(&iru, &imu_sample);
// iru_feed_gnss(&iru, &gnss_sample);
// iru_feed_mag(&iru, &mag_sample);
IRU_Output iru_out = {};
(void)iru_get_output(&iru, &iru_out);

/* 3. 结合 IRU 与 ADR 解算高空风三角形 */
Wind_Result wind = {};
(void)wind_compute_from_adiru(&iru_out, &adc_out, &wind);
```

完整可运行示例请参考 [`examples/demo.c`](examples/demo.c)。

---

## 公开参考资料与行业标准

OpenADIRU 全部物理方程与状态估计模型均来源于公开学术文献与政府/国际民航标准：

- **Paul G. Savage (1998)** — *Strapdown Inertial Navigation Integration Algorithm Design*（圆锥/划桨补偿与游移方位编排）
- **Paul D. Groves** — *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*
- **Joan Solà** — *Quaternion kinematics for the error-state Kalman filter*（`arXiv:1711.02508`）
- **NASA RP-1046** — *Measurement of Aircraft Speed and Altitude*（圣维南公式与超声速瑞利激波皮托方程）
- **ICAO Doc 7488** — *Manual of the ICAO Standard Atmosphere*
- **NOAA / NCEI WMM-2025** — *World Magnetic Model 2025–2030* 公开技术报告与球谐系数集
- **NGA.STND.0036 (WGS-84)** 与 **Thaddeus Vincenty (1975)** — 椭球大地线正反解论文

---

## 开源协议

本项目基于 **GNU General Public License v3.0（GPLv3）** 开源，详见 [LICENSE](LICENSE)。

## Star History

[![Star History Chart](https://api.star-history.com/chart?repos=kingsznhone/OpenADIRU&type=date&legend=top-left)](https://www.star-history.com/?repos=kingsznhone%2FOpenADIRU&type=date&legend=top-left)
