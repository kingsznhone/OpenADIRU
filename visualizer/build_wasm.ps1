# Build OpenADIRU C23 + Multi-Aircraft Simulator to WebAssembly (zero Emscripten needed)
$ErrorActionPreference = "Stop"

$repoRoot = Split-Path -Parent $PSScriptRoot
$clang = "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Tools\Llvm\x64\bin\clang.exe"
if (-not (Test-Path $clang)) {
    $cmd = Get-Command clang -ErrorAction SilentlyContinue
    if ($cmd) { $clang = $cmd.Source } else { throw "clang not found (need Clang 18+ with wasm32 target)" }
}

$outDir = Join-Path $PSScriptRoot "public"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$outWasm = Join-Path $outDir "openadiru_sim.wasm"

$sources = @(
    "src\adc\adc_math.c",
    "src\adc\adc.c",
    "src\converter.c",
    "src\geo.c",
    "src\vincenty.c",
    "src\wmm\wmm.c",
    "src\iru\iru.c",
    "src\iru\iru_mech.c",
    "src\iru\iru_eskf.c",
    "src\iru\iru_align.c",
    "src\wind.c",
    "visualizer\wasm\wasm_shim.c",
    "visualizer\wasm\sim_engine.c"
) | ForEach-Object { Join-Path $repoRoot $_ }

$argsList = @(
    "--target=wasm32",
    "-std=c23",
    "-O3",
    "-flto",
    "-nostdlib",
    "-Wall", "-Wextra", "-Wpedantic",
    "-I$repoRoot\visualizer\wasm\compat",
    "-I$repoRoot\include",
    "-Wl,--no-entry",
    "-Wl,--export-dynamic",
    "-Wl,--allow-undefined",
    "-Wl,-z,stack-size=1048576",
    "-o", $outWasm
) + $sources

Write-Host "Building $outWasm with $clang..."
& $clang @argsList
if ($LASTEXITCODE -ne 0) { throw "WASM build failed with exit code $LASTEXITCODE" }

$info = Get-Item $outWasm
Write-Host ("Built {0} ({1:N0} bytes)" -f $info.Name, $info.Length)
