[CmdletBinding()]
param(
    [string]$KeilRoot = 'C:\keil5',
    [string]$Python = '',
    [string]$OutDir = ''
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$binDir = Join-Path $KeilRoot 'ARM\ARMCLANG\bin'
$armclang = Join-Path $binDir 'armclang.exe'
$armlink = Join-Path $binDir 'armlink.exe'
$fromelf = Join-Path $binDir 'fromelf.exe'
foreach ($tool in @($armclang, $armlink, $fromelf)) {
    if (-not (Test-Path -LiteralPath $tool)) {
        throw "Tool not found: $tool"
    }
}
if ([string]::IsNullOrWhiteSpace($Python)) {
    $pythonCmd = Get-Command python.exe -ErrorAction SilentlyContinue
    if ($null -ne $pythonCmd) {
        $Python = $pythonCmd.Source
    } else {
        $Python = Get-ChildItem 'C:\Program Files\WindowsApps' -Directory -Filter 'OpenAI.CodexPrimaryRuntime*' -ErrorAction SilentlyContinue |
            ForEach-Object { Join-Path $_.FullName 'dependencies\python\python.exe' } |
            Where-Object { Test-Path -LiteralPath $_ } |
            Select-Object -First 1
    }
}
if ([string]::IsNullOrWhiteSpace($Python) -or -not (Test-Path -LiteralPath $Python)) {
    throw 'Python not found; pass -Python <path-to-python.exe>'
}
if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = Join-Path ([IO.Path]::GetTempPath()) ("toyfc-legacy-" + [guid]::NewGuid())
}
$out = [System.IO.Path]::GetFullPath($OutDir)
New-Item -ItemType Directory -Force -Path $out | Out-Null

$sources = @(
    (Join-Path $root 'legacy\flight.c'),
    (Join-Path $root 'legacy\actuator.c'),
    (Join-Path $root 'src\startup.c'),
    (Join-Path $PSScriptRoot 'test_flight.c')
)
$common = @(
    '--target=arm-arm-none-eabi', '-mcpu=cortex-m3', '-mthumb', '-std=c11', '-O2',
    '-ffunction-sections', '-fdata-sections', '-fno-common', '-D__MICROLIB',
    '-DTEST_MMIO=1',
    '-Wall', '-Wextra', "-I$root\legacy", "-I$root\src"
)
$objects = @()
foreach ($src in $sources) {
    $obj = Join-Path $out (([System.IO.Path]::GetFileNameWithoutExtension($src)) + '.o')
    & $armclang @common '-c' $src '-o' $obj
    if ($LASTEXITCODE -ne 0) {
        throw "Compile failed: $src"
    }
    $objects += $obj
}
$axf = Join-Path $out 'test_flight.axf'
& $armlink --cpu=Cortex-M3 --library_type=microlib --strict --entry=Reset_Handler `
    "--scatter=$(Join-Path $PSScriptRoot 'test.sct')" --output=$axf @objects
if ($LASTEXITCODE -ne 0) {
    throw 'Test link failed'
}

$bin = Join-Path $out 'test_flight.bin'
& $fromelf --bin --output=$bin $axf
if ($LASTEXITCODE -ne 0) {
    throw 'Test BIN generation failed'
}
& $Python (Join-Path $PSScriptRoot 'run_unicorn.py') $bin
if ($LASTEXITCODE -ne 0) {
    throw "Cortex-M3 test suite failed with exit code $LASTEXITCODE"
}
Write-Host 'Cortex-M3 test suite: PASS'

