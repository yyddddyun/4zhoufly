[CmdletBinding()]
param([string]$Python = '', [switch]$BuildPair)
$ErrorActionPreference = 'Stop'
$fc = Split-Path $PSScriptRoot -Parent
$rc = Join-Path $fc '..\ToyRC'
if ($BuildPair) {
    foreach ($root in $fc,$rc) {
        & (Join-Path $root 'build.ps1')
        if ($LASTEXITCODE -ne 0) { throw "Build failed: $root" }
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

$suites = 'imu_startup', 'spl06', 'attitude', 'vertical', 'cascade', 'pipeline', 'telemetry', 'pid_trace', 'remote', 'bench_mix', 'battery', 'drive_pwm', 'manual', 'system'
function Invoke-FcTests {
    foreach ($suite in $suites) {
        "=== $suite ==="
        & $Python -B (Join-Path $PSScriptRoot "test_$suite.py")
        if ($LASTEXITCODE -ne 0) { throw "$suite failed with exit code $LASTEXITCODE" }
    }
    'Cortex-M3 bench suite: PASS'
    & (Join-Path $PSScriptRoot 'test_snapshot.ps1')
    & (Join-Path $PSScriptRoot 'test_thrust_curve.ps1')
}
if (!$BuildPair) {
    Invoke-FcTests
    return
}
Invoke-FcTests | Tee-Object -FilePath (Join-Path $fc 'build\checks.txt')
& $Python -B (Join-Path $rc 'tests\test_mode2.py') | Tee-Object -FilePath (Join-Path $rc 'build\checks.txt')
if ($LASTEXITCODE -ne 0) { throw 'ToyRC regression failed' }
foreach ($root in $fc,$rc) {
    $hex = @(Get-ChildItem -LiteralPath (Join-Path $root 'build') -Filter '*.hex' -File)
    if ($hex.Count -ne 1) { throw "Expected one firmware per board: $root" }
    $n = (Select-String -LiteralPath (Join-Path $root 'build\checks.txt') -Pattern '^PASS ').Count
    Write-Host "$n checks passed: $($hex[0].FullName) SHA256=$((Get-FileHash $hex[0].FullName).Hash)"
}
Write-Host 'Both builds and offline checks passed. No hardware accessed.'
