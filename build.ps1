[CmdletBinding()]
param(
    [string]$KeilRoot = 'C:\keil5'
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
function Find-Tool {
    param([string]$Name)

    # STM32Cube bundle versions look like 4.4.0+st.1.
    if ($env:LOCALAPPDATA) {
        $bundle = Join-Path $env:LOCALAPPDATA "stm32cube\bundles\$Name"
        $versions = Get-ChildItem -LiteralPath $bundle -Directory -ErrorAction SilentlyContinue |
            Sort-Object -Property { ($_.Name -split '\+')[0] -as [version] }, Name -Descending
        foreach ($version in $versions) {
            $exe = Join-Path $version.FullName "bin\$Name.exe"
            if (Test-Path -LiteralPath $exe -PathType Leaf) {
                return $exe
            }
        }
    }

    $cmd = Get-Command "$Name.exe" -CommandType Application -ErrorAction SilentlyContinue |
        Select-Object -First 1
    if ($null -ne $cmd) {
        return $cmd.Source
    }
    throw "$Name.exe not found. Install the STM32Cube bundle or add $Name.exe to PATH."
}

$cmake = Find-Tool -Name 'cmake'
$ninja = Find-Tool -Name 'ninja'

$armBin = Join-Path $KeilRoot 'ARM\ARMCLANG\bin'
foreach ($tool in @('armclang.exe', 'armlink.exe', 'armar.exe', 'fromelf.exe')) {
    if (-not (Test-Path -LiteralPath (Join-Path $armBin $tool))) {
        throw "Keil tool not found: $(Join-Path $armBin $tool) (use -KeilRoot to select the installation)"
    }
}

$out = Join-Path $root 'build'

# Keep child processes on the selected tools.
$env:PATH = (Split-Path -Parent $cmake) + ';' + (Split-Path -Parent $ninja) + ';' + $env:PATH

$armBinForward = $armBin.Replace('\', '/')
$configureArgs = @(
    '--preset', 'stlink',
    "-DCMAKE_MAKE_PROGRAM:FILEPATH=$($ninja.Replace('\', '/'))",
    "-DTOYFC_ARMCLANG_BIN_DIR=$armBinForward"
)
Push-Location -LiteralPath $root
try {
    & $cmake @configureArgs
    if ($LASTEXITCODE -ne 0) { throw 'CMake configure failed' }
    & $cmake --build --preset stlink
    if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
} finally {
    Pop-Location
}
Write-Host "ToyFC MANUAL_1S | $out\toyfc.hex | build only, no flash"
