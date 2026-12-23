#requires -Version 5.1
# Read-only. No reset, halt, unlock or Flash erase. No live sensor read.
[CmdletBinding()]
param([ValidatePattern('^[a-fA-F0-9]{24}$')][string]$Serial,
      [switch]$PassThru)
$ErrorActionPreference = 'Stop'

function Get-StopCrc([int[]]$Words) {
    $crc=65535
    for ($i=0;$i -lt 30;$i++) {
        $crc=$crc -bxor $Words[$i]
        for ($j=0;$j -lt 16;$j++) {
            if ($crc -band 1) { $crc=($crc -shr 1) -bxor 0xa001 }
            else { $crc=$crc -shr 1 }
        }
    }
    return $crc
}

function ConvertFrom-StopHistory([byte[]]$Bytes) {
    if ($Bytes.Length -ne 260) { throw 'Expected a 260-byte RAM stop history' }
    $count=[BitConverter]::ToUInt32($Bytes,0)
    $modes=@('OFF','WAIT','RAMP','LIFT','TRACK','LAND','ALT_HOLD','ARMED_IDLE')
    $reasons=@('OK','PROFILE','VBAT','LOW','TIMEOUT','ABORT','LANDED','OUTPUT',
               'TIMING','NO_LIFT','LINK','ESTIMATE','TILT')
    $states=@('WAIT','NEAR_ZERO','MEASURED','CLIPPED','ADC_FAULT')
    for ($n=[Math]::Max([long]0,([long]$count-4)); $n -lt $count; $n++) {
        $i=$n%4
        $w=@(0..31 | ForEach-Object {[BitConverter]::ToUInt16($Bytes,4+64*$i+2*$_)})
        if ($w[0] -ne 0x5446 -or $w[1] -ne 1 -or $w[31] -ne 0xa55a -or
            $w[30] -ne (Get-StopCrc $w) -or $w[2] -notin (1..7) -or
            $w[3] -ge $reasons.Count -or $w[5] -ge $states.Count -or
            $w[14] -ge $modes.Count -or $w[15] -ge $reasons.Count) {
            Write-Warning "Slot $($i+1) is incomplete, corrupt or unknown; ignored."
            continue
        }
        [pscustomobject][ordered]@{
            event=$n+1; uptime_s=$w[21]; arm_mv=$w[18]
            window_mv_oldest_first=($w[22..29] -ne 0) -join ','
            last_window_min_mv=$w[19]; last_window_max_mv=$w[20]
            land_from=if ($w[14]) { $modes[$w[14]] } else { '-' }
            land_reason=if ($w[14]) { $reasons[$w[15]] } else { '-' }
            land_mv=if ($w[14]) { $w[16] } else { $null }
            land_to_stop_ms=if ($w[14]) { $w[17] } else { $null }
            stop_from=$modes[$w[2]]; stop_reason=$reasons[$w[3]]; stop_mv=$w[4]
            adc_state=$states[$w[5]]; adc_age_ms=$w[6]; rc_age_ms=$w[7]
            lift=$w[8]; keys=$w[9]; prior_pwm_permille=$w[10..13] -join ','
        }
    }
}

if ($MyInvocation.InvocationName -eq '.') { return }
if (!$Serial) { throw 'Provide the flight controller ST-Link -Serial.' }
$map=Join-Path $PSScriptRoot '..\build\toyfc.map'
$symbol=@(Select-String -LiteralPath $map -Pattern '^\s*g_stop_history\s+0x([0-9a-f]+)\s+Data\s+260\b')
if ($symbol.Count -ne 1) {throw 'Use the matching manual firmware map with g_stop_history.'}
$addr=[Convert]::ToUInt32($symbol[0].Matches[0].Groups[1].Value,16)
if ($addr -lt 0x20000000 -or $addr -gt 0x20003efc -or ($addr%4)) {throw 'Bad history address'}
$address='0x{0:X8}' -f $addr
$cli=Join-Path $env:ProgramFiles 'STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
$file=Join-Path ([IO.Path]::GetTempPath()) ("toyfc-stops-{0}.bin" -f [guid]::NewGuid())
try {
    $out=& $cli -c port=SWD freq=1000 mode=HOTPLUG "sn=$Serial" -u $address 260 $file 2>&1
    if ($LASTEXITCODE) {throw "Unable to read stop history: $out"}
    $rows=@(ConvertFrom-StopHistory ([IO.File]::ReadAllBytes($file)))
    if ($PassThru) { $rows }
    elseif (!$rows.Count) { 'No complete stop records. This does not rule out a shutdown.' }
    else { $rows | Format-List }
} finally {
    [IO.File]::Delete($file)
}
