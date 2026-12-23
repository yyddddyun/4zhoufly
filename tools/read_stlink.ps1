#requires -Version 5.1
<#
.SYNOPSIS
Read ToyFC BenchDebug snapshots via SWD HOTPLUG. Use the map for the running image.
.EXAMPLE
.\tools\read_stlink.ps1 -Count 10 -IntervalMs 200 -Csv .\bench.csv
.EXAMPLE
.\tools\read_stlink.ps1 -Count 20 -PassThru | Measure-Object imu_g_z -Average -Minimum -Maximum
#>
[CmdletBinding()]
param(
    [ValidateRange(1, 2147483647)][int]$Count = 1,
    [ValidateRange(0, 2147483647)][int]$IntervalMs = 200,
    [string]$Csv,
    [switch]$PassThru,
    [ValidatePattern('^[a-fA-F0-9]{24}$')][string]$Serial,
    [switch]$CheckMotorLock,
    [ValidateRange(0,5000)][int]$WarnBelowMv = 0
)

$ErrorActionPreference = 'Stop'
$snapshotSize = 364
$benchMagic = 0x54464306

function Get-BenchAddress([string]$MapPath) {
    # armlink memory map (per-variable section) or Global Symbols table.
    $addresses = foreach ($line in Get-Content -LiteralPath $MapPath) {
        if ($line -match '^\s*0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+.*\s\.(?:bss|data)\.g_bench_debug(?:\s|$)') {
            $addr = [Convert]::ToUInt32($Matches[1], 16)
            $size = [Convert]::ToUInt32($Matches[2], 16)
        } elseif ($line -match '^\s*g_bench_debug\s+0x([0-9a-f]+)\s+Data\s+(\d+)\b') {
            $addr = [Convert]::ToUInt32($Matches[1], 16)
            $size = [int]$Matches[2]
        } else {
            continue
        }
        if ($size -ne $snapshotSize -or ($addr % 4) -ne 0 -or
            $addr -lt 0x20000000 -or $addr -gt (0x20005000 - $snapshotSize)) {
            throw "Unexpected g_bench_debug address/size: $line"
        }
        '0x{0:X8}' -f $addr
    }
    $unique = @($addresses | Sort-Object -Unique)
    if ($unique.Count -ne 1) {
        throw "Missing or ambiguous g_bench_debug in $MapPath. Use the map matching the bench firmware."
    }
    return $unique[0]
}

# src/bench_debug.h: first 18 words, RC, battery and end_seq are uint32_t.
# Nested fields are flattened for CSV and Measure-Object. R is row-major.
$fields = @(
    'seq','magic','flags','uptime_ms','loops','dt_us','work_us','max_us','overruns'
    'init_errors','cal_retries','imu_errors','baro_errors','baro_samples'
    'baro_addr','baro_id','rejected','att_errors'
    'gyro_bias_dps_x','gyro_bias_dps_y','gyro_bias_dps_z'
    'imu_a_x','imu_a_y','imu_a_z','imu_g_x','imu_g_y','imu_g_z'
    'att_q_w','att_q_x','att_q_y','att_q_z'
    'att_R00','att_R01','att_R02','att_R10','att_R11','att_R12','att_R20','att_R21','att_R22'
    'att_tilt_var','pressure_pa','temp_c','p0','baro_z','az','bias','z','vz','age'
    'control_rate_sp_dps_x','control_rate_sp_dps_y','control_rate_sp_dps_z'
    'control_torque_x','control_torque_y','control_torque_z','control_vz_sp','control_thrust_delta'
    'rc_state','rc_valid','rc_rejected','rc_age_ms','rc_lift','rc_yaw','rc_pitch','rc_roll'
    'target_q_w','target_q_x','target_q_y','target_q_z','target_height_m'
    'rc_safety','rc_keys','rc_hold_ms','vbat_raw','vbat_mv','vbat_status','vbat_errors'
    'mix_m1','mix_m2','mix_m3','mix_m4','mix_scale'
    'drive_live','drive_phase','drive_reason','drive_m1','drive_m2','drive_m3','drive_m4','end_seq'
)

function ConvertFrom-BenchSnapshot([byte[]]$Bytes) {
    if ($Bytes.Length -ne $snapshotSize) {
        throw "Expected $snapshotSize bytes, got $($Bytes.Length)"
    }
    $row = [ordered]@{}
    for ($i = 0; $i -lt $fields.Count; $i++) {
        if ($i -lt 18 -or $fields[$i] -match '^(rc_|vbat_|drive_|end_seq$)') {
            $row[$fields[$i]] = [BitConverter]::ToUInt32($Bytes, 4 * $i)
        } else {
            $row[$fields[$i]] = [double][BitConverter]::ToSingle($Bytes, 4 * $i)
        }
    }
    if ($row.magic -ne $benchMagic) {
        throw ('Invalid BenchDebug magic 0x{0:X8}, expected 0x{1:X8}' -f $row.magic, $benchMagic)
    }
    if ($row.seq -eq 0 -or $row.seq -ne $row.end_seq) {
        throw "Incoherent snapshot: seq=$($row.seq), end_seq=$($row.end_seq)"
    }
    $row.calibrated = [bool]($row.flags -band 1)
    $row.ground_tracking = [bool]($row.flags -band 32)
    $row.baro_ready = [bool]($row.flags -band 2)
    $row.attitude_valid = [bool]($row.flags -band 4)
    $row.height_valid = [bool]($row.flags -band 8)
    $row.control_valid = [bool]($row.flags -band 16)
    $row.rc_mode = @('WAIT','CENTER','ACTIVE','LOST')[$row.rc_state]
    $row.safety = @('LOCKED','HOLD','BENCH_ARMED','ESTOP')[$row.rc_safety]
    if (!$row.safety -or !$row.rc_mode) { throw 'Unknown RC state' }
    if ($row.drive_live -gt 4 -or $row.drive_phase -gt 7 -or $row.drive_reason -gt 12 -or
        ($row.drive_phase -ge 6 -and $row.drive_live -ne 3) -or
        ($row.drive_phase -and (!$row.drive_live -or $row.rc_safety -ne 2 -or $row.rc_state -ne 2))) {
        throw 'Inconsistent drive state'
    }
    $row.drive_mode = @('OFF','WAIT','RAMP','LIFT','TRACK','LAND','ALT_HOLD','ARMED_IDLE')[$row.drive_phase]
    if ($row.drive_phase -eq 7 -and ($row.drive_m1 -gt 100 -or $row.drive_reason -ne 0 -or
        $row.drive_m1 -ne $row.drive_m2 -or $row.drive_m1 -ne $row.drive_m3 -or
        $row.drive_m1 -ne $row.drive_m4)) {
        throw 'Inconsistent armed idle'
    }
    $row.drive_build = @('PWM DISABLED','MOTOR CAPABLE','PROPS OFF ONLY','MANUAL STABILIZED','MANUAL 3-STATE')[$row.drive_live]
    if ($row.drive_live -eq 4) {
        if ($row.rc_safety -eq 1 -or $row.drive_phase -notin @(0,2) -or
            (($row.drive_phase -eq 2) -ne ($row.rc_safety -eq 2)) -or
            $row.drive_reason -in @(1,2,3,4,6,9) -or ($row.drive_phase -and $row.drive_reason)) {
            throw 'Invalid three-state command'
        }
        if ($row.rc_safety -eq 2) { $row.safety = 'ARMED' }
        $row.drive_mode = $row.safety
    }
    if ($row.drive_live -eq 2) {
        $row.drive_mode = @('OFF','SELECT','M1','M2','M3','M4')[$row.drive_phase]
        foreach ($i in 1..4) {
            $duty = $row["drive_m$i"]
            if ($duty -gt 150 -or ($duty -and ($row.drive_phase -ne ($i+1) -or $row.rc_keys -ne 1))) {
                throw 'Inconsistent single-motor command'
            }
        }
    }
    $row.drive_event = @('OK','PROFILE','VBAT','LOW','TIMEOUT','ABORT','LANDED','OUTPUT','TIMING',
                         'NO_LIFT','LINK','ESTIMATE','TILT')[$row.drive_reason]
    foreach ($name in 'drive_m1','drive_m2','drive_m3','drive_m4') {
        if ($row[$name] -gt 1000 -or ($row[$name] -and $row.drive_phase -lt 2)) {
            throw "Unexpected duty: $name=$($row[$name])"
        }
    }
    foreach ($name in 'mix_m1','mix_m2','mix_m3','mix_m4','mix_scale') {
        $value = $row[$name]
        if ([double]::IsNaN($value) -or [math]::Abs($value) -gt 1 -or
            ($row.rc_safety -ne 2 -and $value -ne 0)) {
            throw "Unexpected allocation: $name=$value in $($row.safety)"
        }
    }
    if ($row.rc_safety -eq 2 -and $row.mix_scale -le 0 -and $row.drive_live -ne 4) {
        throw 'Invalid active allocation scale'
    }
    if ($row.vbat_status -gt 4) { throw 'Invalid battery status' }
    $row.vbat_state = @('WAIT','NEAR_ZERO','MEASURED','CLIPPED','ADC_FAULT')[$row.vbat_status]
    if ($row.drive_live -eq 4) { $row.vbat_state = 'DISABLED' }
    $row.vbat_low = if ($WarnBelowMv -gt 0 -and $row.vbat_state -eq 'MEASURED') {
        $row.vbat_mv -lt $WarnBelowMv
    } else { $null }
    return [pscustomobject]$row
}

function Test-MotorLock([string]$Cli, $Sample) {
    if ($Sample.safety -notin @('LOCKED','ESTOP') -or
        $Sample.control_torque_x -ne 0 -or $Sample.control_torque_y -ne 0 -or
        $Sample.control_torque_z -ne 0 -or $Sample.control_thrust_delta -ne 0) {
        throw "Not locked with zero control demand: $($Sample.safety)"
    }
    # STM32F103: RCC APB2/1 clocks, AFIO MAPR, TIM2 CR1/CCER/CCR1-4,
    # GPIOA CRL/CRH/IDR/ODR. Never interpret missing reads as zero.
    $reads = @('-r32','0x40021018','8','-r32','0x40010004','4',
               '-r32','0x40000000','4','-r32','0x40000020','4',
               '-r32','0x40000034','16','-r32','0x40010800','16')
    $lines = & $Cli @connect @reads 2>&1
    if ($LASTEXITCODE) { throw "Register read failed: $lines" }
    $regs = @{}
    foreach ($line in $lines) {
        if ($line -match '^\s*0x([0-9a-f]{8})\s*:\s*((?:[0-9a-f]{8}\s*)+)$') {
            $addr = [Convert]::ToInt32($Matches[1],16)
            foreach ($word in ($Matches[2].Trim() -split '\s+')) {
                $regs[$addr] = [Convert]::ToUInt32($word,16)
                $addr += 4
            }
        }
    }
    foreach ($addr in @(0x40021018,0x4002101C,0x40010004,0x40000000,0x40000020,
                        0x40000034,0x40000038,0x4000003C,0x40000040,
                        0x40010800,0x40010808,0x4001080C)) {
        if (!$regs.ContainsKey($addr)) { throw ('Missing register 0x{0:X8}' -f $addr) }
    }
    if (($regs[0x40021018] -band 5) -ne 5 -or ($regs[0x4002101C] -band 1) -ne 1) {
        throw 'Cannot verify: AFIO, GPIOA or TIM2 peripheral clock disabled'
    }
    if (($regs[0x40010004] -band 0x300) -or ($regs[0x40000000] -band 1) -or
        $regs[0x40000020] -or $regs[0x40000034] -or $regs[0x40000038] -or
        $regs[0x4000003C] -or $regs[0x40000040]) {
        throw 'Unexpected TIM2 mapping, counter, enable or compare state'
    }
    if (($regs[0x40010800] -band 0xFFFF) -ne 0x3333 -or
        ($regs[0x40010808] -band 15) -or ($regs[0x4001080C] -band 15)) {
        throw 'PA0..PA3 are not all configured and reading low as expected'
    }
    Write-Host "Motor lock snapshot OK: $($Sample.safety), TIM2 stopped, CCER/CCR1..4=0, PA0..3 low. Not a power or wiring test."
    if ($Sample.rc_mode -ne 'ACTIVE') { Write-Warning "RC=$($Sample.rc_mode): remote link not ready." }
}

function Read-BenchSample([string]$Cli, [string]$Address) {
    for ($attempt = 1; $attempt -le 5; $attempt++) {
        $bin = Join-Path ([IO.Path]::GetTempPath()) ("toyfc-{0}.bin" -f [guid]::NewGuid())
        try {
            $log = & $Cli @connect -u $Address $snapshotSize $bin 2>&1
            if ($LASTEXITCODE -ne 0) {
                throw "CLI exit $LASTEXITCODE : $($log -join ' ')"
            }
            return ConvertFrom-BenchSnapshot ([IO.File]::ReadAllBytes($bin))
        } catch {
            if ($attempt -eq 5) {
                throw "Read at $Address failed after $attempt attempts: $($_.Exception.Message)"
            }
            Write-Verbose "Retry $attempt at $Address : $($_.Exception.Message)"
            Start-Sleep -Milliseconds 50
        } finally {
            [IO.File]::Delete($bin)
        }
    }
}

function Show-BenchSample($Sample) {
    $s = $Sample
    '  safety={0} keys=0x{1:X} hold_ms={2}' -f $s.safety,$s.rc_keys,$s.rc_hold_ms
    '  {0} phase={1} reason={2} M1..4 permille={3}/{4}/{5}/{6}' -f $s.drive_build,$s.drive_mode,$s.drive_event,$s.drive_m1,$s.drive_m2,$s.drive_m3,$s.drive_m4
    if ($s.drive_live -ne 4) {
        $volts = if ($s.vbat_status -in 1,2) { '{0:F3} V' -f ($s.vbat_mv/1000.0) } else { '--' }
        $raw = if ($s.vbat_raw -le 4095) { $s.vbat_raw } else { '--' }
        '  VBAT(1S)={0} state={1} PA5_raw={2} adc_errors={3} (estimated, VDDA=3.30 V)' -f $volts,$s.vbat_state,$raw,$s.vbat_errors
    }
    'seq={0}/{1} magic=0x{2:X8} flags=0x{3:X} uptime_ms={4} loops={5}' -f $s.seq,$s.end_seq,$s.magic,$s.flags,$s.uptime_ms,$s.loops
    '  calibrated={0} baro={1} attitude={2} height={3} control={4} ground_tracking={5}' -f $s.calibrated,$s.baro_ready,$s.attitude_valid,$s.height_valid,$s.control_valid,$s.ground_tracking
    '  dt_us={0} work_us={1} max_us={2} overruns={3} init_errors={4} cal_retries={5}' -f $s.dt_us,$s.work_us,$s.max_us,$s.overruns,$s.init_errors,$s.cal_retries
    '  imu_errors={0} att_errors={1} rejected={2} baro_errors={3} baro_samples={4} addr=0x{5:X2} id=0x{6:X2}' -f $s.imu_errors,$s.att_errors,$s.rejected,$s.baro_errors,$s.baro_samples,$s.baro_addr,$s.baro_id
    '  gyro_bias_dps=({0:F4}, {1:F4}, {2:F4})' -f $s.gyro_bias_dps_x,$s.gyro_bias_dps_y,$s.gyro_bias_dps_z
    '  accel_g=({0:F4}, {1:F4}, {2:F4}) gyro_dps=({3:F4}, {4:F4}, {5:F4})' -f $s.imu_a_x,$s.imu_a_y,$s.imu_a_z,$s.imu_g_x,$s.imu_g_y,$s.imu_g_z
    '  q(wxyz)=({0:F5}, {1:F5}, {2:F5}, {3:F5}) tilt_var={4:G5}' -f $s.att_q_w,$s.att_q_x,$s.att_q_y,$s.att_q_z,$s.att_tilt_var
    '  R=[{0:F4} {1:F4} {2:F4}; {3:F4} {4:F4} {5:F4}; {6:F4} {7:F4} {8:F4}]' -f $s.att_R00,$s.att_R01,$s.att_R02,$s.att_R10,$s.att_R11,$s.att_R12,$s.att_R20,$s.att_R21,$s.att_R22
    '  pressure_pa={0:F2} temp_c={1:F2} p0={2:F2} baro_z={3:F3} age={4:F3}' -f $s.pressure_pa,$s.temp_c,$s.p0,$s.baro_z,$s.age
    '  az={0:F4} bias={1:F4} z={2:F4} vz={3:F4}' -f $s.az,$s.bias,$s.z,$s.vz
    '  rate_sp_dps=({0:F3}, {1:F3}, {2:F3}) vz_sp={3:F3}' -f $s.control_rate_sp_dps_x,$s.control_rate_sp_dps_y,$s.control_rate_sp_dps_z,$s.control_vz_sp
    '  RC={0} good={1} bad={2} age_ms={3} lift/yaw/pitch/roll={4}/{5}/{6}/{7}' -f $s.rc_mode,$s.rc_valid,$s.rc_rejected,$(if ($s.rc_valid) {$s.rc_age_ms} else {'--'}),$s.rc_lift,$s.rc_yaw,$s.rc_pitch,$s.rc_roll
    '  target_q=({0:F5}, {1:F5}, {2:F5}, {3:F5}) target_height_m={4:F3}' -f $s.target_q_w,$s.target_q_x,$s.target_q_y,$s.target_q_z,$s.target_height_m
    '  torque=({0:F4}, {1:F4}, {2:F4}) thrust_delta={3:F4}' -f $s.control_torque_x,$s.control_torque_y,$s.control_torque_z,$s.control_thrust_delta
    '  signed_mix M1..M4=({0:F4}, {1:F4}, {2:F4}, {3:F4}) scale={4:F4} (not PWM)' -f $s.mix_m1,$s.mix_m2,$s.mix_m3,$s.mix_m4,$s.mix_scale
}

# Dot-source for offline decoding/tests only. Never open a probe in that case.
if ($MyInvocation.InvocationName -eq '.') { return }
$connect = @('-c','port=SWD','freq=1000','mode=HOTPLUG')
if ($Serial) { $connect += "sn=$Serial" }
if ($CheckMotorLock -and !$Serial) { throw 'Specify -Serial to check the same ST-Link for both reads.' }
$address = Get-BenchAddress (Join-Path $PSScriptRoot '..\build\toyfc.map')
$cli = Join-Path $env:ProgramFiles 'STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
if (-not (Test-Path -LiteralPath $cli -PathType Leaf)) {
    $cli = (Get-Command STM32_Programmer_CLI.exe -CommandType Application -ErrorAction Stop).Source
}
Write-Verbose "g_bench_debug at $address"
for ($index = 0; $index -lt $Count; $index++) {
    if ($index -gt 0) { Start-Sleep -Milliseconds $IntervalMs }
    $sample = Read-BenchSample $cli $address
    if ($sample.vbat_low) { Write-Warning "VBAT estimate $($sample.vbat_mv) mV below $WarnBelowMv mV" }
    if ($CheckMotorLock) { Test-MotorLock $cli $sample }
    if ($Csv) {
        $sample | Export-Csv -LiteralPath $Csv -NoTypeInformation -Encoding UTF8 -Append:($index -gt 0)
    }
    if ($PassThru) { $sample } else { Show-BenchSample $sample }
}
