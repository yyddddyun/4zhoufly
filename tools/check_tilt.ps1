#requires -Version 5.1
param([string]$Replay)
$ErrorActionPreference = 'Stop'
$steps = 'level','right low','left low','nose low','tail low','level'
$state = @{ index=0; last=-1; since=-1; pose=''; count=0 }

function Test-Hold($s) {
    $ms = [long]$s.uptime_ms
    if ($s.safety -ne 'ESTOP' -or $s.attitude_valid -ne 'True' -or
        $s.calibrated -ne 'True' -or [double]$s.control_torque_x -ne 0 -or
        [double]$s.control_torque_y -ne 0 -or [double]$s.control_torque_z -ne 0 -or
        [double]$s.control_thrust_delta -ne 0) {
        throw "Require ESTOP, calibrated attitude and zero control outputs at $ms ms"
    }
    if ($ms -eq $state.last) { return }
    if ($ms -lt $state.last) { throw 'Board restarted; repeat the entire check.' }
    $x=[double]$s.att_R20; $y=[double]$s.att_R21; $z=[double]$s.att_R22
    $ax=[math]::Abs($x); $ay=[math]::Abs($y)
    $pose = 'moving'
    if ([math]::Abs([double]$s.imu_g_x) -lt 10 -and
        [math]::Abs([double]$s.imu_g_y) -lt 10 -and
        [math]::Abs([double]$s.imu_g_z) -lt 10 -and
        [math]::Abs($x*$x+$y*$y+$z*$z-1) -lt 0.01) {
        # R[2] is world up expressed in the body frame (forward/left/up).
        if ($z -gt 0.99) { $pose='level' }
        elseif ($z -gt 0.55 -and $ay -gt 0.25 -and $ay -gt 2*$ax) {
            $pose = if ($y -gt 0) { 'right low' } else { 'left low' }
        } elseif ($z -gt 0.55 -and $ax -gt 0.25 -and $ax -gt 2*$ay) {
            $pose = if ($x -lt 0) { 'nose low' } else { 'tail low' }
        }
    }
    if ($state.pose -ne $pose -or $ms-$state.last -gt 800) {
        $state.since=$ms; $state.pose=$pose; $state.count=0
    }
    $state.last=$ms
    $state.count++
    $level = $pose -eq 'level'
    $threshold = if ($level) { 400 } else { 800 }
    if ($pose -eq 'moving' -or $state.count -lt 3 -or $ms-$state.since -lt $threshold) { return }
    if ($pose -ne $steps[$state.index]) {
        if (!$level -and $state.index -gt 0 -and $pose -ne $steps[$state.index-1]) {
            throw "Expected $($steps[$state.index]), detected $pose at $ms ms. Check direction/order."
        }
        return
    }
    Write-Host ('OK {0}: t={1} ms, R20={2:F3}, R21={3:F3}, R22={4:F3}' -f $pose,$ms,$x,$y,$z)
    $state.index++
    if ($state.index -eq $steps.Count) { return 'PASS: four tilt directions; no motor test.' }
    Write-Host "Next: $($steps[$state.index])"
}

if ($Replay) {
    Write-Host 'Offline CSV replay only'
    Import-Csv -LiteralPath $Replay | ForEach-Object { Test-Hold $_ } | Select-Object -First 1
} else {
    $out = Join-Path $PSScriptRoot '..\build\tilt_check.csv'
    Write-Host 'Props off, motor power disconnected, ESTOP on. Start level. Hold each pose 3 seconds.'
    & "$PSScriptRoot\read_stlink.ps1" -PassThru -Csv $out -Count 900 -IntervalMs 85 |
        ForEach-Object { Test-Hold $_ } | Select-Object -First 1
}
if ($state.index -ne $steps.Count) { throw "Incomplete: still need $($steps[$state.index])" }
