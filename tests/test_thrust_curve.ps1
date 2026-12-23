# Offline, synthetic data only. The temporary limits file is not a profile.
$ErrorActionPreference='Stop'
$tool=Join-Path $PSScriptRoot '..\tools\thrust_curve.ps1'
$csv=[IO.Path]::GetTempFileName()
$json=[IO.Path]::GetTempFileName()
$rows=@('pwm_hz,motors,duty_permille,total_thrust_gf,vbat_mv',
        '40000,4,800,90,3900','40000,4,300,30,4000','40000,4,600,60,3950')
function Reject($lines,$message) {
    $lines | Set-Content -LiteralPath $csv -Encoding Ascii
    try { $null=& $tool -Csv $csv -Limits $json }
    catch { if ($_.Exception.Message -notmatch $message) {throw}; return }
    throw "Accepted invalid test: $message"
}
try {
    $rows | Set-Content -LiteralPath $csv -Encoding Ascii
    $limits=@{board='ToyFC-1S-M1FR-M2FL-M3RL-M4RR'; idle=300; ceiling=800;
              cutoff_mv=3100;land_mv=3400;arm_mv=3650;max_mv=4200}
    $limits | ConvertTo-Json | Set-Content -LiteralPath $json -Encoding Ascii
    $r=& $tool -Csv $csv
    if ($r.per_motor_gf -ne 16.25 -or $r.hover_estimate_permille -ne 633 -or $r.candidate) {throw 'Interpolation mismatch'}
    $r=& $tool -Csv $csv -Limits $json
    if ($r.candidate.hover -ne 633 -or $r.candidate.idle -ne 300) {throw 'Candidate mismatch'}
    Reject ($rows -replace '40000,4','40000,1') 'Require 4'
    Reject ($rows -replace '40000,4','24000,4') '40 kHz'
    Reject ($rows -replace '40000,4','60000,4') '40 kHz'
    Reject ($rows -replace '800,90','800,64') 'extrapolation'
    Reject ($rows -replace '800,90','600,90') 'Repeated'
    Reject ($rows -replace '800,90','800,NaN') 'invalid'
    Reject ($rows -replace '3900','3300') 'Loaded voltage'
    Reject ($rows -replace '300,30','310,30') 'Unmeasured'
    Reject ($rows -replace '600,60','600,20') 'non-monotone'
    $limits.arm_mv=$limits.land_mv
    $limits | ConvertTo-Json | Set-Content -LiteralPath $json -Encoding Ascii
    Reject $rows 'Voltage limits'
    'PASS measured data handling: bracket, interpolation, limits and invalid inputs'
} finally {
    [IO.File]::Delete($csv)
    [IO.File]::Delete($json)
}
