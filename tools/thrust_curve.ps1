#requires -Version 5.1
# No programmer, motor I/O or firmware build. Only accepts whole-airframe
# measured thrust, all four channels at the SAME actual PWM duty.
[CmdletBinding()]
param(
    [Parameter(Mandatory=$true)][string]$Csv,
    [ValidateRange(1,1000)][decimal]$MassG=65,
    [string]$Limits
)
$ErrorActionPreference='Stop'
$inv=[cultureinfo]::InvariantCulture

function Number([string]$v, [string]$field, [switch]$Whole) {
    $pattern=if ($Whole) {'^[0-9]+$'} else {'^[0-9]+(?:\.[0-9]+)?$'}
    if ($v -notmatch $pattern) { throw "Missing or invalid $field (positive, decimal point only)" }
    $n=[decimal]::Parse($v,$inv)
    if ($n -le 0) {throw "Non-positive $field"}
    return $n
}

$rows=@(Import-Csv -LiteralPath $Csv -Encoding UTF8)
if ($rows.Count -lt 3) {throw 'Need at least 3 measured duty/thrust points, not a voltage-only motor data sheet.'}
$points=foreach ($row in $rows) {
    if ($row.pwm_hz -ne '40000' -or $row.motors -ne '4') {throw 'Require 4 motors and 40 kHz'}
    $d=Number $row.duty_permille 'duty_permille' -Whole
    $v=Number $row.vbat_mv 'vbat_mv' -Whole
    if ($d -gt 1000 -or $v -ge 6600) {throw 'Out of range duty or ADC reading'}
    [pscustomobject]@{duty=$d; thrust=(Number $row.total_thrust_gf 'total_thrust_gf'); mv=$v}
}
$points=@($points | Sort-Object duty)
$hover=$null
for ($i=1; $i -lt $points.Count; $i++) {
    $a=$points[$i-1]; $b=$points[$i]
    if ($b.duty -le $a.duty -or $b.thrust -le $a.thrust) {
        throw 'Repeated duty or non-monotone curve: review measurements'
    }
    if ($a.thrust -lt $MassG -and $b.thrust -ge $MassG) {
        $hover=[decimal]::Round($a.duty+($b.duty-$a.duty)*($MassG-$a.thrust)/($b.thrust-$a.thrust),0)
        $lo=$a.duty; $hi=$b.duty
    }
}
if (!$hover -or $points[-1].thrust -le $MassG) {throw 'No measured bracket and thrust reserve; refusing extrapolation'}
$report=[ordered]@{
    mass_g=$MassG; per_motor_gf=$MassG/4; bracket_permille=@($lo,$hi)
    hover_estimate_permille=$hover; measured_peak_gf=$points[-1].thrust
}
if (!$Limits) {
    [pscustomobject]$report
    return
}
# Idle and ceiling must be explicitly validated by the operator; the
# lowest/highest row is not evidence of start reliability or thermal limits.
$cfg=Get-Content -LiteralPath $Limits -Raw -Encoding UTF8 | ConvertFrom-Json
if ($cfg.board -cne 'ToyFC-1S-M1FR-M2FL-M3RL-M4RR') {throw 'Wrong board'}
$profile=[ordered]@{board=$cfg.board;hover=[int]$hover}
foreach ($key in 'idle','ceiling','cutoff_mv','land_mv','arm_mv','max_mv') {
    $profile[$key]=[int](Number ([string]$cfg.$key) $key -Whole)
}
if (!($profile.cutoff_mv -lt $profile.land_mv -and $profile.land_mv -lt $profile.arm_mv -and
      $profile.arm_mv -lt $profile.max_mv -and $profile.max_mv -lt 6600)) {throw 'Voltage limits inconsistent'}
if ($profile.idle -notin $points.duty -or $profile.ceiling -notin $points.duty -or
    $profile.idle -gt $lo -or $profile.ceiling -lt $hi -or
    $profile.idle -ge $hover -or $hover -ge $profile.ceiling) {throw 'Unmeasured or inconsistent operating interval'}
foreach ($p in $points) {
    if ($p.duty -ge $profile.idle -and $p.duty -le $profile.ceiling -and
        ($p.mv -le $profile.land_mv -or $p.mv -gt $profile.max_mv)) {
        throw 'Loaded voltage outside operating interval'
    }
}
# Review only. Do not write a profile into build or implicitly enable a motor build.
[pscustomobject]@{measurement=[pscustomobject]$report; candidate=[pscustomobject]$profile}
