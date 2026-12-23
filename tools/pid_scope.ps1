[CmdletBinding()]
param([ValidateSet('roll','pitch','yaw','vz')][string]$Axis='roll')
$ErrorActionPreference='Stop'
$root=Split-Path $PSScriptRoot -Parent
$axisId=@('roll','pitch','yaw','vz').IndexOf($Axis.ToLowerInvariant())
$sn='53FF6D064883525627521587'
$cli=Join-Path $env:ProgramFiles 'STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe'
$sw=@('-c','port=SWD',"sn=$sn",'freq=1000','mode=HOTPLUG')
$map=Get-Content -LiteralPath "$root\build\toyfc.map" -Raw
if ($map -notmatch '(?m)^\s*g_pid_scope\s+0x([a-f0-9]+)\s+Data\s+12848\s+cascade\.o') {
    throw 'Build the locked PID scope image first, not the motor check image.'
}
$addr=[Convert]::ToUInt32($Matches[1],16)
if ($addr -lt 0x20000000 -or $addr+12848 -gt 0x20004000 -or $addr%4) {throw 'Invalid RAM map'}
$src=Get-Content -Raw -LiteralPath "$root\src\pid_tuning.h"
$outer=@('attitude_p','attitude_p','yaw_p','height_p')[$axisId]
if ($src -notmatch "(?m)^\s*static const float $outer\s*=\s*([^;]+);") {throw "Missing $outer"}
$g=@($Matches[1])
if ($src -notmatch "(?m)^\s*static const Gains $($Axis)_pid\s*=\s*\{([^}]+)\};") {throw 'Missing gains'}
$g+=@($Matches[1].Split(','))
if ($g.Count -ne 6) {throw 'Expected kp,ki,kd,tau_s,i_limit'}
$limits=@(20,5,5,1,1,1)
$data=@($axisId)
for ($i=0;$i -lt 6;$i++) {
    $v=$g[$i].Trim() -replace 'f$',''
    if ($v -notmatch '^(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?$') {throw "Expected a non-negative float: $v"}
    $v=[single]::Parse($v,[cultureinfo]::InvariantCulture)
    if ($v -gt $limits[$i]) {throw "Value outside capture limits: $v"}
    $data+=[BitConverter]::ToUInt32([BitConverter]::GetBytes($v),0)
}
function Read-Scope([int]$Length) {
    $tmp=Join-Path ([IO.Path]::GetTempPath()) ("scope-{0}.bin" -f [guid]::NewGuid())
    try {
        $log=& $cli @sw -u ('0x{0:X8}' -f $addr) $Length $tmp 2>&1
        if ($LASTEXITCODE) {throw "SWD read failed: $log"}
        $b=[IO.File]::ReadAllBytes($tmp)
        if ($b.Length -ne $Length -or [BitConverter]::ToUInt32($b,0) -ne 0x50494431) {throw 'PID scope missing; check matching firmware/map'}
        return ,$b
    } finally { [IO.File]::Delete($tmp) }
}
$s=& "$PSScriptRoot\read_stlink.ps1" -Serial $sn -CheckMotorLock -PassThru
if ($s.drive_live -ne 0 -or $s.safety -ne 'LOCKED' -or $s.rc_keys -or !$s.control_valid -or
    $s.vbat_status -ne 1 -or $s.vbat_mv -gt 50 -or $s.vbat_raw -gt 32) {
    throw 'Requires motor-disabled firmware, released keys, valid sensors, battery disconnected.'
}
$header=Read-Scope 48
if ([BitConverter]::ToUInt32($header,8) -eq 1) {throw 'Another capture in progress'}
$token=Get-Random -Minimum 1 -Maximum 2147483647
if ($token -eq [BitConverter]::ToUInt32($header,4)) {throw 'Retry capture'}
$words=@($data | ForEach-Object {'0x{0:X8}' -f $_})
Write-Host "$Axis   $outer=$($g[0])   PID=$($g[1..3] -join ',')"
Write-Host 'Hold still. Recording starts in 2 seconds. Move only after GO.'
Start-Sleep -Seconds 2
$log=& $cli @sw -w32 ('0x{0:X8}' -f ($addr+16)) @words -w32 ('0x{0:X8}' -f ($addr+44)) ('0x{0:X8}' -f $token) 2>&1
if ($LASTEXITCODE) {throw "Scope request failed: $log"}
Write-Host "GO: $Axis  (1.6 s)" -ForegroundColor Green
Start-Sleep -Milliseconds 1750
$b=Read-Scope 12848
$state=[BitConverter]::ToUInt32($b,8)
$count=[BitConverter]::ToUInt32($b,12)
if ([BitConverter]::ToUInt32($b,4) -ne $token -or [BitConverter]::ToUInt32($b,44) -ne $token -or $state -ne 2 -or $count -ne 400) {
    throw "Incomplete capture: state=$state count=$count (3=bad gains, 4=lock/sensor/timing)"
}
for ($i=0;$i -lt 7;$i++) {
    if ([BitConverter]::ToUInt32($b,16+4*$i) -ne $data[$i]) {throw 'Request readback mismatch'}
}
$rows=for ($i=0;$i -lt 400;$i++) {
    $offset=48+32*$i
    $us=[BitConverter]::ToUInt32($b,$offset)
    if (($i -eq 0 -and $us) -or ($i -gt 0 -and ($us -le $prev -or $us-$prev -gt 12000))) {throw 'Bad timestamps'}
    $prev=$us
    $row=[ordered]@{axis=$Axis;ms=$us/1000.0}
    foreach ($key in 'target','measured','error','P','I','D','output') {
        $offset+=4
        $f=[BitConverter]::ToSingle($b,$offset)
        if ([single]::IsNaN($f) -or [single]::IsInfinity($f)) {throw 'Invalid scope row'}
        $row[$key]=$f
    }
    [pscustomobject]$row
}
$rows | Export-Csv "$root\build\pid.csv" -NoTypeInformation -Encoding UTF8
$hz=399000000.0/$prev
$peak=($rows | ForEach-Object {[math]::Abs($_.output)} | Measure-Object -Maximum).Maximum
'400 samples at {0:F1} Hz, peak |output| {1:F5}. No actuator output.' -f $hz,$peak
$inv=[cultureinfo]::InvariantCulture
$svg=[Collections.Generic.List[string]]::new()
$svg.Add('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 670" width="1120" height="670" font-family="Segoe UI, sans-serif" fill="#e3eef7"><rect width="1120" height="670" rx="16" fill="#101d2a"/>')
$svg.Add(('<text x="45" y="49" font-size="26" font-weight="600">ToyFC  /  {0}     &#183;     {1:F1} Hz</text><text x="1075" y="47" text-anchor="end" font-size="16" fill="#6ee7bf">ST-LINK    /    MOTORS DISABLED</text>' -f $Axis.ToUpperInvariant(),$hz))
$svg.Add(('<text x="45" y="82" font-size="16" fill="#b2c8db">Outer {0}     &#183;     Kp {1}     Ki {2}     Kd {3}     &#183;     D filter {4} s     I limit {5}</text>' -f ($g | ForEach-Object { $_.Trim() -replace 'f$','' })))
$unit=if ($axisId -eq 3) {'m/s'} else {'deg/s'}
function Plot([int]$y,[string]$label,[string[]]$names,[string[]]$colors) {
    $max=0.00001
    foreach ($k in $names) {
        foreach ($row in $rows) { $max=[math]::Max([double]$max,[math]::Abs([double]$row.$k)) }
    }
    $max=[math]::Ceiling($max*100000)/100000
    $svg.Add(('<text x="45" y="{0}" font-size="18">{1}</text>' -f ($y-18),$label))
    foreach ($sign in -1,0,1) {
        $yy=$y+92-$sign*90
        $svg.Add(('<path stroke="#354a5c" d="M115 {0}h960"/><text x="103" y="{1}" text-anchor="end" font-size="14">{2:0.#####}</text>' -f $yy,($yy+5),($sign*$max)))
    }
    for ($j=0;$j -lt $names.Count;$j++) {
        $k=$names[$j]
        $points=foreach ($row in $rows) {
            $x=115+960.0*$row.ms/$rows[-1].ms
            $v=$y+92-90.0*$row.$k/$max
            $x.ToString('F1',$inv)+','+$v.ToString('F2',$inv)
        }
        $svg.Add(('<text x="{0}" y="{1}" font-size="16" fill="{2}">{3}</text><polyline fill="none" stroke="{2}" stroke-width="1.6" points="{4}"/>' -f (640+110*$j),($y-18),$colors[$j],$k,($points -join ' ')))
    }
    foreach ($j in 0..4) {
        $svg.Add(('<text x="{0}" y="{1}" text-anchor="middle" fill="#a5bdd0" font-size="14">{2:F0} ms</text>' -f (115+$j*240),($y+207),($rows[-1].ms*$j/4)))
    }
}
Plot 146 "Target vs measured  /  $unit" @('target','measured') @('#ffc670','#60d3e7')
Plot 421 'PID terms  /  normalized' @('P','I','D','output') @('#60d3e7','#bda7ff','#ffab76','#65edb4')
$svg.Add('</svg>')
[IO.File]::WriteAllLines("$root\build\pid.svg",$svg,[Text.UTF8Encoding]::new($false))
Write-Host "Open $root\build\pid.svg or build\pid.csv"
