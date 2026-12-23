# Synthetic snapshots only. No programmer or physical board.
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot '..\tools\read_stlink.ps1')
function Reject-Snapshot([byte[]]$Bytes) {
    try { $null = ConvertFrom-BenchSnapshot $Bytes }
    catch { return }
    throw 'Unexpected acceptance of a damaged SWD snapshot'
}
$data = New-Object byte[] 364
[BitConverter]::GetBytes([uint32]7).CopyTo($data,0)
[BitConverter]::GetBytes([uint32]0x54464306).CopyTo($data,4)
[BitConverter]::GetBytes([uint32]7).CopyTo($data,360)
[BitConverter]::GetBytes([uint32]4092).CopyTo($data,300)
[BitConverter]::GetBytes([uint32]2).CopyTo($data,304)
$s = ConvertFrom-BenchSnapshot $data
if ($s.safety -ne 'LOCKED' -or $s.vbat_mv -ne 4092 -or $s.vbat_state -ne 'MEASURED' -or
    $s.mix_scale -ne 0) { throw 'Snapshot layout mismatch' }
'PASS SWD: battery and zero allocation in locked snapshot'
[BitConverter]::GetBytes([single]0.5).CopyTo($data,328)
Reject-Snapshot $data
[BitConverter]::GetBytes([uint32]2).CopyTo($data,284)
[BitConverter]::GetBytes([uint32]2).CopyTo($data,232)
for ($i=0;$i -lt 4;$i++) {
    [BitConverter]::GetBytes([single](($i-2)*0.25)).CopyTo($data,(312+4*$i))
}
$s = ConvertFrom-BenchSnapshot $data
if ($s.safety -ne 'BENCH_ARMED' -or $s.rc_mode -ne 'ACTIVE' -or $s.mix_scale -ne 0.5 -or
    $s.mix_m1 -ne -0.5 -or $s.mix_m2 -ne -0.25 -or $s.mix_m3 -ne 0 -or $s.mix_m4 -ne 0.25) {
    throw 'Incorrect signed allocation layout'
}
'PASS SWD: four signed corrections, scale and lock consistency'
$data[344] = 20
Reject-Snapshot $data
$data[332] = 1
$data[336] = 4
$s = ConvertFrom-BenchSnapshot $data
if ($s.drive_mode -ne 'TRACK' -or $s.drive_m1 -ne 20) { throw 'Drive layout mismatch' }
'PASS SWD: distinguish disabled output and physical channel requests'
$data[332] = 3
$s = ConvertFrom-BenchSnapshot $data
if ($s.drive_build -ne 'MANUAL STABILIZED' -or $s.drive_mode -ne 'TRACK') { throw 'Manual mode missing' }
$data[336] = 6
$s = ConvertFrom-BenchSnapshot $data
if ($s.drive_mode -ne 'ALT_HOLD') { throw 'ALT_HOLD missing' }
$data[332] = 2
Reject-Snapshot $data
$data[336] = 7
Reject-Snapshot $data
$data[332] = 3
Reject-Snapshot $data
foreach ($i in 344,348,352,356) { $data[$i] = 50 }
if ((ConvertFrom-BenchSnapshot $data).drive_mode -ne 'ARMED_IDLE') { throw 'ARMED_IDLE missing' }
foreach ($i in 344,348,352,356) { $data[$i] = 101 }
Reject-Snapshot $data
foreach ($i in 344,348,352,356) { $data[$i] = 0 }
'PASS SWD: reject mismatched, excessive and non-manual idle commands'
$data[336] = 4
'PASS SWD: ALT_HOLD only on stabilized manual firmware'
$data[332] = 4
Reject-Snapshot $data
$data[336] = 2
$s = ConvertFrom-BenchSnapshot $data
if ($s.drive_mode -ne 'ARMED' -or $s.safety -ne 'ARMED' -or $s.vbat_state -ne 'DISABLED') {
    throw 'Manual 3-state layout mismatch'
}
$data[340] = 3
Reject-Snapshot $data
$data[340] = 0
$data[336] = 0
Reject-Snapshot $data
$data[336] = 4
'PASS SWD: manual 3-state command, no battery or legacy phases'
$data[332] = 1
$data[360] = 8
Reject-Snapshot $data
$data[360] = 7
$data[4] = 5
Reject-Snapshot $data
$data[4] = 6
[BitConverter]::GetBytes([single]::NaN).CopyTo($data,312)
Reject-Snapshot $data
'PASS SWD: reject torn, obsolete and non-finite samples'

. (Join-Path $PSScriptRoot '..\tools\read_stops.ps1')
$page=New-Object byte[] 260
if (@(ConvertFrom-StopHistory $page).Count) { throw 'Empty RAM produced stop records' }
$words=[uint16[]]@(21574,1,5,3,3700,2,60,10,50,0,50,50,50,50,6,3,3320,500,4150,3200,3450,5,3390,3380,3370,3360,3350,3340,3330,3320,64873,0xa55a)
$page[0]=1
[Buffer]::BlockCopy($words,0,$page,4,64)
$events=@(ConvertFrom-StopHistory $page)
if ($events.Count -ne 1 -or $events[0].event -ne 1 -or $events[0].land_from -ne 'ALT_HOLD' -or
    $events[0].stop_reason -ne 'LOW' -or $events[0].land_mv -ne 3320 -or $events[0].stop_mv -ne 3700 -or
    $events[0].window_mv_oldest_first -ne '3390,3380,3370,3360,3350,3340,3330,3320') {
    throw 'Invalid stop log decode'
}
$page[67]=255
if (@(ConvertFrom-StopHistory $page 3>$null).Count) { throw 'Missing commit accepted' }
$page[67]=165
$page[12]=0
if (@(ConvertFrom-StopHistory $page 3>$null).Count) { throw 'Bad CRC accepted' }
foreach ($offset in 4,68,132,196) {[Buffer]::BlockCopy($words,0,$page,$offset,64)}
$page[0]=5
$events=@(ConvertFrom-StopHistory $page)
if (($events.event -join ',') -ne '2,3,4,5') {throw 'Incorrect ring order'}
'PASS SWD: RAM history separates low trigger and rebound, detects damage and orders four stops'
