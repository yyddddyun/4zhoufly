[CmdletBinding()]
param(
    [string]$Port = '',
    [int]$Baud = 115200,
    [ValidateRange(0.1, 60)][double]$Seconds = 5,
    [ValidateRange(0, 100)][int]$Throttle = 0,
    [ValidateRange(-100, 100)][int]$Roll = 0,
    [ValidateRange(-100, 100)][int]$Pitch = 0,
    [ValidateRange(-100, 100)][int]$Yaw = 0,
    [switch]$Arm,
    [switch]$DryRun
)

$ErrorActionPreference = 'Stop'
if (-not $DryRun -and [string]::IsNullOrWhiteSpace($Port)) {
    throw 'Specify -Port COMx, or use -DryRun to print example packets.'
}

function Get-RcPacket {
    param(
        [int]$Sequence,
        [int]$ThrottlePercent,
        [int]$RollPercent,
        [int]$PitchPercent,
        [int]$YawPercent,
        [bool]$Armed
    )
    $p = New-Object byte[] 9
    $p[0] = [byte]0xA5
    $p[1] = [byte]0x51
    $p[2] = [byte]($Sequence -band 0xFF)
    $p[3] = [byte]$ThrottlePercent
    $p[4] = [byte]($RollPercent -band 0xFF)
    $p[5] = [byte]($PitchPercent -band 0xFF)
    $p[6] = [byte]($YawPercent -band 0xFF)
    if ($Armed) { $p[7] = [byte]1 } else { $p[7] = [byte]0 }
    [int]$crc = 0
    for ($i = 0; $i -lt 8; $i++) {
        $crc = $crc -bxor [int]$p[$i]
        for ($bit = 0; $bit -lt 8; $bit++) {
            if (($crc -band 0x80) -ne 0) {
                $crc = (($crc -shl 1) -bxor 0x07) -band 0xFF
            } else {
                $crc = ($crc -shl 1) -band 0xFF
            }
        }
    }
    $p[8] = [byte]$crc
    return ,$p
}

function Format-Packet([byte[]]$Packet) {
    return (($Packet | ForEach-Object { '{0:X2}' -f $_ }) -join ' ')
}

if ($DryRun) {
    $seq = 0
    $examples = @(
        @('disarm neutral', 0, 0, 0, 0, $false),
        @('arm request', 0, 0, 0, 0, $true),
        @('target command', $Throttle, $Roll, $Pitch, $Yaw, [bool]$Arm),
        @('disarm neutral', 0, 0, 0, 0, $false)
    )
    foreach ($e in $examples) {
        $pkt = Get-RcPacket -Sequence $seq -ThrottlePercent $e[1] -RollPercent $e[2] `
            -PitchPercent $e[3] -YawPercent $e[4] -Armed $e[5]
        Write-Host ("{0,-16} {1}" -f $e[0], (Format-Packet $pkt))
        $seq++
    }
    exit 0
}

$serial = New-Object System.IO.Ports.SerialPort
$serial.PortName = $Port
$serial.BaudRate = $Baud
$serial.Parity = [System.IO.Ports.Parity]::None
$serial.DataBits = 8
$serial.StopBits = [System.IO.Ports.StopBits]::One
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.ReadTimeout = 10
$serial.WriteTimeout = 200
$script:sequence = 0

function Send-Frames {
    param(
        [double]$DurationSeconds,
        [int]$ThrottlePercent,
        [int]$RollPercent,
        [int]$PitchPercent,
        [int]$YawPercent,
        [bool]$Armed
    )
    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    $count = [int][Math]::Round($DurationSeconds * 50.0)
    $nextSeconds = 0.0
    for ($i = 0; $i -lt $count; $i++) {
        $pkt = Get-RcPacket -Sequence $script:sequence -ThrottlePercent $ThrottlePercent `
            -RollPercent $RollPercent -PitchPercent $PitchPercent `
            -YawPercent $YawPercent -Armed $Armed
        $script:sequence = ($script:sequence + 1) -band 0xFF
        try { $serial.DiscardInBuffer() } catch { }
        $serial.Write($pkt, 0, $pkt.Length)
        $nextSeconds += 0.02
        $delayMs = [int](($nextSeconds - $watch.Elapsed.TotalSeconds) * 1000.0)
        if ($delayMs -gt 0) {
            Start-Sleep -Milliseconds $delayMs
        }
    }
}

try {
    $serial.Open()
    Write-Host "Opened $Port at $Baud 8N1; sending at about 50 Hz."
    # First establish a disarmed neutral baseline, so an old command cannot linger.
    Send-Frames -DurationSeconds 0.30 -ThrottlePercent 0 -RollPercent 0 `
        -PitchPercent 0 -YawPercent 0 -Armed $false
    if ($Arm) {
        # The flight controller requires one second of fresh neutral armed frames.
        Write-Host 'Arming: hold sticks neutral for 1.2 s (motors stay at zero throttle).'
        Send-Frames -DurationSeconds 1.20 -ThrottlePercent 0 -RollPercent 0 `
            -PitchPercent 0 -YawPercent 0 -Armed $true
    }
    Write-Host ("Command: throttle={0} roll={1} pitch={2} yaw={3} armed={4} for {5} s" -f `
        $Throttle, $Roll, $Pitch, $Yaw, [bool]$Arm, $Seconds)
    Send-Frames -DurationSeconds $Seconds -ThrottlePercent $Throttle `
        -RollPercent $Roll -PitchPercent $Pitch -YawPercent $Yaw -Armed ([bool]$Arm)
} finally {
    if ($serial.IsOpen) {
        try {
            # Best-effort final disarm frames, then close the port.
            Send-Frames -DurationSeconds 0.20 -ThrottlePercent 0 -RollPercent 0 `
                -PitchPercent 0 -YawPercent 0 -Armed $false
        } catch { }
        $serial.Close()
    }
    $serial.Dispose()
}
Write-Host 'Done. Disarm frames were sent.'

