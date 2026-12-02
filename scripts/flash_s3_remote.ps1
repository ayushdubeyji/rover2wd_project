param(
    [string]$Port = "",
    [int]$Baud = 921600,
    [switch]$Compile,
    [switch]$Monitor
)

$ErrorActionPreference = "Stop"

$CliCandidates = @(
    "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe",
    "C:\Users\dell\bin\arduino-cli.exe"
)
$Cli = $CliCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $Cli) {
    $Cmd = Get-Command arduino-cli -ErrorAction SilentlyContinue
    if ($Cmd) { $Cli = $Cmd.Source }
}
if (-not $Cli) {
    throw "arduino-cli.exe not found."
}

$SketchDir = "C:\Users\dell\Desktop\rover\s3_remote"
$Fqbn = "esp32:esp32:esp32s3:PSRAM=opi,FlashMode=qio,FlashSize=16M,CDCOnBoot=cdc"

Write-Host "[S3-REMOTE] Compiling $SketchDir for $Fqbn..."
& $Cli compile --fqbn $Fqbn $SketchDir
if ($LASTEXITCODE -ne 0) {
    throw "arduino-cli compile failed with exit code $LASTEXITCODE"
}

if ($Compile -and (-not $Port)) {
    Write-Host "[S3-REMOTE] Compile-only requested. Done."
    exit 0
}

if (-not $Port) {
    $PortInfo = Get-CimInstance Win32_SerialPort | Where-Object { $_.Description -match "USB|CH340|CP210|JTAG|ESP32" } | Select-Object -First 1
    if ($PortInfo) {
        $Port = $PortInfo.DeviceID
    }
}
if (-not $Port) {
    throw "No serial COM port specified or auto-detected. Re-run with -Port COM14."
}

Write-Host "[S3-REMOTE] Flashing $Port @ $Baud baud..."
& $Cli upload -p $Port --fqbn $Fqbn --upload-field upload.speed=$Baud $SketchDir
if ($LASTEXITCODE -ne 0) {
    throw "arduino-cli upload failed with exit code $LASTEXITCODE"
}

if ($Monitor) {
    Write-Host "[S3-REMOTE] Opening serial monitor on $Port (115200)..."
    & $Cli monitor -p $Port -c baudrate=115200
}
