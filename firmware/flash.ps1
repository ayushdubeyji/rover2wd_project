$ErrorActionPreference = "Stop"

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$Mode = "usb"
$EnvName = "lolin32_lite"
$TargetArg = ""

for ($i = 0; $i -lt $args.Count; $i++) {
    switch ($args[$i]) {
        "--usb" {
            $Mode = "usb"
            if (($i + 1 -lt $args.Count) -and (-not $args[$i + 1].StartsWith("--"))) {
                $TargetArg = $args[$i + 1]
                $i++
            }
        }
        "--ota" {
            $Mode = "ota"
            if (($i + 1 -lt $args.Count) -and (-not $args[$i + 1].StartsWith("--"))) {
                $TargetArg = $args[$i + 1]
                $i++
            }
        }
        "--test-bench" {
            $EnvName = "lolin32_lite_bench"
        }
        default {
            Write-Error "Usage: .\flash.ps1 [--usb [COMx]] [--ota [HOST]] [--test-bench]"
            exit 1
        }
    }
}

$PioExe = "pio"
if (Test-Path "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe") {
    $PioExe = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"
} elseif (Test-Path "C:\Espressif\tools\python\Scripts\pio.exe") {
    $PioExe = "C:\Espressif\tools\python\Scripts\pio.exe"
}

Write-Host "================================================================" -ForegroundColor Yellow
Write-Host " SAFETY REMINDER: Switch the 2S Li-ion battery OFF before" -ForegroundColor Yellow
Write-Host " connecting a USB cable to the WEMOS LOLIN32 Lite!" -ForegroundColor Yellow
Write-Host "================================================================" -ForegroundColor Yellow

if ($Mode -eq "usb") {
    if ($TargetArg -ne "") {
        & $PioExe run -d $ScriptDir -e $EnvName -t upload --upload-port $TargetArg
    } else {
        & $PioExe run -d $ScriptDir -e $EnvName -t upload
    }
} else {
    $OtaHost = if ($TargetArg -ne "") { $TargetArg } else { "rover2wd.local" }
    & $PioExe run -d $ScriptDir -e $EnvName
    $BinPath = Join-Path $ScriptDir ".pio\build\$EnvName\firmware.bin"
    Write-Host "Uploading $BinPath to http://$OtaHost/update ..."
    & curl.exe --fail -F "update=@$BinPath" "http://$OtaHost/update"
    Write-Host ""
}
