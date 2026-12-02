param(
    [switch]$Live,
    [switch]$Sim,
    [int]$Port = 8080,
    [string]$RoverIp = "rover2wd.local",
    [switch]$NoBrowser,
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs
)

$ErrorActionPreference = "Stop"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ProjectDir = Split-Path -Parent $ScriptDir
$ServerScript = Join-Path $ProjectDir "dashboard\server.py"

$UseLive = -not $Sim.IsPresent
if ($ExtraArgs) {
    foreach ($a in $ExtraArgs) {
        if ($a -eq "--live") { $UseLive = $true }
        if ($a -eq "--sim") { $UseLive = $false }
        if ($a -eq "--no-browser") { $NoBrowser = $true }
    }
}

$PyArgs = @($ServerScript, "--host", "0.0.0.0", "--port", "$Port", "--rover-ip", $RoverIp)
if (-not $UseLive) {
    $PyArgs += "--sim"
}

$Proc = Start-Process -FilePath "python" -ArgumentList $PyArgs -WorkingDirectory $ProjectDir -PassThru -NoNewWindow

try {
    $Ready = $false
    for ($i = 0; $i -lt 60; $i++) {
        if ($Proc.HasExited) {
            throw "Rover2WD server exited prematurely with code $($Proc.ExitCode)"
        }
        try {
            $Resp = Invoke-WebRequest -Uri "http://127.0.0.1:$Port/api/health" -UseBasicParsing -TimeoutSec 1
            if ($Resp.StatusCode -eq 200) {
                $Ready = $true
                break
            }
        } catch {
            Start-Sleep -Milliseconds 250
        }
    }

    if ($Ready -and (-not $NoBrowser)) {
        Start-Process "http://localhost:$Port" | Out-Null
    }

    Wait-Process -Id $Proc.Id
} finally {
    if ($null -ne $Proc -and (-not $Proc.HasExited)) {
        Stop-Process -Id $Proc.Id -Force -ErrorAction SilentlyContinue
    }
}
