$ErrorActionPreference = "Stop"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ProjectDir = Split-Path -Parent $ScriptDir
$LauncherBat = Join-Path $ScriptDir "launch_rover_station.bat"
$IconPath = Join-Path $ProjectDir "dashboard\assets\rover_icon.ico"
$DesktopPath = [Environment]::GetFolderPath("Desktop")
$ShortcutPath = Join-Path $DesktopPath "Rover2WD Control.lnk"

$WshShell = New-Object -ComObject WScript.Shell
$Shortcut = $WshShell.CreateShortcut($ShortcutPath)
$Shortcut.TargetPath = $LauncherBat
$Shortcut.WorkingDirectory = $ProjectDir
$Shortcut.Description = "Launch Rover2WD Control Station"
$Shortcut.IconLocation = "$IconPath,0"
$Shortcut.Save()
Write-Output "Created shortcut: $ShortcutPath"
