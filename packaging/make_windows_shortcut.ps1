# Put a "Spray Stage" shortcut on the Desktop.
#
#     .\packaging\make_windows_shortcut.ps1
#
# Safe to run again: it overwrites the shortcut it made last time.
#
# A shortcut rather than a packaged .exe on purpose. The shortcut runs the
# code where it sits, so a git pull takes effect the next time you
# double-click. An .exe freezes whatever the code was on the day it was
# built, and on a program that changes most weeks that is a trap: it keeps
# working, it just stops being the program you edited.
#
# pythonw.exe rather than python.exe, so no console window sits behind the
# GUI. The cost is that a crash before the window appears leaves nothing to
# read - when that happens, run .\run.bat from PowerShell instead, which
# keeps its console and shows the traceback.

$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$pyw  = Join-Path $root ".venv\Scripts\pythonw.exe"

if (-not (Test-Path $pyw)) {
    Write-Host "No virtualenv here yet."
    Write-Host "Run .\run.bat once to build it, then run this again."
    exit 1
}

$link = Join-Path ([Environment]::GetFolderPath("Desktop")) "Spray Stage.lnk"

$shell = New-Object -ComObject WScript.Shell
$sc = $shell.CreateShortcut($link)
$sc.TargetPath       = $pyw
$sc.Arguments        = "-m spray_stage.spray_gui"
$sc.WorkingDirectory = $root
$sc.Description      = "Spray coater control"
$sc.WindowStyle      = 1
$sc.Save()

Write-Host "Created: $link"
Write-Host "Runs:    pythonw -m spray_stage.spray_gui"
Write-Host "In:      $root"
