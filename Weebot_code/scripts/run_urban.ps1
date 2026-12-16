# Urban wind demo: delivery flight through the city (worlds\urban_wind.wbt).
#   powershell -ExecutionPolicy Bypass -File scripts\run_urban.ps1                       # open Webots and fly (5 m/s from WSW)
#   powershell -ExecutionPolicy Bypass -File scripts\run_urban.ps1 -Wind 8 -From 70      # stronger, headwind on most of the route
#   powershell -ExecutionPolicy Bypass -File scripts\run_urban.ps1 -Record               # film it to recordings\urban_wind.mp4, then quit
# Run from the simulation folder. While it flies (click the 3D view first):
#   W / Q  wind +1 / -1 m/s     E  turn the wind 45 deg     G  gust now
#   C      camera follow on/off  SPACE  emergency landing

param(
    [double]$Wind = 5,
    [double]$From = 250,
    [switch]$Record
)

$root = (Get-Location).Path
$world = Join-Path $root "worlds\urban_wind.wbt"
if (-not (Test-Path $world)) { Write-Error "Run this from the simulation folder (worlds\urban_wind.wbt not found)."; exit 1 }

$candidates = @(
    "$env:LOCALAPPDATA\Programs\Webots\msys64\mingw64\bin\webotsw.exe",
    "C:\Program Files\Webots\msys64\mingw64\bin\webotsw.exe"
)
$exe = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $exe) { Write-Error "Webots not found. Edit `$candidates in this script."; exit 1 }

$env:ICARUS_WIND = "$Wind"
$env:ICARUS_WIND_FROM = "$From"
Remove-Item Env:ICARUS_PLAN -ErrorAction SilentlyContinue   # free run (the delivery mission)

if ($Record) {
    New-Item -ItemType Directory -Force (Join-Path $root "recordings") | Out-Null
    $env:ICARUS_RECORD = "1"
    $env:ICARUS_BATCH = "1"     # quit when the film is saved
    $argList = @("--batch", "--mode=fast", "`"$world`"")
    Start-Process -FilePath $exe -ArgumentList $argList -Wait
    Write-Host "Saved: recordings\urban_wind.mp4"
} else {
    Remove-Item Env:ICARUS_RECORD, Env:ICARUS_BATCH -ErrorAction SilentlyContinue
    Start-Process -FilePath $exe -ArgumentList @("`"$world`"")
    Write-Host "Webots is opening. Press Run (it plays at 2x real time)."
}
