# Run the whole trial plan in Webots with no window interaction.
#   powershell -ExecutionPolicy Bypass -File scripts\run_trials.ps1            # all 10 trials, fast, minimized window
#   powershell -ExecutionPolicy Bypass -File scripts\run_trials.ps1 -Showcase  # 4 filmed landing trials + the delivery mission, opens the Webots window
#   add -Reset to start the plan again from trial 1 (also clears the old results file)
# Run from the simulation folder.

param(
    [switch]$Showcase,
    [switch]$Reset
)

$root = (Get-Location).Path
$world = Join-Path $root "worlds\icarus_demo.wbt"
if (-not (Test-Path $world)) { Write-Error "Run this from the simulation folder (worlds\icarus_demo.wbt not found)."; exit 1 }

# Find Webots
$candidates = @(
    "$env:LOCALAPPDATA\Programs\Webots\msys64\mingw64\bin\webotsw.exe",
    "$env:LOCALAPPDATA\Programs\Webots\msys64\mingw64\bin\webots.exe",
    "C:\Program Files\Webots\msys64\mingw64\bin\webotsw.exe",
    "C:\Program Files\Webots\msys64\mingw64\bin\webots.exe"
)
$exe = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $exe) {
    $cmd = Get-Command webotsw, webots -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($cmd) { $exe = $cmd.Source }
}
if (-not $exe) { Write-Error "Webots not found. Run the find commands from the setup notes and edit `$candidates in this script."; exit 1 }
Write-Host "Using Webots: $exe"

$plan = if ($Showcase) { "trial_plan_showcase.csv" } else { "trial_plan.csv" }
if (-not (Test-Path (Join-Path $root "logs\$plan"))) { py -3.12 scripts\make_trial_plan.py }

if ($Reset) {
    Remove-Item (Join-Path $root "logs\$plan.counter"), (Join-Path $root "logs\$plan.retry") -ErrorAction SilentlyContinue
    $res = if ($Showcase) { "logs\$plan.results.csv" } else { "logs\trials.csv" }
    Remove-Item (Join-Path $root $res) -ErrorAction SilentlyContinue
}

$env:ICARUS_PLAN = $plan
$env:ICARUS_BATCH = "1"

if ($Showcase) {
    # Needs the 3D view for filming, so no --no-rendering. It quits when the plan is done.
    $argList = @("--batch", "--mode=fast", "`"$world`"")
} else {
    # Minimized but rendered: with --no-rendering, Webots R2025a can hang instead of quitting at the end.
    $argList = @("--batch", "--mode=fast", "--minimize", "`"$world`"")
}
Start-Process -FilePath $exe -ArgumentList $argList -Wait
Write-Host "Done. Results: logs\trials.csv  (score them with: py -3.12 scripts\analyze_trials.py logs\trials.csv)"
