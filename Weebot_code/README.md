# Simulation

A self-contained Webots R2025a project. Run every command from this folder.

| Environment | World | Controller | Launcher |
|---|---|---|---|
| Forest: delivery mission and landing trials | `worlds/icarus_demo.wbt` | `controllers/drone_test2` | `scripts/run_trials.ps1` |
| Urban: delivery in gusty wind | `worlds/urban_wind.wbt` (generated) | `controllers/urban_flight` | `scripts/run_urban.ps1` |

```powershell
powershell -ExecutionPolicy Bypass -File setup\setup_windows.ps1        # tools + Python packages
# build both controllers: see ../docs/installation.md (step 3)
powershell -ExecutionPolicy Bypass -File scripts\run_trials.ps1 -Reset   # forest trials, headless
py -3.12 scripts\analyze_trials.py logs\trials.csv                      # score them
powershell -ExecutionPolicy Bypass -File scripts\run_urban.ps1          # urban mission
```

Click the 3D view first, then use these keys:

| Key | Action | World |
|---|---|---|
| `Space` | Emergency landing | Both |
| `C` | Toggle the follow camera | Both |
| `W` / `Q` | Wind +1 / −1 m/s | Urban |
| `E` | Rotate the wind 45° | Urban |
| `G` | Trigger a gust | Urban |

| Folder | Contents |
|---|---|
| `worlds/` | World files and their Webots layout files (`.wbproj`) |
| `controllers/` | Controller source and Webots Makefiles (binaries aren't committed) |
| `scripts/` | Trial planning, batch running, scoring, video assembly, urban world generator |
| `logs/` | Trial plans (committed) and results (generated); `examples/` holds a recorded run |
| `recordings/`, `video/` | Generated recordings and demo video (git-ignored) |
| `setup/` | Windows setup script |
| `requirements.txt` | Python packages for the scripts |

Documentation:
- [Architecture](../docs/architecture.md): control loop, planner, wind model, trial pipeline
- [Installation](../docs/installation.md): requirements, building the controllers, troubleshooting
- [Usage](../docs/usage.md): demos, trials, filming, scenarios, debugging
- [Testing](../docs/testing.md): evaluation method and results
- [Reference](../docs/reference.md): script options, environment variables, CSV formats, tunables
- [Controller notes](../docs/controller-notes.md): tuning history and test results
