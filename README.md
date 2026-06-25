# AI Race Duel — Enhanced Project

## IMPORTANT: Real City Drive V3 Final

If you see no change, you are opening the old extracted folder or the old `/race` page.
Delete the old `AI_Race_Duel_Enhanced` folder, extract this ZIP fresh, then run `OPEN_REAL_CITY_DRIVE_WINDOWS.bat`.

This V3 ZIP makes old `/3d`, `/drive`, and `/realdriving` links redirect to `/real-drive`, so the new mode is harder to miss. The Real Drive page shows `REAL CITY DRIVE · V3 FINAL` at the top.


This Flask project lets you select two AI algorithms, run a virtual race, compare path/traversal metrics, and open a detailed AI concepts analysis page.

## Included pages

- `/` — selection + virtual race dashboard
- `/race` — Three.js 3D race view
- `/real-drive` — upgraded real city driving mode with live AI algorithm switch, live music switch, city/highway/night worlds, race-style cars, traffic, nitro, camera switch, and AI overlay
- `/analysis` — detailed AI concept breakdown
- `/3d` — standalone 3D framework page

## Run on Mac / Linux

```bash
cd AI_Race_Duel_Enhanced
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python app.py
```

Open: `http://127.0.0.1:5000/`

## Run on Windows

```bat
cd AI_Race_Duel_Enhanced
py -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python app.py
```

## Where to customize

- `templates/index.html` — algorithm selection page and grid/virtual race dashboard
- `templates/race.html` — Flask-rendered Three.js 3D race page
- `templates/real_drive.html` — realistic driving-mode page inspired by reel-style highway driving
- `templates/analysis.html` — detailed AI concepts breakdown page
- `templates/3d_race.html` — standalone Three.js 3D framework file
- `app.py` — routes, algorithms, metrics, API responses, AI tutor answers
- `static/` — music/video assets

## Implemented AI concepts

- Agent PEAS model
- Problem formulation: state, action, transition, cost
- Search: BFS, DFS, UCS, A*, Greedy, IDA*, IDDFS
- CSP: backtracking, forward checking, MRV/degree/LCV, min-conflicts
- Adversarial search: minimax, alpha-beta pruning, expectimax
- Heuristic design, admissibility, consistency
- Runtime metrics, node expansion counts, path efficiency
- Constraint explanation and SAT-style intuition
- Hybrid rule/search/probability/decision explanation sections

## New Real City Driving Mode

Open `http://127.0.0.1:5000/real-drive` after running the Flask app. This mode was upgraded for a reel-style city-driving feel.

Features added:

- Live algorithm switch while driving: BFS, DFS, UCS, A*, Greedy, IDA*, CSP, Minimax, Alpha-Beta, Expectimax, etc.
- Each algorithm changes the driving feel: lane assist, traffic reaction, risk level, and max speed.
- Live music switch while driving using the included tracks in `static/`.
- Real city environment with buildings, skyline, street lights, billboards, trees, sidewalks, road markings, traffic cars, and collision warnings.
- Multiple environments: Real City Road, Night Neon City, and Open Highway.
- Race-style canvas car models: Falcon GT, Vortex RS, Thunder X, and Neon Prototype.
- Camera modes: Rear Chase, Cockpit, Cinematic, and Drone.

Controls:

- `W` / Arrow Up = accelerate
- `S` / Arrow Down = brake
- `A` / `D` = steer
- Space = nitro
- `C` = change camera
- `M` = music on/off
- `N` = next music track
- `H` = hide help box
- Double click = reset run
