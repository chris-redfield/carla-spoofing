# QUICKSTART — from a fresh machine to a running spoofing sim

This gets you from **nothing** to a live CARLA simulation with the flying drone,
running V2X spoofing attacks, in a handful of `make` commands. No prior knowledge
of the project is assumed.

> **What this is:** autonomous-vehicle cybersecurity **research in simulation**.
> An attacker broadcasts *fake* cooperative-perception messages to its neighbours
> — a phantom car, or a real object erased. In the headline scenario a **drone
> impersonating a Road Side Unit** erases an oncoming car, and the victim
> overtakes into it. Everything runs in Docker for reproducibility. See
> [README.md](README.md) for the concepts.

---

## What's new — the control panel

You can now configure and run everything from **a window** instead of typing
`make` commands for each scenario:

```bash
sudo apt install -y python3-tk     # once: Tk for your system Python
make panel
```

![The control panel: Tests tab with the Do-Not-Pass scenario and its latest result](docs/img/panel_tests.png)

- **Two tabs:** **Tests** to configure and run, **Setup** to check and install.
  In **Tests**, a drop-down picks the scenario (Do-Not-Pass, Left Turn, VRU
  Crossing, Spoof): choose *mock* or *carla*, the run (`honest` / `spoofed` /
  `both`) and the parameters, press **▶ Run**, and read the verdict in the window.
- **A Setup tab** that checks your installation (✔ / ⚠ / ✖ per item, plus
  functional tests) and installs what is missing: download CarlaAir, extract it,
  build the Docker image, the NVIDIA toolkit.
- **Seven languages**, English by default: Português, Español, 中文, Deutsch,
  Français and हिन्दी, switchable on the fly.
- **Resizable sections**: drag the dividers between the Tests/Setup area, the
  latest result and the console; the layout and window size are remembered.

The terminal workflow below still works exactly as before. Full guide:
[The control panel](#the-control-panel-optional-window).

---

## 0. Prerequisites (install these first)

You need a **Linux machine (Ubuntu 22.04 recommended) with an NVIDIA GPU**
(needs **~4 GB of free VRAM**; an 8 GB card is plenty — lower it with `QUALITY=Low` on smaller GPUs).
The project runs in Docker, but a few things must exist on the host first —
the project does **not** install these for you:

```bash
# tools
sudo apt update && sudo apt install -y git make curl

# Docker Engine + Compose plugin  (https://docs.docker.com/engine/install/ubuntu/)
# ...then let your user run docker without sudo:
sudo usermod -aG docker $USER && newgrp docker   # (or log out/in)

# NVIDIA GPU driver — must already work:
nvidia-smi        # should print your GPU. If not, install the driver first.
```

You do **not** need to install Python, CARLA, or Unreal Engine — they live inside
the container / the downloaded binary.

The optional control panel (see [What's new](#whats-new--the-control-panel)) runs
on the host and needs Tk for your system Python: `sudo apt install -y python3-tk`.
Its **Setup** tab can also install most of the rest for you.

**Check everything at once:**
```bash
git clone <this-repo> carla-spoofing && cd carla-spoofing
make doctor
```
`make doctor` prints a PASS/WARN/FAIL list for git, make, Docker, the GPU driver,
the container toolkit, disk space (~25 GB needed), and your display. Fix any
**FAIL** before continuing; **WARN**s for the toolkit and the binary are resolved
by the next two steps.

---

## 1. One-time host setup (GPU access for containers)

```bash
make toolkit
```
Installs the **NVIDIA Container Toolkit** (needs your sudo password) so containers
can use the GPU, and restarts Docker. This is the one host-level piece that can't
live in an image. Run it once per machine.

---

## 2. Fetch CarlaAir + build the image

```bash
make setup
```
This **downloads the CarlaAir binary (6.85 GB, resumable)**, unpacks it into
`vendor/`, and builds the Docker image. First run takes a while (download +
~10 min build). It's safe to re-run — finished steps are skipped.

> CarlaAir = CARLA 0.9.16 + Unreal Engine 4.26 with an integrated AirSim flying
> drone. (The newest CARLA has no drone, which is why this version is used.)

---

## 3. Start the simulator

```bash
make up
```
Opens the **CarlaAir window on your desktop** with the map (Town01, where the
do-not-pass scenario lives — `MAP=Town10HD make up` for the city instead), ~10
vehicles + pedestrians of traffic, and the drone. Leave this terminal running —
it's the live simulator (CARLA on port 2000, drone/AirSim on 41451).

- **Fly the drone:** `W A S D` move, **mouse** look, **scroll** speed, `N` weather,
  `H` help, `Tab` release the mouse. The drone auto-takes-off to a stable hover
  on spawn (it won't fall).
- **No graphical desktop?** (a remote server) use `make headless` instead — same
  sim, no window.
- The red **REC** icon in the corner is CarlaAir's built-in screen recorder
  (toggle `F`); it's unrelated to our data.

---

## 4. Watch the attack cause a crash (in a second terminal)

```bash
cd carla-spoofing
make do-not-pass
```

The **Do-Not-Pass Warning** scenario, and the clearest thing to look at first. A
drone hovering at the roadside impersonates an RSU and deletes the oncoming car
from what it reports. The victim's overtaking assistant, reasoning correctly over
a poisoned world model, concludes the road is clear.

It runs **twice**, and the comparison is the point:

| | what you see |
|---|---|
| **honest** | the ego waits behind the slow lead while the oncoming car passes, *then* overtakes safely |
| **spoofed** | the ego pulls out almost immediately and hits the oncoming car head-on |

Nothing differs between the two runs but the messages — the ego is driven by its
own controller, with no scripted steering anywhere. After the crash the scene is
held on screen for a few seconds before the vehicles are cleared.

```bash
make do-not-pass RUN=spoofed   # just the crash
make do-not-pass RUN=honest    # just the safe baseline
make do-not-pass-mock          # the same closed loop with no simulator at all
```

Results land in `out/do_not_pass/`:

| File | What it is |
|---|---|
| `comparison.json` | the verdict — `attack_caused_collision`, `attack_caused_unsafe_overtake` |
| `<run>/do_not_pass_decisions.csv` | one row per decision: what the ego concluded, what it *would* have concluded from the honest messages, and the ground truth |
| `<run>/messages.csv` | who transmitted what, which station id they **claimed**, and what was deleted |

Full walkthrough with diagrams: [docs/do_not_pass_spoofing.md](docs/do_not_pass_spoofing.md).

---

## 5. The same attack at a crossroads (Left Turn Assist)

The second scenario, and the second whitepaper use case. Same attacker — a drone
impersonating an RSU — against a different safety application. This one needs
**Town10HD**, so the simulator has to be started on that map:

```bash
make up MAP=Town10HD     # terminal 1 — note the map
make left-turn           # terminal 2
```

If the simulator is already running on another map, `make left-turn` stops and
tells you so rather than reloading it — that reload is unreliable in this build
and would restart your sim as a side effect. Do `make down` first.

A car waits at the line to make a **permissive left turn**: it has a green ball,
so it is allowed to go, and the only question is whether the junction is clear.
A building on the corner hides the cross street, so it cannot answer that
question itself and has to trust what the RSU tells it. The drone deletes the
crossing vehicle from that report.

| | what you see |
|---|---|
| **honest** | the car waits at the line until the crossing vehicle has gone through, then turns |
| **spoofed** | the car turns the moment it reaches the line, into a vehicle it has been told is not there |

Both runs reach the line at the same moment — only the waiting differs, so the
comparison isolates the messages and nothing else.

```bash
make left-turn RUN=spoofed   # just the crash
make left-turn RUN=honest    # just the safe baseline
make left-turn-mock          # no simulator at all — and no Town10HD needed
```

Results land in `out/left_turn/`, same shape as above, with
`<run>/left_turn_decisions.csv` in place of the do-not-pass one.

> **Note:** this scenario is verified end to end in the mock backend; the
> Town10HD geometry has not yet been checked against the live map.

Full walkthrough with diagrams: [docs/left_turn_spoofing.md](docs/left_turn_spoofing.md).

---

## 6. Watch the same attack cause a pedestrian/cyclist collision

```bash
cd carla-spoofing
make vru-warning
```

The **VRU Crossing Warning** scenario: the ego is about to cross an intersection
while a cyclist and a pedestrian approach from the blind side street. Here the
drone impersonates the RSU and erases *both* of them from what it reports, so
the ego's crossing assistant concludes nobody is coming.

It runs **twice**, and the comparison is the point:

| | what you see |
|---|---|
| **honest** | the ego brakes to a full stop, waits for the cyclist and pedestrian to cross, then goes |
| **spoofed** | the ego never gets the warning and drives straight through, hitting the cyclist |

Nothing differs between the two runs but the messages — same as the do-not-pass
scenario, the ego is driven only by its own controller reacting to the messages
it receives.

```bash
make vru-warning RUN=spoofed   # just the crash
make vru-warning RUN=honest    # just the safe baseline
make vru-warning-mock          # the same closed loop with no simulator at all
```

Results land in `out/vru_warning/`:

| File | What it is |
|---|---|
| `comparison.json` | the verdict — `attack_caused_collision`, `attack_caused_unsafe_crossing` |
| `<run>/vru_crossing_decisions.csv` | one row per decision: what the ego concluded, what it *would* have concluded from the honest messages, and the ground truth |
| `<run>/messages.csv` | who transmitted what, which station id they **claimed**, and what was deleted |

---

## 7. Run the multi-vehicle spoofing attack

```bash
cd carla-spoofing
make spoof                          # phantom-car injection (default: 60 s @ 1 Hz)
make spoof ATTACK=remove_object     # erase a real object
make spoof DURATION=30 RATE=2       # 30 s, each vehicle emits twice per second
```
By default the attack runs for **~60 seconds** with **every vehicle broadcasting
once per second** — the attacker's message spoofed, the rest honest — so the
command blocks for about a minute. Tune with `DURATION=` (seconds) and `RATE=`
(Hz per vehicle). With ~10 vehicles that is ~600 messages (60 spoofed). Results
land in `out/`:

| File | What it is |
|---|---|
| `out/messages.csv` | **Human-readable.** One row per perceived object per message. Filter `message_kind = spoofed` or `spoof_flag != REAL` to see exactly what the attacker faked (`INJECTED` / `REMOVED`). |
| `out/v2x_packets.jsonl` | The V2X packets, one JSON per line — the hand-off consumed later by OMNeT++. |
| `out/run_summary.json` | Per-run summary (senders, what was spoofed). |

Open `out/messages.csv` in any spreadsheet to see the attack.

---

## The control panel (optional window)

```bash
sudo apt install -y python3-tk     # once
make panel
```
`make panel` runs on the host with your system `python3`. The scenarios and the
simulator still run in Docker, exactly as with `make`, so everything below
produces the same results as steps 3–7.

### A tour of the window

![The control panel, Tests tab](docs/img/panel_tests.png)

| Where | What it does |
|---|---|
| Top strip | Simulator status on the left; **Reset layout** and the **Language** picker on the right |
| **Tests** / **Setup** tabs | **Tests** is where you run scenarios; **Setup** checks and installs (see below) |
| Simulator bar (inside **Tests**) | Pick the **Map**, tick **No window** (headless) and/or **Background traffic**, then **Start** / **Stop**. **Logs** follows the simulator logs; **System** runs `make doctor` |
| Scenario drop-down (inside **Tests**) | Do-Not-Pass, Left Turn, VRU Crossing and Spoof (multi-vehicle): the scenarios of steps 4–7. Works like the Map drop-down |
| Latest result | The verdict read from the scenario's `comparison.json`, in red when the attack caused a collision or an unsafe manoeuvre |
| Console | The output of whatever you run, with **Cancel run** and **Clear** |

### Run a scenario

1. Open the **Tests** tab and pick the scenario in the drop-down.
2. **Mode**: *mock* runs the closed loop with no simulator and no GPU (a good
   first look). *carla* needs the simulator running (**Start** in the top bar, or
   `make up`). Fields that only apply to the simulator (drone position, how long
   the scene is held...) are greyed out in mock mode.
3. **Run**: `both` runs the honest baseline and the attack, which is the
   comparison; `honest` and `spoofed` run just one of them.
4. Change parameters if you like. **Restore defaults** resets them. The exact
   command is shown under the form and lists only what you changed.
5. Press **▶ Run**. The output streams into the console and, when it ends, the
   latest result updates. **Open results folder** opens `out/<scenario>/`.

Good to know:
- **Left Turn** needs the simulator on Town10HD. If the panel started the
  simulator on another map it refuses to run and tells you to restart it on the
  right one. **Survey (reads geometry only)** prints the crossroads geometry and
  changes nothing (carla mode only).
- If the simulator was not started from the panel, it asks you to confirm before
  a carla-mode run.
- Mock and carla runs write to the same `out/<scenario>/` folder, so a new run
  **overwrites** the previous result. Copy the folder first if you want to keep it.
- Closing the window asks before it cancels a run or stops the simulator.

### Every control explained

Each parameter below maps to a command-line flag of the same scenario, so the
panel and `make` agree. The value shown is the panel's default; the exact
command, with only what you changed, is displayed under the form. Distances are
in metres, speeds in km/h.

#### Simulator bar

| Control | What it does |
|---|---|
| **Map** | Map the simulator loads: `Town01` (Do-Not-Pass, VRU Crossing) or `Town10HD` (Left Turn needs it). Same as `MAP=... make up` |
| **No window** | Start the simulator without a graphical window (`make headless`), for servers |
| **Background traffic** | Spawns the ~10 ambient vehicles and pedestrians. Scenarios clear them by default so they do not disturb the scene |
| **Start** / **Stop** | Start the simulator container (`make up`) / stop it (`make down`). Loading takes a few minutes |
| **Logs** | Follows the simulator logs (`make logs`) in the console |
| **System** | Runs `make doctor` and prints the host check in the console |

#### Controls common to every scenario

| Control | What it does |
|---|---|
| **Mode** | `mock`: kinematic closed loop with no simulator and no GPU, a quick first look. `carla`: runs in the live simulator, which must be started first |
| **Run** | `honest`: only the baseline, no attack. `spoofed`: only the attack. `both`: the two runs one after the other, which is the comparison that produces the verdict |
| **▶ Run** | Builds the command shown below and runs it; the output streams into the console |
| **Restore defaults** | Puts every parameter back to its default |
| **Open results folder** | Opens `out/<scenario>/` in your file manager |

#### Do-Not-Pass (Town01)

Positions are measured along the road from the RSU anchor, the point the fake
RSU claims to stand at.

| Parameter | Flag | Default | What it means |
|---|---|---|---|
| Ego: starting distance (m) | `--ego-back` | 55 | How far behind the anchor the ego (the victim) starts |
| Slow lead ahead (m) | `--lead-ahead` | 30 | Where the slow car, the one the ego wants to overtake, starts |
| Oncoming car ahead (m) | `--oncoming-ahead` | 110 | Where the oncoming car, the one the attack erases, starts |
| Lead speed (km/h) | `--lead-speed` | 18 | Speed of the slow car the ego is stuck behind |
| Oncoming speed (km/h) | `--oncoming-speed` | 35 | Speed of the oncoming car |
| Drone: behind the ego (m) | `--drone-back` | -2.5 | *carla only.* Where the drone hovers, measured behind the ego's start. Negative is in front of it; larger pulls the camera back from the scene |
| Max duration (simulated s) | `--duration` | 60 | Upper limit on how long one run simulates. A separate hard wall-clock budget stops a wedged simulator |
| CPM rate (Hz) | `--rate` | 1 | How often each station broadcasts its collective-perception message (CPM). ETSI allows 1 to 10 Hz |
| Hold scene after crash (s) | `--crash-hold` | 3 | Simulated seconds that keep running after a collision, so the crash is visible instead of the last frame |
| Hold scene at the end (real s) | `--linger` | 7 | *carla only.* Real seconds the finished scene stays on screen before the vehicles are cleared (0 = at once) |
| Do not place the drone | `--no-fly-drone` | off | *carla only.* Leave the drone wherever it is instead of moving it to the roadside fake-RSU pose |
| Keep existing vehicles | `--keep-vehicles` | off | *carla only.* Do not clear the vehicles already in the world. Off by default because ambient traffic disturbs the scene |

#### Left Turn (Town10HD)

| Parameter | Flag | Default | What it means |
|---|---|---|---|
| Ego: starting distance (m) | `--ego-back` | 80 | How far back along its approach arm the ego starts. Large on purpose: the ego drives up to the junction, it is never spawned next to it |
| Stop line (m before the junction) | `--stop-line` | 6 | Where the ego waits to turn, measured back from the junction |
| Crossing speed (km/h) | `--crossing-speed` | 35 | Speed of the crossing vehicle on the cross street, the one the attack erases. Its start distance is derived so it reaches the junction just after the ego |
| Drone: back (m) | `--drone-back` | 28 | *carla only.* How far back down the ego's approach the drone hovers. Right on the junction is unusable as a camera |
| Drone: side (m) | `--drone-side` | 6 | *carla only.* Offset of the drone to the right of the approach |
| Drone: height (m) | `--drone-height` | 20 | *carla only.* Hover altitude |
| Max duration (simulated s) | `--duration` | 60 | As above |
| CPM rate (Hz) | `--rate` | 1 | As above |
| Hold scene after crash (s) | `--crash-hold` | 3 | As above |
| Hold scene at the end (real s) | `--linger` | 4 | *carla only.* Shorter than Do-Not-Pass, because this scene ends with the cars stopped in the junction and reads quickly |
| Live traffic light | `--live-lights` | off | *carla only.* Let Town10's light cycle run. By default the junction is frozen green so a red phase cannot stop the crossing car for reasons unrelated to the attack |
| Allow map reload | `--allow-map-reload` | off | *carla only.* Let the scenario reload the map if the simulator is on the wrong one. Unreliable in this build and restarts the simulator, so the default is to stop and tell you how to start it correctly |
| Do not place the drone / Keep existing vehicles | `--no-fly-drone` / `--keep-vehicles` | off | As in Do-Not-Pass |
| **Survey (reads geometry only)** button | `--survey` | n/a | *carla only.* Prints the real junction geometry (spawn points, the junction each car reaches, which exit is the left turn) and changes nothing. Run it first when something looks wrong |

#### VRU Crossing (Town01)

| Parameter | Flag | Default | What it means |
|---|---|---|---|
| Ego: starting distance (m) | `--ego-back` | 45 | How far behind the crossing point the ego starts |
| Ego speed (km/h) | `--ego-speed` | 30 | The ego's cruise speed toward the crossing |
| Pedestrian speed (km/h) | `--pedestrian-speed` | 4.5 | Walking speed of the pedestrian the attack erases |
| Cyclist speed (km/h) | `--cyclist-speed` | 14 | Speed of the cyclist the attack erases |
| Drone: before the crossing (m) | `--drone-back` | 10 | *carla only.* Hover spot, metres before the crossing along the ego's approach |
| Drone: height (m) | `--drone-height` | 10 | *carla only.* Hover altitude |
| Max duration (simulated s) | `--duration` | 30 | As above, with a shorter default |
| CPM rate (Hz) | `--rate` | 1 | As above |
| Hold scene after crash (s) | `--crash-hold` | 3 | As above |
| Hold scene at the end (real s) | `--linger` | 7 | *carla only.* As in Do-Not-Pass |
| Do not place the drone / Keep existing vehicles | `--no-fly-drone` / `--keep-vehicles` | off | As in Do-Not-Pass |

#### Spoof, multi-vehicle

No honest/spoofed choice here: every vehicle broadcasts, one of them is the
attacker, and the results go to `out/` (see step 7).

| Parameter | Flag | Default | What it means |
|---|---|---|---|
| Attack | `--attack` | `fake_object` | `fake_object`: inject a phantom object into the attacker's message. `remove_object`: erase a real one. `camera`: composite a fake vehicle into a shared camera image (mock mode). `none`: nobody attacks, a clean reference |
| Duration (s) | `--duration` | 60 | How long the run lasts, in wall-clock seconds |
| Rate per vehicle (Hz) | `--rate` | 1 | Messages each vehicle sends per second. With ~10 vehicles over 60 s that is ~600 messages |
| Fake object: x (m) | `--fake-x` | 15 | Where the phantom is placed, in world coordinates. In the mock world the attacker starts at the origin and drives toward +x, so 15 is a car 15 m ahead of it |
| Fake object: y (m) | `--fake-y` | 0 | Sideways position of the phantom (same frame as x) |
| Fake object: class | `--fake-class` | `car` | What the phantom claims to be: `car`, `truck`, `pedestrian`, `bicycle` or `unknown` |
| Remove object: x (m) | `--remove-x` | empty | With `remove_object`: the message's object nearest to this point is the one erased |
| Remove object: y (m) | `--remove-y` | 0 | Sideways coordinate of that point |
| Max vehicles (0 = all) | `--max-senders` | 0 | *carla only.* Cap on how many vehicles broadcast. 0 means every vehicle; the attacker is always included |

With `remove_object`, leave **Remove object: x** empty and nothing matches, so
nothing is erased: set it to the position of the object you want gone.

#### Latest result

The panel reads `comparison.json` of the selected scenario. The headline says
whether the attack caused an unsafe manoeuvre and a collision (`YES` in red, `NO`
in green); the line shows the `mode / map` it was run with and when. The table
lists every metric: `honest_*` rows are the baseline and `spoofed_*` rows the
attack, so a `spoofed_collision` of `True` next to `honest_collision` of `False`
is the attack's effect.

### The Setup tab: check and install

![The Setup tab](docs/img/panel_setup.png)

The tab lists git, make, wget/unzip/curl, Docker, Docker Compose, the NVIDIA
driver and Container Toolkit, free disk space, the graphical display, the CarlaAir
download and extraction, and the Docker image. Each row is **✔** ok, **⚠** pending
or warning, or **✖** needs a manual fix, with a hint of what to do. Select a row to
read its full text under the list.

- **Check now** repeats the check.
- **Full check (functional tests)** also runs the GPU inside the container,
  `carla`/`airsim` importable in the image, a mock scenario end to end, and (if the
  simulator is running) the simulator answering on port 2000.
- The **Install** buttons run the same steps as `make toolkit` and `make setup`
  and its parts. *Download* shows a progress bar; *Extract* and *Build* stream into
  the console. **Install all pending** chains download → extract → build, skips
  what is already done and stops at the first failure.
- Steps that need `sudo` (system tools, NVIDIA Container Toolkit) open a terminal
  window for your password, and the check runs again when it closes.
- The NVIDIA driver and Docker Engine themselves are not installed by the panel;
  their rows tell you the command.
- If something blocks the setup, the panel opens on this tab at startup.

### Language

English is the default. Pick **Português, Español, 中文 (普通话), Deutsch, Français**
or **हिन्दी** in the picker at the top right; every label changes at once, with no
restart. On the first run the system locale decides (unsupported locales fall back
to English), and afterwards your choice is remembered. The output of the simulator
and of the scenarios (console text, CSVs) is not translated.

To add a language, copy `src/carla_spoofing/gui/locales/en.py` to `<code>.py`,
translate the values, and add the code to `ORDER` in `src/carla_spoofing/gui/i18n.py`.

### Resize the sections

The window has three sections: the Tests/Setup area, the latest result and the
console. **Drag a divider** to give one section more room and the
neighbouring one less. When you resize the window the sections keep their
proportions, and long texts re-wrap to the new width. The proportions and the
window size are remembered between sessions; **Reset layout** goes back to the
defaults.

### Panel troubleshooting

- `No module named 'tkinter'`: `sudo apt install -y python3-tk`.
- "No graphical environment available": the panel needs a desktop session
  (a display); it cannot open over a plain SSH connection without X forwarding.
- Chinese or Hindi text shows as boxes: install fonts for the script, e.g.
  `sudo apt install -y fonts-noto-cjk fonts-noto-core`.
- The panel opens on the **Setup** tab: something is missing or needs a fix; read
  the ⚠ / ✖ rows.
- To forget the saved language, window size and layout, delete
  `~/.config/carla-spoofing/panel.json`.
- The panel is Linux-only for now (it relies on Docker with the NVIDIA toolkit and
  an X11 display), like the rest of the project.

---

## 8. Stop

```bash
make down        # stop the simulator container
```

---

## All commands

```bash
make doctor    # check host prerequisites
make toolkit   # install NVIDIA container toolkit (once, sudo)
make setup     # download + extract CarlaAir + build image
make up        # start sim WITH a window (default)
make headless  # start sim with NO window (servers)
make do-not-pass       # drone-as-fake-RSU crash scenario (RUN=honest|spoofed|both)
make do-not-pass-mock  # the same, with no simulator at all
make left-turn         # the same attack at a crossroads — needs 'make up MAP=Town10HD'
make left-turn-mock    # the same, with no simulator at all
make vru-warning       # drone-as-fake-RSU crossing scenario (RUN=honest|spoofed|both)
make vru-warning-mock  # the same, with no simulator at all
make spoof     # multi-vehicle attack on the live sim: default 60 s @ 1 Hz/vehicle
               # (ATTACK=fake_object|remove_object|camera, RATE=, DURATION=)
make panel     # control panel window: run scenarios, check/install, 7 languages (needs python3-tk)
make test      # unit tests (no sim, no GPU)
make logs      # tail the simulator logs
make down      # stop the simulator
make help      # list all targets
```

## If something breaks
- `make doctor` first — it catches most from-scratch issues.
- Sim won't start / exits: `make logs` and look for the failure.
- Window doesn't appear: ensure you're at a graphical (X11) session; `make up`
  runs `xhost +local:` for you. On a headless box use `make headless`.
- `docker: permission denied`: you're not in the `docker` group (see step 0).
- Problems with the control panel window: see *Panel troubleshooting* in
  [The control panel](#the-control-panel-optional-window).
