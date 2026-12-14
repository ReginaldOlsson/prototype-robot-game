# prototype-robot-game

A browser-based 3v3 multiplayer tactical robotics shooter built with **Three.js** (WebGL) and a lightweight **Python Tornado** HTTP + WebSocket server.

Two squads—**Team Alpha (Cyan, South Breach)** and **Team Bravo (Orange, North Bunker)**—compete first-to-15 in an arena with three asymmetric robot classes per team. Any unclaimed squad slots are automatically controlled by tactical AI bots and seamlessly handed off to human players as they join.

---

## Features

- **3v3 Asymmetric Robotics Squads**: Play as a **Unitree H1** assault humanoid, a **Unitree G1** agile skirmisher, or a **DELY-G2** 6-wheel armored delivery rover.
- **Drop-In WebSocket Multiplayer + AI Fill**: Open multiple browser tabs or connect from other devices on your LAN. Empty slots are driven by AI bots synchronized by the designated host client.
- **Offline Solo Mode**: Works even without the WebSocket server (falls back to 1 player + 5 AI bots when served statically).
- **1st-Person & 3rd-Person Cameras**: Switch perspectives on the fly (`V`), including a first-person Gauss Carbine viewmodel for humanoid units.
- **Livox Mid-360 LiDAR & IFF Radar**: Toggle active 3D LiDAR sweeps (`L`) and track allies/hostiles by unit role on the top-right radar.
- **WebAudio Physical Synthesizer + Custom Audio Overrides**: Procedurally synthesized coilgun charging, discharge, servo footsteps, and impacts, with optional drop-in audio file overrides.

---

## Prerequisites

- **Python 3.9+** (tested with Python 3.12)
- **Tornado** (`pip install tornado`) — required for the multiplayer WebSocket + HTTP server
- A modern desktop browser with **WebGL** and **Pointer Lock** support (Chrome, Firefox, Edge, Safari)

---

## Build & Setup

There is **no frontend build or compilation step**:

- All client code uses native ES modules (`index.html` + `js/*.js`).
- Three.js and its loaders are vendored locally in `vendor/`.
- 3D robot and weapon assets are pre-packaged as `.glb` files in `assets/`.

To prepare your environment, simply install the single Python dependency:

```bash
pip install tornado
```

*(Optional)* If you prefer an isolated virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install tornado
```

---

## Running the Project

### 1. Start the Multiplayer Server (Recommended)

From the repository root:

```bash
python3 server.py
```

By default, the server listens on `http://0.0.0.0:8091/` (WebSocket endpoint at `/ws`).

To use a different port, set the `PORT` environment variable:

```bash
PORT=9000 python3 server.py
```

Open `http://localhost:8091/` in your browser.

### 2. Playing Multiplayer

- **Local testing**: Open a second (or up to 6) browser tabs to `http://localhost:8091/`, choose different open slots, and deploy.
- **LAN play**: Connect other devices on the same network to `http://<your-host-ip>:8091/`.
- `server.py` automatically gzip-compresses and caches `.glb` and `.js` assets in memory for faster loading over slower links or tunnels.

### 3. Offline Solo Mode (No Tornado Required)

If you only want to run solo against 5 AI bots without WebSockets, serve the directory with any static HTTP server:

```bash
python3 -m http.server 8091
```

Open `http://localhost:8091/`. The lobby badge will switch to `OFFLINE SOLO 3v3` and run match logic locally in the browser.

---

## Playable Robot Classes

Each team (`Alpha` and `Bravo`) has 3 slots:

| Role | Unit | HP | Battery | Weapon & Firing Mode | Movement & Notes |
| :--- | :--- | :---: | :---: | :--- | :--- |
| **Assault** | **Unitree H1** | 100 | 864 Wh | **8-Stage Gauss Carbine** — hold `LMB` to charge (0–450V), release to fire high-damage slugs | Omnidirectional walk (2.0 m/s), forward sprint (3.8 m/s), crouch, jump, MuJoCo IK animation clips |
| **Skirmisher** | **Unitree G1** | 90 | 650 Wh | **4-Stage Gauss PDW** — hold `LMB` for rapid automatic volleys | Smaller profile, crouch & jump (walk 1.6 / sprint 2.4 m/s; only has a walk clip, so it turns its body toward travel when strafing) |
| **Armored UGV** | **DELY-G2 Rover** | 150 | 1200 Wh | **Twin Flank 8-Stage Gauss Pods** — hold `LMB` for alternating rapid shots | 6-wheel skid-steer (`A`/`D` turn the hull, no strafing), highest HP & top speed, low profile (no jump/crouch, vertical aim clamped) |

---

## Controls & Gameplay Guide

### Controls

| Input | Action |
| :--- | :--- |
| `W` `A` `S` `D` | Move / strafe (DELY-G2 Rover: `W`/`S` drive, `A`/`D` turn) |
| `Mouse` | Aim (Pointer Lock activates on deploy/click; hold `RMB` to drag-look if pointer lock is inactive) |
| `Shift` | Sprint (humanoids: forward only) / Boost |
| `Space` | Jump / Run-jump (H1 & G1 only) |
| `C` | Toggle crouch (H1 & G1 only) |
| `LMB` | Fire Gauss weapon (H1: hold to charge & release; G1 / Rover: hold to auto-fire) |
| `L` | Toggle Livox Mid-360 3D LiDAR sweep (highlights edges & sweeps radar; drains battery) |
| `V` | Toggle 3rd-person / 1st-person camera |
| `M` | Open the Squad Lobby to switch team or robot class mid-match |

### Match Rules & Mechanics

- **Win Condition**: First team to **15 eliminations** wins. Click **START NEW 3v3 MATCH** on the end screen to reset scores and respawn all units.
- **Respawns**: Eliminated units respawn at their team base after **4.5 seconds**.
- **Critical Hits**: Aiming at critical hitboxes deals **1.85×** damage (indicated by `[CRIT]` on the rangefinder and a red hitmarker). Friendly fire is disabled.
- **Heat, Slugs & Battery**: Firing generates coil heat (overheating at ~98% locks firing until heat cools below 30%) and consumes steel slugs + battery Wh. Walk/drive over glowing **67.2V battery crates** in the arena to salvage `+260 Wh` and `+16 slugs` (crates respawn after 18s).
- **Radar Shapes**: Cyan = Team Alpha, Orange-Red = Team Bravo; `▲` Unitree H1, `◆` Unitree G1, `●` DELY-G2 Rover.

---

## Project Structure

```text
.
├── index.html              # Entry page, HUD layout, and 3v3 squad lobby UI
├── server.py               # Tornado HTTP static file server + /ws 3v3 multiplayer relay
├── assets/                 # Pre-built 3D GLB models
│   ├── h1_policy_sim_rigged.glb
│   ├── g1_patrol_sim_rigged.glb
│   ├── dely_g2_rover.glb
│   └── gauss_carbine_8stage.glb
├── audio/                  # Optional custom audio sample overrides
│   ├── manifest.json       # Maps logical sound slots to custom audio filenames
│   └── README.md           # Documentation for custom audio override slots
├── js/
│   ├── main.js             # Scene boot, asset loader, HUD/radar, input, main loop
│   ├── squad_unit.js       # Unified 3v3 unit controller (local, remote interpolation, AI bots)
│   ├── level.js            # Arena geometry, colliders, lighting, radar dish, battery pickups
│   ├── net.js              # WebSocket client (/ws) with auto-reconnect & host awareness
│   ├── audio.js            # Procedural WebAudio coilgun/robotics synth + sample loader
│   ├── h1_player.js        # Standalone H1 unit module (prototype reference)
│   ├── g1_humanoid.js      # Standalone G1 unit module (prototype reference)
│   └── dely_rover.js       # Standalone DELY-G2 unit module (prototype reference)
├── tools/                  # Offline MuJoCo IK, Blender mechanical rigging & GLB optimization scripts
│   └── README.md           # Per-script guide + MuJoCo IK & Blender rigging walkthrough
└── vendor/                 # Vendored Three.js ES modules (no npm/CDN needed)
    ├── three.module.js
    ├── GLTFLoader.js
    └── BufferGeometryUtils.js
```

> See [`tools/README.md`](tools/README.md) for documentation on every script in `tools/`, how the humanoid animations are solved in MuJoCo, and how the models are rigidly rigged and baked in Blender.

---

## Customizing Audio

By default, `js/audio.js` synthesizes all sounds via the Web Audio API. To replace specific effects with real recordings:

1. Place `.wav`, `.mp3`, or `.ogg` files into `audio/`.
2. Map them in `audio/manifest.json` under `"slots"`, for example:
   ```json
   {
     "slots": {
       "gauss_fire_full": "gauss_fire_full.wav",
       "gauss_impact_metal": "gauss_impact_metal.wav"
     }
   }
   ```
3. See [`audio/README.md`](audio/README.md) for the list of supported slot names. Any unmapped or missing slot falls back to the built-in synthesizer.

---

## Development Notes

- **Live Reloading**: `server.py` disables browser caching (`Cache-Control: no-store`) for `.html`, `.js`, `.css`, and `.json` files, so editing frontend files only requires refreshing the browser.
- **Query-String Cache Busting**: `index.html` and `js/main.js` append `?v=mp3` to module and `.glb` URLs. If you replace `.glb` files in `assets/` (which are served with `max-age=3600`), bump that version query parameter or do a hard refresh.
- **Multiplayer Architecture**:
  - `server.py` is authoritative for squad slot claims, HP/damage, kills, scores, win state, and respawn timers.
  - The first connected client is elected `hostId` and simulates all unclaimed AI bot slots, broadcasting batched bot states (`bot_batch`) at ~25 Hz. If the host disconnects, the server promotes the next connected client automatically.
