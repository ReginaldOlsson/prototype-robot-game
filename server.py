#!/usr/bin/env python3
"""
Project I.G.I. Robotics — 3v3 Multiplayer Squad Server (Tornado HTTP + WebSocket on port 8091)

Two teams of 3 asymmetric real-world robots:
  Team ALPHA (South Breach):
    - alpha_h1    : Unitree H1 (Assault Humanoid — 8-Stage Gauss Carbine)
    - alpha_g1    : Unitree G1 (Skirmisher Humanoid — 4-Stage Gauss PDW)
    - alpha_rover : DELY-G2 Starship Delivery Robot (Twin Flank 8-Stage Gauss Pods)
  Team BRAVO (North Bunker):
    - bravo_h1    : Unitree H1 (Assault Humanoid — 8-Stage Gauss Carbine)
    - bravo_g1    : Unitree G1 (Skirmisher Humanoid — 4-Stage Gauss PDW)
    - bravo_rover : DELY-G2 Starship Delivery Robot (Twin Flank 8-Stage Gauss Pods)

Unclaimed slots are automatically piloted by tactical AI bots (synchronized by the
designated host client) and seamlessly handed over to live human players the moment
they join from another browser tab or LAN device.
"""

import asyncio
import gzip
import json
import os
import time
import uuid

import tornado.ioloop
import tornado.web
import tornado.websocket

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get("PORT", "8091"))
WIN_SCORE = 15

SLOTS_DEF = {
    "alpha_h1":    {"slot": "alpha_h1",    "team": "alpha", "role": "h1",    "label": "ALPHA-1 · UNITREE H1",      "maxHp": 100, "spawn": [-4.0, 0.0,  33.0], "yaw": 0.0},
    "alpha_g1":    {"slot": "alpha_g1",    "team": "alpha", "role": "g1",    "label": "ALPHA-2 · UNITREE G1",      "maxHp": 90,  "spawn": [ 4.0, 0.0,  33.0], "yaw": 0.0},
    "alpha_rover": {"slot": "alpha_rover", "team": "alpha", "role": "rover", "label": "ALPHA-3 · DELY-G2 ROVER",   "maxHp": 150, "spawn": [ 0.0, 0.0,  35.5], "yaw": 0.0},
    "bravo_h1":    {"slot": "bravo_h1",    "team": "bravo", "role": "h1",    "label": "BRAVO-1 · UNITREE H1",      "maxHp": 100, "spawn": [-4.5, 0.0, -25.0], "yaw": 3.14159},
    "bravo_g1":    {"slot": "bravo_g1",    "team": "bravo", "role": "g1",    "label": "BRAVO-2 · UNITREE G1",      "maxHp": 90,  "spawn": [ 4.5, 0.0, -25.0], "yaw": 3.14159},
    "bravo_rover": {"slot": "bravo_rover", "team": "bravo", "role": "rover", "label": "BRAVO-3 · DELY-G2 ROVER",   "maxHp": 150, "spawn": [ 0.0, 0.0, -27.0], "yaw": 3.14159},
}


class MatchState:
    def __init__(self):
        self.clients = {}  # client_id -> WSHandler
        self.host_client_id = None
        self.scores = {"alpha": 0, "bravo": 0}
        self.winner = None
        self.slots = {}
        self.reset_slots()

    def reset_slots(self):
        for sid, d in SLOTS_DEF.items():
            prev = self.slots.get(sid)
            self.slots[sid] = {
                **d,
                "owner": prev["owner"] if prev else None,
                "callsign": prev["callsign"] if prev and prev["owner"] else f"BOT-{sid.split('_')[1].upper()}",
                "hp": d["maxHp"],
                "alive": True,
                "respawnAt": 0.0,
                "kills": 0,
                "deaths": 0,
            }
        self.scores = {"alpha": 0, "bravo": 0}
        self.winner = None

    def pick_host(self):
        if self.host_client_id in self.clients:
            return
        self.host_client_id = next(iter(self.clients.keys()), None)

    def public_roster(self):
        return {
            "type": "roster",
            "hostId": self.host_client_id,
            "scores": self.scores,
            "winScore": WIN_SCORE,
            "winner": self.winner,
            "slots": {
                sid: {
                    "slot": s["slot"],
                    "team": s["team"],
                    "role": s["role"],
                    "label": s["label"],
                    "owner": s["owner"],
                    "callsign": s["callsign"],
                    "hp": s["hp"],
                    "maxHp": s["maxHp"],
                    "alive": s["alive"],
                    "kills": s["kills"],
                    "deaths": s["deaths"],
                    "spawn": s["spawn"],
                    "yaw": s["yaw"],
                }
                for sid, s in self.slots.items()
            },
        }

    def broadcast(self, payload, exclude_id=None):
        raw = json.dumps(payload)
        dead = []
        for cid, ws in list(self.clients.items()):
            if cid == exclude_id:
                continue
            try:
                ws.write_message(raw)
            except Exception:
                dead.append(cid)
        for cid in dead:
            self.remove_client(cid)

    def remove_client(self, cid):
        self.clients.pop(cid, None)
        changed = False
        for sid, s in self.slots.items():
            if s["owner"] == cid:
                s["owner"] = None
                s["callsign"] = f"BOT-{sid.split('_')[1].upper()}"
                changed = True
        was_host = (self.host_client_id == cid)
        if was_host:
            self.host_client_id = None
            self.pick_host()
        if changed or was_host:
            self.broadcast(self.public_roster())

    def claim_slot(self, cid, slot_id, callsign):
        if slot_id not in self.slots:
            return False, "Unknown slot"
        target = self.slots[slot_id]
        if target["owner"] is not None and target["owner"] != cid:
            return False, "Slot already claimed by another human operator"
        # Release any previously held slot by this client
        for sid, s in self.slots.items():
            if s["owner"] == cid:
                s["owner"] = None
                s["callsign"] = f"BOT-{sid.split('_')[1].upper()}"
        target["owner"] = cid
        clean_name = (callsign or "OPERATOR").strip()[:16] or "OPERATOR"
        target["callsign"] = clean_name
        target["hp"] = target["maxHp"]
        target["alive"] = True
        target["respawnAt"] = 0.0
        self.broadcast(self.public_roster())
        return True, "OK"

    def apply_hit(self, attacker_slot, target_slot, damage, is_crit=False):
        if self.winner is not None:
            return
        atk = self.slots.get(attacker_slot)
        tgt = self.slots.get(target_slot)
        if not atk or not tgt or not tgt["alive"]:
            return
        if atk["team"] == tgt["team"]:
            return  # No friendly fire
        dmg = max(1, min(180, int(damage)))
        tgt["hp"] = max(0, tgt["hp"] - dmg)
        killed = (tgt["hp"] <= 0)
        if killed:
            tgt["alive"] = False
            tgt["deaths"] += 1
            tgt["respawnAt"] = time.time() + 4.5
            atk["kills"] += 1
            self.scores[atk["team"]] += 1
            if self.scores[atk["team"]] >= WIN_SCORE:
                self.winner = atk["team"]
        self.broadcast({
            "type": "damage",
            "attacker": attacker_slot,
            "target": target_slot,
            "damage": dmg,
            "crit": bool(is_crit),
            "hp": tgt["hp"],
            "alive": tgt["alive"],
            "killed": killed,
            "scores": self.scores,
            "winner": self.winner,
        })
        if killed:
            self.broadcast(self.public_roster())

    def tick_respawns(self):
        now = time.time()
        respawned = []
        for sid, s in self.slots.items():
            if not s["alive"] and s["respawnAt"] > 0 and now >= s["respawnAt"]:
                s["alive"] = True
                s["hp"] = s["maxHp"]
                s["respawnAt"] = 0.0
                respawned.append(sid)
        if respawned:
            for sid in respawned:
                self.broadcast({
                    "type": "respawn",
                    "slot": sid,
                    "spawn": self.slots[sid]["spawn"],
                    "yaw": self.slots[sid]["yaw"],
                    "hp": self.slots[sid]["maxHp"],
                })
            self.broadcast(self.public_roster())


MATCH = MatchState()


_GZIP_CACHE = {}


class NoCacheStaticHandler(tornado.web.StaticFileHandler):
    def set_extra_headers(self, path):
        if path.endswith((".html", ".js", ".css", ".json")):
            self.set_header("Cache-Control", "no-store, no-cache, must-revalidate")
        else:
            self.set_header("Cache-Control", "public, max-age=3600")

    async def get(self, path, include_body=True):
        # Transparently serve cached gzip for large .glb / .js assets over internet tunnels (~12x smaller!)
        self.path = self.parse_url_path(path)
        del path
        abs_path = self.get_absolute_path(self.root, self.path)
        accept_enc = self.request.headers.get("Accept-Encoding", "")
        if include_body and "gzip" in accept_enc and abs_path.endswith((".glb", ".js")) and os.path.isfile(abs_path):
            self.absolute_path = self.validate_absolute_path(self.root, abs_path)
            mtime = os.path.getmtime(self.absolute_path)
            cached = _GZIP_CACHE.get(self.absolute_path)
            if not cached or cached[0] != mtime:
                with open(self.absolute_path, "rb") as f:
                    gz_bytes = gzip.compress(f.read(), compresslevel=6)
                _GZIP_CACHE[self.absolute_path] = (mtime, gz_bytes)
                cached = _GZIP_CACHE[self.absolute_path]
            gz_data = cached[1]
            self.set_header("Content-Type", "model/gltf-binary" if self.absolute_path.endswith(".glb") else "application/javascript; charset=utf-8")
            self.set_header("Content-Encoding", "gzip")
            self.set_header("Vary", "Accept-Encoding")
            self.set_header("Content-Length", str(len(gz_data)))
            self.set_extra_headers(self.path)
            self.write(gz_data)
            return
        await super().get(self.path, include_body=include_body)


class SquadWSHandler(tornado.websocket.WebSocketHandler):
    def check_origin(self, origin):
        return True

    def open(self):
        self.cid = str(uuid.uuid4())[:8]
        MATCH.clients[self.cid] = self
        MATCH.pick_host()
        self.write_message(json.dumps({
            "type": "welcome",
            "clientId": self.cid,
            "hostId": MATCH.host_client_id,
            "roster": MATCH.public_roster(),
        }))
        MATCH.broadcast(MATCH.public_roster(), exclude_id=self.cid)

    def on_message(self, message):
        try:
            data = json.loads(message)
        except Exception:
            return
        mtype = data.get("type")

        if mtype == "ping":
            self.write_message('{"type":"pong"}')
            return
        if mtype == "claim":
            ok, reason = MATCH.claim_slot(self.cid, data.get("slot"), data.get("callsign"))
            self.write_message(json.dumps({
                "type": "claim_result",
                "ok": ok,
                "reason": reason,
                "slot": data.get("slot"),
            }))
        elif mtype == "state":
            # Relay a human player's live robot state (or host's AI bot batch states)
            slot = data.get("slot")
            s = MATCH.slots.get(slot)
            if not s:
                return
            # Authorize: either the slot owner OR the designated host driving an AI bot slot
            if s["owner"] == self.cid or (s["owner"] is None and self.cid == MATCH.host_client_id):
                MATCH.broadcast(data, exclude_id=self.cid)
        elif mtype == "bot_batch":
            if self.cid == MATCH.host_client_id:
                MATCH.broadcast(data, exclude_id=self.cid)
        elif mtype == "fire":
            MATCH.broadcast(data, exclude_id=self.cid)
        elif mtype == "hit":
            MATCH.apply_hit(data.get("attacker"), data.get("target"), data.get("damage", 20), data.get("crit", False))
        elif mtype == "rematch":
            MATCH.reset_slots()
            MATCH.broadcast({"type": "rematch"})
            MATCH.broadcast(MATCH.public_roster())

    def on_close(self):
        MATCH.remove_client(self.cid)


async def respawn_loop():
    while True:
        MATCH.tick_respawns()
        await asyncio.sleep(0.25)


def make_app():
    return tornado.web.Application(
        [
            (r"/ws", SquadWSHandler),
            (r"/(.*)", NoCacheStaticHandler, {"path": BASE_DIR, "default_filename": "index.html"}),
        ],
        websocket_ping_interval=15,
        websocket_ping_timeout=45,
        compress_response=True,
    )


async def main():
    app = make_app()
    app.listen(PORT, address="0.0.0.0")
    print(f"[IGI 3v3 Squad Server] Listening on http://0.0.0.0:{PORT}/  (WS: /ws)", flush=True)
    asyncio.create_task(respawn_loop())
    await asyncio.Event().wait()


if __name__ == "__main__":
    asyncio.run(main())
