import * as THREE from '../vendor/three.module.js';
import { GLTFLoader } from '../vendor/GLTFLoader.js';
import { RoboticsAudio } from './audio.js?v=mp3';
import { buildSector01Level } from './level.js?v=mp3';
import { SquadNetClient } from './net.js?v=mp3';
import { SquadUnit } from './squad_unit.js?v=mp3';

const canvasContainer = document.getElementById('viewport');
const radarCanvas = document.getElementById('radar-canvas');
const radarCtx = radarCanvas.getContext('2d');

// HUD & Lobby DOM refs
const elLobby = document.getElementById('lobby-overlay');
const elBootStatus = document.getElementById('boot-status');
const elDeployBtn = document.getElementById('deploy-btn');
const elCallsign = document.getElementById('callsign-input');
const elNetStatus = document.getElementById('net-status');
const elSlotsAlpha = document.getElementById('slots-alpha');
const elSlotsBravo = document.getElementById('slots-bravo');

const elScoreAlpha = document.getElementById('score-alpha');
const elScoreBravo = document.getElementById('score-bravo');
const elUnitRole = document.getElementById('val-unit-role');
const elUnitTitle = document.getElementById('val-unit-title');
const elCamMode = document.getElementById('val-cammode');
const elStance = document.getElementById('val-stance');
const elLidar = document.getElementById('val-lidar');
const elSquadMini = document.getElementById('squad-mini');

const elIntegrity = document.getElementById('val-integrity');
const elIntegrityBar = document.getElementById('bar-integrity');
const elBattery = document.getElementById('val-battery');
const elBatteryBar = document.getElementById('bar-battery');
const elWeaponName = document.getElementById('val-weapon-name');
const elCharge = document.getElementById('val-charge');
const elChargeBar = document.getElementById('bar-charge');
const elHeat = document.getElementById('val-heat');
const elHeatBar = document.getElementById('bar-heat');
const elSlugs = document.getElementById('val-slugs');
const elRange = document.getElementById('reticle-range');
const elTargetTag = document.getElementById('reticle-target');
const elHitmarker = document.getElementById('hitmarker');
const elRespawnBanner = document.getElementById('respawn-banner');
const elEventLog = document.getElementById('event-log');
const elDamageFlash = document.getElementById('damage-flash');
const elEndOverlay = document.getElementById('end-overlay');
const elEndTitle = document.getElementById('end-title');
const elEndBody = document.getElementById('end-body');

// Scene & Renderer
const scene = new THREE.Scene();
const camera = new THREE.PerspectiveCamera(72, window.innerWidth / window.innerHeight, 0.08, 180);
scene.add(camera);

const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.15;
canvasContainer.appendChild(renderer.domElement);

const audio = new RoboticsAudio();
const level = buildSector01Level(scene);
const raycaster = new THREE.Raycaster();

// Expanding Livox Mid-360 3D LiDAR Ring
const lidarRingMat = new THREE.MeshBasicMaterial({
  color: 0x22f5c8,
  side: THREE.DoubleSide,
  transparent: true,
  opacity: 0.0,
  depthWrite: false,
});
const lidarRing = new THREE.Mesh(new THREE.RingGeometry(0.92, 1.0, 64), lidarRingMat);
lidarRing.rotation.x = -Math.PI / 2;
lidarRing.position.y = 0.08;
scene.add(lidarRing);

// First-Person Viewmodel Holder (8-Stage Gauss Carbine shown in 1st-person for H1/G1)
const fpWeaponHolder = new THREE.Group();
fpWeaponHolder.position.set(0.24, -0.22, -0.44);
fpWeaponHolder.visible = false;
camera.add(fpWeaponHolder);
const coilMats = [];
const muzzleLight = new THREE.PointLight(0x55d8ff, 0.0, 8.0);
muzzleLight.position.set(0, 0.06, -0.35);
fpWeaponHolder.add(muzzleLight);

// Transient VFX
const tracers = [];
const sparks = [];
function spawnGaussTracer(start, end, colorHex = 0x8ef2ff, duration = 0.12) {
  const geo = new THREE.BufferGeometry().setFromPoints([start, end]);
  const mat = new THREE.LineBasicMaterial({ color: colorHex, transparent: true, opacity: 0.95 });
  const line = new THREE.Line(geo, mat);
  scene.add(line);
  tracers.push({ line, mat, life: duration, maxLife: duration });
}
function spawnSparks(pos, colorHex = 0xffc855, count = 10) {
  const geo = new THREE.BoxGeometry(0.036, 0.036, 0.036);
  for (let i = 0; i < count; i++) {
    const mat = new THREE.MeshBasicMaterial({ color: colorHex });
    const m = new THREE.Mesh(geo, mat);
    m.position.copy(pos);
    const vel = new THREE.Vector3((Math.random() - 0.5) * 6.5, 1.2 + Math.random() * 4.2, (Math.random() - 0.5) * 6.5);
    scene.add(m);
    sparks.push({ mesh: m, vel, life: 0.34 + Math.random() * 0.22 });
  }
}

const logLines = [];
function pushLog(msg, kind = 'info') {
  const t = new Date().toTimeString().slice(0, 8);
  logLines.unshift({ msg: `[${t}] ${msg}`, kind });
  if (logLines.length > 6) logLines.pop();
  elEventLog.innerHTML = logLines.map((l) => `<div class="log-${l.kind}">${l.msg}</div>`).join('');
}

let hitmarkerTimer = 0;
function showHitmarker(crit = false) {
  hitmarkerTimer = 0.16;
  elHitmarker.style.opacity = '1';
  elHitmarker.style.borderColor = crit ? '#ff4433' : '#35f2d0';
}

// Default 6-slot offline fallback roster (synced/overridden live by server.py WebSocket!)
const DEFAULT_SLOTS = {
  alpha_h1:    { slot: 'alpha_h1',    team: 'alpha', role: 'h1',    label: 'ALPHA-1 · UNITREE H1',    maxHp: 100, hp: 100, alive: true, owner: null, callsign: 'BOT-H1',    kills: 0, deaths: 0, spawn: [-4.0, 0,  33.0], yaw: 0.0 },
  alpha_g1:    { slot: 'alpha_g1',    team: 'alpha', role: 'g1',    label: 'ALPHA-2 · UNITREE G1',    maxHp: 90,  hp: 90,  alive: true, owner: null, callsign: 'BOT-G1',    kills: 0, deaths: 0, spawn: [ 4.0, 0,  33.0], yaw: 0.0 },
  alpha_rover: { slot: 'alpha_rover', team: 'alpha', role: 'rover', label: 'ALPHA-3 · DELY-G2 ROVER', maxHp: 150, hp: 150, alive: true, owner: null, callsign: 'BOT-ROVER', kills: 0, deaths: 0, spawn: [ 0.0, 0,  35.5], yaw: 0.0 },
  bravo_h1:    { slot: 'bravo_h1',    team: 'bravo', role: 'h1',    label: 'BRAVO-1 · UNITREE H1',    maxHp: 100, hp: 100, alive: true, owner: null, callsign: 'BOT-H1',    kills: 0, deaths: 0, spawn: [-4.5, 0, -25.0], yaw: Math.PI },
  bravo_g1:    { slot: 'bravo_g1',    team: 'bravo', role: 'g1',    label: 'BRAVO-2 · UNITREE G1',    maxHp: 90,  hp: 90,  alive: true, owner: null, callsign: 'BOT-G1',    kills: 0, deaths: 0, spawn: [ 4.5, 0, -25.0], yaw: Math.PI },
  bravo_rover: { slot: 'bravo_rover', team: 'bravo', role: 'rover', label: 'BRAVO-3 · DELY-G2 ROVER', maxHp: 150, hp: 150, alive: true, owner: null, callsign: 'BOT-ROVER', kills: 0, deaths: 0, spawn: [ 0.0, 0, -27.0], yaw: Math.PI },
};

const ROLE_DESC = {
  h1: 'Assault Humanoid · 100 HP · 10 MuJoCo IK Clips · 0–450V 8-Stage Gauss Carbine',
  g1: 'Skirmisher Humanoid · 90 HP · Small Profile · Rapid 4-Stage Gauss PDW',
  rover: 'Starship 6WD Delivery Robot · 150 HP · Twin Flank 8-Stage Gauss Pods',
};

let roster = { scores: { alpha: 0, bravo: 0 }, winScore: 15, winner: null, slots: JSON.parse(JSON.stringify(DEFAULT_SLOTS)) };
const units = {}; // slot -> SquadUnit
let assetsReady = false;
let selectedSlot = 'alpha_h1';
let mySlot = null;
let inMatch = false;
let damageFlashAlpha = 0;
let muzzleFlashTimer = 0;
const keys = {};
let dragLooking = false;
let netSendAccum = 0;

function getLocalUnit() {
  return mySlot ? units[mySlot] : null;
}

// Render Squad Lobby Cards
function renderLobbySlots() {
  elSlotsAlpha.innerHTML = '';
  elSlotsBravo.innerHTML = '';
  for (const sid of ['alpha_h1', 'alpha_g1', 'alpha_rover', 'bravo_h1', 'bravo_g1', 'bravo_rover']) {
    const s = roster.slots[sid];
    const isMine = Boolean(s.owner && s.owner === net.clientId);
    const takenByOther = Boolean(s.owner && s.owner !== net.clientId);
    const btn = document.createElement('button');
    btn.className = `slot-btn${selectedSlot === sid ? ' selected' : ''}${takenByOther ? ' taken' : ''}`;
    btn.disabled = takenByOther;
    btn.innerHTML = `
      <div class="slot-top">
        <span>${s.label}</span>
        <span class="slot-badge ${s.owner ? 'human' : ''}">${isMine ? 'YOUR SLOT' : s.owner ? `HUMAN: ${s.callsign}` : 'OPEN (AI BOT)'}</span>
      </div>
      <div class="slot-desc">${ROLE_DESC[s.role]}</div>
    `;
    btn.addEventListener('click', () => {
      selectedSlot = sid;
      renderLobbySlots();
    });
    (s.team === 'alpha' ? elSlotsAlpha : elSlotsBravo).appendChild(btn);
  }
}

function updateSquadHUD() {
  elScoreAlpha.textContent = roster.scores.alpha;
  elScoreBravo.textContent = roster.scores.bravo;
  const local = getLocalUnit();
  if (!local) return;

  const teamSlots = Object.values(roster.slots).filter((s) => s.team === local.team);
  elSquadMini.innerHTML = teamSlots
    .map((s) => {
      const tag = s.slot === mySlot ? 'YOU' : s.owner ? s.callsign : 'BOT';
      const col = s.alive ? (s.team === 'alpha' ? '#24eeff' : '#ff623d') : '#666';
      return `<div class="sq-row" style="color:${col}"><span>${s.role.toUpperCase()} · ${tag}</span><span>${s.alive ? `${s.hp} HP` : 'OFFLINE'} (${s.kills}K)</span></div>`;
    })
    .join('');
}

// WebSocket Client
const net = new SquadNetClient({
  onConnect() {
    elNetStatus.textContent = 'ONLINE · 3v3 MULTIPLAYER READY (OPEN 2ND TAB TO JOIN)';
    elNetStatus.style.color = '#36f0a8';
  },
  onOffline() {
    elNetStatus.textContent = 'OFFLINE SOLO 3v3 (5 AI SQUADMATES/ENEMIES)';
    elNetStatus.style.color = '#ffaa44';
  },
  onRoster(r) {
    roster = r;
    for (const [sid, info] of Object.entries(r.slots)) {
      if (units[sid]) units[sid].setRosterInfo(info, net.clientId);
    }
    renderLobbySlots();
    updateSquadHUD();
    if (r.winner) showMatchWinner(r.winner);
  },
  onClaimResult(res) {
    if (!res.ok) {
      elBootStatus.textContent = `SLOT ERROR: ${res.reason}`;
      return;
    }
    mySlot = res.slot;
    const u = getLocalUnit();
    if (u) {
      u.isLocal = true;
      u.thirdPerson = true;
      u.refreshTag();
      elUnitRole.textContent = `${u.team.toUpperCase()} SQUAD // ${u.cfg.name}`;
      elUnitTitle.textContent = `${u.callsign} (${u.slot.toUpperCase()})`;
      elWeaponName.textContent = u.cfg.weaponName;
      pushLog(`DEPLOYED AS ${u.team.toUpperCase()} ${u.cfg.name} (${u.cfg.weaponName})`, 'ok');
    }
    inMatch = true;
    elLobby.style.display = 'none';
    updateSquadHUD();
    tryPointerLock();
  },
  onRemoteState(msg) {
    const u = units[msg.slot];
    if (u && !u.isLocal) u.applyNetState(msg);
  },
  onBotBatch(bots) {
    for (const b of bots) {
      const u = units[b.slot];
      if (u && !u.isLocal && !u.owner) u.applyNetState(b);
    }
  },
  onRemoteFire(msg) {
    const start = new THREE.Vector3(...msg.muzzle);
    const end = new THREE.Vector3(...msg.end);
    const col = msg.team === 'alpha' ? 0x54f0ff : 0xff6e38;
    spawnGaussTracer(start, end, col, 0.12);
    if (msg.hitPt) spawnSparks(new THREE.Vector3(...msg.hitPt), col, 7);
    const local = getLocalUnit();
    const dist = local ? start.distanceTo(local.position) : 10;
    audio.playGaussFire(msg.charge || 0.6, dist);
  },
  onDamage(msg) {
    const tgt = units[msg.target];
    const atk = units[msg.attacker];
    if (tgt) {
      tgt.hp = msg.hp;
      tgt.alive = msg.alive;
      tgt.refreshTag();
      if (tgt.isLocal) {
        damageFlashAlpha = 0.62;
        tgt.recoilPitch += (Math.random() - 0.3) * 0.04;
        audio.playMetalImpact(msg.crit, 0.5);
        if (!tgt.alive) elRespawnBanner.style.display = 'block';
      }
    }
    if (msg.scores) roster.scores = msg.scores;
    if (msg.killed && atk && tgt) {
      spawnSparks(tgt.position.clone().add(new THREE.Vector3(0, 0.7, 0)), 0xff6622, 20);
      pushLog(`${atk.callsign} [${atk.role.toUpperCase()}] ELIMINATED ${tgt.callsign} [${tgt.role.toUpperCase()}]${msg.crit ? ' (CRIT)' : ''}`, atk.team === getLocalUnit()?.team ? 'ok' : 'warn');
    }
    updateSquadHUD();
    if (msg.winner) showMatchWinner(msg.winner);
  },
  onRespawn(msg) {
    const u = units[msg.slot];
    if (u) {
      u.respawnAt(msg.spawn, msg.yaw);
      if (u.isLocal) {
        elRespawnBanner.style.display = 'none';
        pushLog(`CHASSIS REDEPLOYED AT ${u.team.toUpperCase()} BASE`, 'ok');
      }
    }
    updateSquadHUD();
  },
  onRematch() {
    elEndOverlay.style.display = 'none';
    elRespawnBanner.style.display = 'none';
    for (const [sid, s] of Object.entries(DEFAULT_SLOTS)) {
      if (units[sid]) units[sid].respawnAt(s.spawn, s.yaw);
    }
    pushLog('NEW 3v3 SQUAD MATCH STARTED!', 'ok');
  },
});

function showMatchWinner(team) {
  elEndOverlay.style.display = 'flex';
  elEndTitle.textContent = `TEAM ${team.toUpperCase()} VICTORY!`;
  elEndTitle.style.color = team === 'alpha' ? '#24eeff' : '#ff623d';
  elEndBody.textContent = `FINAL SCORE — ALPHA ${roster.scores.alpha} : ${roster.scores.bravo} BRAVO`;
  if (document.pointerLockElement) document.exitPointerLock();
}

// Shot Resolution (used by Local Player & Host AI Bots)
function resolveSquadShot(shot) {
  const atk = shot.attacker;
  raycaster.set(shot.origin, shot.direction);
  raycaster.far = 95.0;
  const hits = raycaster.intersectObjects(level.shootableMeshes, false).filter((h) => {
    // Ignore shooter's own hitboxes!
    return h.object.userData?.unit !== atk;
  });

  let endPt = shot.origin.clone().addScaledVector(shot.direction, 72.0);
  let hitPtArr = null;

  if (hits.length > 0) {
    const h = hits[0];
    endPt = h.point;
    hitPtArr = [h.point.x, h.point.y, h.point.z];
    const ud = h.object.userData || {};

    if ((ud.type === 'unit_crit' || ud.type === 'unit_body') && ud.unit && ud.unit.alive) {
      const tgt = ud.unit;
      if (tgt.team !== atk.team) {
        const isCrit = ud.type === 'unit_crit';
        let baseDmg = atk.role === 'h1' ? (24 + shot.charge * 64) : atk.role === 'rover' ? 28 : 16;
        if (isCrit) baseDmg *= 1.85;
        const dmg = Math.round(baseDmg);
        spawnSparks(h.point, isCrit ? 0x44eeff : 0xffaa33, isCrit ? 16 : 9);
        if (atk.isLocal) {
          audio.playMetalImpact(isCrit, h.distance);
          showHitmarker(isCrit);
        }
        if (net.connected) {
          net.send({ type: 'hit', attacker: atk.slot, target: tgt.slot, damage: dmg, crit: isCrit });
        } else {
          // Offline solo mode damage handling
          applyOfflineHit(atk, tgt, dmg, isCrit);
        }
      }
    } else {
      spawnSparks(h.point, 0xc8d8e0, 5);
    }
  }

  const col = atk.team === 'alpha' ? 0x54f0ff : 0xff6e38;
  spawnGaussTracer(shot.muzzle, endPt, col, 0.11);
  if (atk.isLocal) {
    muzzleFlashTimer = 0.06;
    muzzleLight.intensity = 6.0;
  } else {
    const local = getLocalUnit();
    audio.playGaussFire(shot.charge, local ? shot.muzzle.distanceTo(local.position) : 12);
  }

  if (net.connected) {
    net.send({
      type: 'fire',
      slot: atk.slot,
      team: atk.team,
      charge: shot.charge,
      muzzle: [shot.muzzle.x, shot.muzzle.y, shot.muzzle.z],
      end: [endPt.x, endPt.y, endPt.z],
      hitPt: hitPtArr,
    });
  }
}

function applyOfflineHit(atk, tgt, dmg, isCrit) {
  tgt.hp = Math.max(0, tgt.hp - dmg);
  const killed = tgt.hp <= 0;
  if (killed) {
    tgt.alive = false;
    roster.slots[atk.slot].kills++;
    roster.scores[atk.team]++;
    setTimeout(() => {
      tgt.respawnAt(DEFAULT_SLOTS[tgt.slot].spawn, DEFAULT_SLOTS[tgt.slot].yaw);
      if (tgt.isLocal) elRespawnBanner.style.display = 'none';
      updateSquadHUD();
    }, 4500);
  }
  roster.slots[tgt.slot].hp = tgt.hp;
  roster.slots[tgt.slot].alive = tgt.alive;
  tgt.refreshTag();
  if (tgt.isLocal) {
    damageFlashAlpha = 0.6;
    if (!tgt.alive) elRespawnBanner.style.display = 'block';
  }
  if (killed) pushLog(`${atk.callsign} ELIMINATED ${tgt.callsign}${isCrit ? ' (CRIT)' : ''}`, atk.team === getLocalUnit()?.team ? 'ok' : 'warn');
  updateSquadHUD();
  if (roster.scores[atk.team] >= 15) showMatchWinner(atk.team);
}

// Load all 4 open-source GLB buffers with live download progress + automatic retry for internet tunnels!
async function bootAssets() {
  const loader = new GLTFLoader();
  const progress = { gauss: 0, h1: 0, g1: 0, rover: 0 };
  const updateProgressUI = (activeLabel) => {
    const doneMB = (progress.gauss + progress.h1 + progress.g1 + progress.rover) / (1024 * 1024);
    const pct = Math.min(99, Math.round((doneMB / 9.3) * 100));
    elDeployBtn.textContent = `LOADING 3D ROBOTS... ${pct}%`;
    elBootStatus.textContent = `DOWNLOADING ${activeLabel} (${doneMB.toFixed(1)} MB)...`;
  };

  const fetchBuf = async (key, url, label) => {
    for (let attempt = 1; attempt <= 3; attempt++) {
      try {
        updateProgressUI(label);
        const r = await fetch(url);
        if (!r.ok) throw new Error(`HTTP ${r.status} for ${url}`);
        if (!r.body || !r.body.getReader) {
          const ab = await r.arrayBuffer();
          progress[key] = ab.byteLength;
          updateProgressUI(label);
          return ab;
        }
        const reader = r.body.getReader();
        const chunks = [];
        let got = 0;
        while (true) {
          const { done, value } = await reader.read();
          if (done) break;
          chunks.push(value);
          got += value.byteLength;
          progress[key] = got;
          updateProgressUI(label);
        }
        const out = new Uint8Array(got);
        let off = 0;
        for (const c of chunks) { out.set(c, off); off += c.byteLength; }
        return out.buffer;
      } catch (err) {
        if (attempt === 3) throw err;
        elBootStatus.textContent = `RETRYING ${label} (${attempt}/3)...`;
        await new Promise((res) => setTimeout(res, 1200));
      }
    }
  };
  const parseBuf = (buf) => new Promise((res, rej) => loader.parse(buf.slice(0), './assets/', res, rej));

  try {
    const [gaussBuf, h1Buf, g1Buf, roverBuf] = await Promise.all([
      fetchBuf('gauss', './assets/gauss_carbine_8stage.glb?v=mp3', '8-STAGE GAUSS CARBINE'),
      fetchBuf('h1',    './assets/h1_policy_sim_rigged.glb?v=mp3', 'UNITREE H1 (14 MUJOCO IK CLIPS)'),
      fetchBuf('g1',    './assets/g1_patrol_sim_rigged.glb?v=mp3', 'UNITREE G1 (MUJOCO IK)'),
      fetchBuf('rover', './assets/dely_g2_rover.glb?v=mp3',        'DELY-G2 STARSHIP ROVER'),
    ]);

    // Attach 1st-person Gauss Carbine viewmodel
    const gaussParsed = await parseBuf(gaussBuf);
    const fpGun = gaussParsed.scene;
    fpGun.rotation.y = Math.PI / 2;
    fpGun.scale.setScalar(0.88);
    fpGun.traverse((o) => {
      if (o.isMesh && o.material && (o.material.name === 'Copper_Coil' || o.name.includes('CopperCoil'))) {
        o.material = o.material.clone();
        o.material.emissive = new THREE.Color(0x000000);
        coilMats.push(o.material);
      }
    });
    fpWeaponHolder.add(fpGun);

    elBootStatus.textContent = 'ASSEMBLING 3v3 ROBOTICS SQUADS (2x H1, 2x G1, 2x DELY-G2)...';
    const roleBufs = { h1: h1Buf, g1: g1Buf, rover: roverBuf };
    for (const [sid, info] of Object.entries(roster.slots)) {
      const inst = await parseBuf(roleBufs[info.role]);
      units[sid] = new SquadUnit(info, inst, scene, level, audio);
      units[sid].setRosterInfo(info, net.clientId);
    }

    assetsReady = true;
    elBootStatus.textContent = 'ALL 6 ROBOTS ONLINE — PICK A TEAM & ROBOT CLASS TO DEPLOY';
    elDeployBtn.disabled = false;
    elDeployBtn.textContent = 'DEPLOY INTO SELECTED SQUAD SLOT';
    renderLobbySlots();
  } catch (err) {
    console.error(err);
    elBootStatus.textContent = `LOAD ERROR: ${err.message}`;
  }
}

// Tactical 3v3 IFF Minimap Radar
function drawTacticalRadar(local) {
  const w = radarCanvas.width, h = radarCanvas.height;
  const cx = w / 2, cy = h / 2, scale = 2.4;
  radarCtx.fillStyle = 'rgba(10, 16, 20, 0.92)';
  radarCtx.fillRect(0, 0, w, h);

  radarCtx.strokeStyle = local.lidarActive ? 'rgba(34, 245, 200, 0.36)' : 'rgba(90, 130, 145, 0.22)';
  for (const rM of [10, 20, 30]) {
    radarCtx.beginPath();
    radarCtx.arc(cx, cy, rM * scale, 0, Math.PI * 2);
    radarCtx.stroke();
  }
  if (local.lidarActive) {
    radarCtx.strokeStyle = 'rgba(34, 245, 200, 0.72)';
    radarCtx.beginPath();
    radarCtx.arc(cx, cy, local.lidarWaveRadius * scale, 0, Math.PI * 2);
    radarCtx.stroke();
  }

  const cosY = Math.cos(local.yaw), sinY = Math.sin(local.yaw);
  const toR = (wx, wz) => {
    const dx = wx - local.position.x, dz = wz - local.position.z;
    return [cx + (dx * cosY - dz * sinY) * scale, cy + (dx * sinY + dz * cosY) * scale];
  };

  radarCtx.fillStyle = local.lidarActive ? 'rgba(34, 245, 200, 0.25)' : 'rgba(110, 135, 145, 0.20)';
  for (const c of level.colliders) {
    if (c.isRamp) continue;
    const pts = [toR(c.minX, c.minZ), toR(c.maxX, c.minZ), toR(c.maxX, c.maxZ), toR(c.minX, c.maxZ)];
    radarCtx.beginPath();
    radarCtx.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < 4; i++) radarCtx.lineTo(pts[i][0], pts[i][1]);
    radarCtx.closePath();
    radarCtx.fill();
  }

  // Draw all 6 squad units with role shapes (▲H1, ◆G1, ●Rover) & team colors!
  for (const u of Object.values(units)) {
    if (!u.alive || u.isLocal) continue;
    const [rx, ry] = toR(u.position.x, u.position.z);
    radarCtx.fillStyle = u.team === 'alpha' ? '#24eeff' : '#ff5232';
    radarCtx.beginPath();
    if (u.role === 'rover') {
      radarCtx.arc(rx, ry, 4.5, 0, Math.PI * 2);
    } else if (u.role === 'g1') {
      radarCtx.moveTo(rx, ry - 5); radarCtx.lineTo(rx + 4.5, ry); radarCtx.lineTo(rx, ry + 5); radarCtx.lineTo(rx - 4.5, ry);
    } else {
      radarCtx.moveTo(rx, ry - 5.5); radarCtx.lineTo(rx - 4.5, ry + 4.5); radarCtx.lineTo(rx + 4.5, ry + 4.5);
    }
    radarCtx.closePath();
    radarCtx.fill();
  }

  // Center local player chevron
  radarCtx.fillStyle = '#ffffff';
  radarCtx.beginPath();
  radarCtx.moveTo(cx, cy - 6); radarCtx.lineTo(cx - 4.5, cy + 5); radarCtx.lineTo(cx + 4.5, cy + 5);
  radarCtx.closePath();
  radarCtx.fill();
}

// Input & Lobby Events
function tryPointerLock() {
  try {
    const p = renderer.domElement.requestPointerLock?.();
    if (p && typeof p.catch === 'function') p.catch(() => {});
  } catch {}
}

elDeployBtn.addEventListener('click', async () => {
  if (!assetsReady) return;
  await audio.init();
  const cs = (elCallsign.value || 'JONES-01').trim();
  if (net.connected) {
    net.send({ type: 'claim', slot: selectedSlot, callsign: cs });
  } else {
    // Offline solo mode instant claim
    for (const u of Object.values(units)) u.isLocal = false;
    mySlot = selectedSlot;
    roster.slots[mySlot].owner = 'offline_local';
    roster.slots[mySlot].callsign = cs;
    const u = getLocalUnit();
    u.setRosterInfo(roster.slots[mySlot], 'offline_local');
    u.thirdPerson = true;
    elUnitRole.textContent = `${u.team.toUpperCase()} SQUAD // ${u.cfg.name}`;
    elUnitTitle.textContent = `${u.callsign} (${u.slot.toUpperCase()})`;
    elWeaponName.textContent = u.cfg.weaponName;
    inMatch = true;
    elLobby.style.display = 'none';
    updateSquadHUD();
    tryPointerLock();
  }
});

document.getElementById('rematch-btn').addEventListener('click', () => {
  if (net.connected) net.send({ type: 'rematch' });
  else window.location.reload();
});

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

window.addEventListener('contextmenu', (e) => e.preventDefault());

window.addEventListener('keydown', (e) => {
  if (document.activeElement === elCallsign) return;
  keys[e.code] = true;
  if (!inMatch) return;
  const local = getLocalUnit();
  if (!local) return;
  if (e.code === 'KeyC' && local.cfg.canCrouch) local.crouched = !local.crouched;
  if (e.code === 'KeyV') local.thirdPerson = !local.thirdPerson;
  if (e.code === 'KeyL') {
    local.lidarActive = !local.lidarActive;
    if (local.lidarActive) { local.lidarWaveRadius = 1.0; audio.playLidarPing(); }
  }
  if (e.code === 'KeyM') {
    // Open Squad Switcher anytime to swap between H1, G1, or DELY-G2 Starship Rover!
    inMatch = false;
    elLobby.style.display = 'flex';
    if (document.pointerLockElement) document.exitPointerLock();
    renderLobbySlots();
  }
});
window.addEventListener('keyup', (e) => { keys[e.code] = false; });

window.addEventListener('mousemove', (e) => {
  if (!inMatch) return;
  const local = getLocalUnit();
  if (!local || !local.alive) return;
  if (document.pointerLockElement !== renderer.domElement && !dragLooking) return;
  local.yaw -= e.movementX * 0.0022;
  local.pitch = THREE.MathUtils.clamp(local.pitch - e.movementY * 0.0022, local.cfg.minPitch, local.cfg.maxPitch);
});

window.addEventListener('mousedown', (e) => {
  if (!inMatch) return;
  const local = getLocalUnit();
  if (!local || !local.alive) return;
  if (e.button === 2) { dragLooking = true; return; }
  if (e.button === 0) {
    if (document.pointerLockElement !== renderer.domElement) tryPointerLock();
    local.startCharge();
  }
});

window.addEventListener('mouseup', (e) => {
  if (e.button === 2) dragLooking = false;
  if (!inMatch) return;
  const local = getLocalUnit();
  if (!local) return;
  if (e.button === 0) local.releaseFire(camera, muzzleLight, resolveSquadShot);
});

// Main Simulation & Network Sync Loop
let lastT = performance.now();

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, (now - lastT) / 1000);
  lastT = now;

  level.radarDish.rotation.y += dt * 0.45;
  const unitList = Object.values(units);
  const local = getLocalUnit();

  if (assetsReady) {
    // 1) Update Local Human Unit
    if (local && inMatch) {
      local.updateLocal(dt, keys, camera, fpWeaponHolder, coilMats, muzzleLight, resolveSquadShot);
    } else if (!inMatch) {
      // Orbit preview camera over Sector 01 battlefield while in 3v3 Squad Lobby!
      const ang = now * 0.00018;
      camera.position.set(Math.cos(ang) * 28, 14, Math.sin(ang) * 28);
      camera.lookAt(0, 1.5, 2);
    }

    // 2) Update all other 5 squad units (AI Bot if Host & unclaimed; Remote Interpolation otherwise)
    const botStatesToSend = [];
    for (const u of unitList) {
      if (u.isLocal) continue;
      if (!u.owner && net.isHost) {
        u.updateBot(dt, unitList, raycaster, resolveSquadShot);
        botStatesToSend.push(u.serializeState());
      } else {
        u.updateRemote(dt);
      }
    }

    // 3) Network sync at 25 Hz
    netSendAccum += dt;
    if (net.connected && netSendAccum >= 0.04) {
      netSendAccum = 0;
      if (local && inMatch) {
        net.send({ type: 'state', ...local.serializeState() });
      }
      if (net.isHost && botStatesToSend.length > 0) {
        net.send({ type: 'bot_batch', bots: botStatesToSend });
      }
    }

    // 4) Update Local HUD, Battery Crates, LiDAR & Crosshair Rangefinder
    if (local && inMatch) {
      // Salvageable battery crates
      for (const b of level.batteryPickups) {
        if (b.collected) continue;
        b.group.rotation.y += dt * 1.4;
        if (local.alive && b.position.distanceTo(local.position) < 1.7) {
          b.collected = true;
          b.group.visible = false;
          local.batteryWh = Math.min(local.cfg.maxBattery, local.batteryWh + 260);
          local.ammoSlugs = Math.min(60, local.ammoSlugs + 16);
          audio.playBatteryPickup();
          pushLog('SALVAGED 67.2V CELL (+260Wh / +16 SLUGS)', 'ok');
          setTimeout(() => { b.collected = false; b.group.visible = true; }, 18000);
        }
      }

      if (local.lidarActive) {
        level.matLidarEdge.opacity = THREE.MathUtils.lerp(level.matLidarEdge.opacity, 0.56, dt * 6);
        lidarRing.position.set(local.position.x, local.position.y + 0.12, local.position.z);
        lidarRing.scale.setScalar(Math.max(0.5, local.lidarWaveRadius));
        lidarRingMat.opacity = Math.max(0, 0.62 * (1 - local.lidarWaveRadius / 42));
      } else {
        level.matLidarEdge.opacity = THREE.MathUtils.lerp(level.matLidarEdge.opacity, 0, dt * 8);
        lidarRingMat.opacity = 0;
      }

      // Crosshair laser rangefinder & IFF target tag
      const aimDir = new THREE.Vector3(0, 0, -1).applyQuaternion(camera.quaternion);
      raycaster.set(camera.position, aimDir);
      raycaster.far = 85;
      const lookHits = raycaster.intersectObjects(level.shootableMeshes, false).filter((h) => h.object.userData?.unit !== local);
      if (lookHits.length > 0) {
        elRange.textContent = `RNG ${lookHits[0].distance.toFixed(1)}m`;
        const u = lookHits[0].object.userData?.unit;
        if (u && u.alive) {
          const isAlly = u.team === local.team;
          const critTxt = lookHits[0].object.userData.type === 'unit_crit' ? ' [CRIT]' : '';
          elTargetTag.textContent = `${isAlly ? 'ALLY' : 'HOSTILE'} · ${u.callsign} (${u.hp}HP)${critTxt}`;
          elTargetTag.style.color = isAlly ? '#24eeff' : '#ff5232';
        } else {
          elTargetTag.textContent = '';
        }
      } else {
        elRange.textContent = 'RNG >85m';
        elTargetTag.textContent = '';
      }

      // Telemetry Bars
      const hpPct = Math.round((local.hp / local.maxHp) * 100);
      const battPct = Math.round((local.batteryWh / local.cfg.maxBattery) * 100);
      elIntegrity.textContent = `${local.hp} HP`;
      elIntegrityBar.style.width = `${hpPct}%`;
      elBattery.textContent = `${Math.round(local.batteryWh)} Wh`;
      elBatteryBar.style.width = `${battPct}%`;
      elCharge.textContent = `${Math.round(local.chargeLevel * 450)}V`;
      elChargeBar.style.width = `${Math.round(local.chargeLevel * 100)}%`;
      elHeat.textContent = local.overheated ? 'OVERHEAT' : `${Math.round(local.coilHeat)}%`;
      elHeatBar.style.width = `${Math.round(local.coilHeat)}%`;
      elSlugs.textContent = `${local.ammoSlugs}`;
      elStance.textContent = local.stanceLabel;
      elCamMode.textContent = local.thirdPerson ? `3RD (${local.role.toUpperCase()})` : `1ST (${local.role.toUpperCase()})`;
      elLidar.textContent = local.lidarActive ? 'LIDAR: ACTIVE' : 'LIDAR: STANDBY';
      elLidar.style.color = local.lidarActive ? '#22f5c8' : '#7b92a0';

      drawTacticalRadar(local);
    }
  }

  // VFX decay
  for (let i = tracers.length - 1; i >= 0; i--) {
    tracers[i].life -= dt;
    if (tracers[i].life <= 0) {
      scene.remove(tracers[i].line);
      tracers[i].line.geometry.dispose();
      tracers[i].mat.dispose();
      tracers.splice(i, 1);
    } else {
      tracers[i].mat.opacity = tracers[i].life / tracers[i].maxLife;
    }
  }
  for (let i = sparks.length - 1; i >= 0; i--) {
    sparks[i].life -= dt;
    if (sparks[i].life <= 0) {
      scene.remove(sparks[i].mesh);
      sparks.splice(i, 1);
    } else {
      sparks[i].vel.y -= 12 * dt;
      sparks[i].mesh.position.addScaledVector(sparks[i].vel, dt);
    }
  }
  if (hitmarkerTimer > 0) { hitmarkerTimer -= dt; if (hitmarkerTimer <= 0) elHitmarker.style.opacity = '0'; }
  if (damageFlashAlpha > 0) { damageFlashAlpha = Math.max(0, damageFlashAlpha - dt * 1.8); elDamageFlash.style.opacity = `${damageFlashAlpha}`; }
  if (muzzleFlashTimer > 0) { muzzleFlashTimer -= dt; if (muzzleFlashTimer <= 0) muzzleLight.intensity = 0; }

  renderer.render(scene, camera);
}

net.connect();
bootAssets();
requestAnimationFrame(animate);
