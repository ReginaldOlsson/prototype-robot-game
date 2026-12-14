import * as THREE from '../vendor/three.module.js';
import { resolveWorldCollision } from './level.js';

/**
 * Unified 3v3 Tactical Squad Unit
 * Supports all 3 real-world open-source robot roles across both Team ALPHA (Cyan) & Team BRAVO (Orange-Red):
 *   - 'h1'    : Unitree H1 (1.81m Assault Humanoid · 10 MuJoCo IK clips · 8-Stage Variable-Charge Gauss Carbine · 100 HP)
 *   - 'g1'    : Unitree G1 (1.32m Agile Skirmisher · MuJoCo IK walk/aim · Rapid 4-Stage Gauss PDW · 90 HP)
 *   - 'rover' : DELY-G2 Starship Delivery Robot (0.61m 6-Wheel Armored UGV · Twin Alternating Flank 8-Stage Gauss Pods · 150 HP)
 *
 * Each unit can seamlessly switch between:
 *   - LOCAL_PLAYER  (keyboard + mouse + 1st/3rd person view + Livox LiDAR)
 *   - REMOTE_HUMAN  (interpolated live over WebSocket from another player's tab/device)
 *   - AI_BOT        (team-aware squad AI filling any empty slot)
 */

const ROLE_CONFIG = {
  h1: {
    name: 'UNITREE H1',
    weaponName: '8-STAGE GAUSS CARBINE',
    maxHp: 100,
    maxBattery: 864,
    eyeStand: 1.66,
    eyeCrouch: 1.22,
    radius: 0.36,
    height: 1.82,
    // Kept within ~2x of the MuJoCo clip speeds (LOCOMOTION below) so planted feet don't skate.
    walkSpeed: 2.0,
    sprintSpeed: 3.8,
    crouchSpeed: 1.2,
    canJump: true,
    canCrouch: true,
    minPitch: -1.22,
    maxPitch: 1.22,
    thirdPersonBack: 3.15,
    thirdPersonUp: 0.42,
    tagHeight: 2.12,
  },
  g1: {
    name: 'UNITREE G1',
    weaponName: '4-STAGE GAUSS PDW',
    maxHp: 90,
    maxBattery: 650,
    eyeStand: 1.24,
    eyeCrouch: 0.96,
    radius: 0.32,
    height: 1.36,
    // G1 only has a 0.89 m/s walk clip; a faster G1 needs a run clip from tools/g1_mujoco_ik.py.
    walkSpeed: 1.6,
    sprintSpeed: 2.4,
    crouchSpeed: 1.0,
    canJump: true,
    canCrouch: true,
    minPitch: -1.22,
    maxPitch: 1.22,
    thirdPersonBack: 2.75,
    thirdPersonUp: 0.35,
    tagHeight: 1.66,
  },
  rover: {
    name: 'DELY-G2 STARSHIP ROVER',
    weaponName: 'TWIN FLANK 8-STAGE GAUSS',
    maxHp: 150,
    maxBattery: 1200,
    eyeStand: 0.54,
    eyeCrouch: 0.54,
    radius: 0.44,
    height: 0.64,
    walkSpeed: 5.1,
    sprintSpeed: 7.3,
    crouchSpeed: 3.0,
    canJump: false,
    canCrouch: false,
    minPitch: -0.34, // Realistic low-profile flank Gauss vertical pitch clamp!
    maxPitch: 0.44,
    thirdPersonBack: 2.35,
    thirdPersonUp: 0.62,
    tagHeight: 1.15,
  },
};

// In-place MuJoCo locomotion clips: the ground speed (m/s) and direction each one was solved at,
// measured from the planted foot in the shipped GLBs. angle: 0 = forward, +PI/2 = right.
// Playback rate = actual speed / clip speed, so feet stay planted at any speed.
const LOCOMOTION = {
  h1: {
    walk: [
      { name: 'Walk_Aim', angle: 0, speed: 1.146 },
      { name: 'Walk_Diag_FR', angle: 0.559, speed: 1.082 },
      { name: 'Walk_Diag_FL', angle: -0.559, speed: 1.082 },
      { name: 'Strafe_Walk_Right', angle: Math.PI / 2, speed: 0.945 },
      { name: 'Strafe_Walk_Left', angle: -Math.PI / 2, speed: 0.945 },
    ],
    run: [
      { name: 'Run_Tactical', angle: 0, speed: 2.837 },
      { name: 'Run_Diag_FR', angle: 0.543, speed: 1.754 },
      { name: 'Run_Diag_FL', angle: -0.543, speed: 1.754 },
    ],
    crouch: [{ name: 'Crouch_Stealth', angle: 0, speed: 0.648 }],
    runAbove: 2.4, // switch walk -> run clips above this speed (with +-0.2 hysteresis)
    idle: 'Aim_Sweep_Recoil',
    idleScale: 0.25,
    turnLeft: 'Turn_Left_Pivot',
    turnRight: 'Turn_Right_Pivot',
    feet: ['left_ankle_link', 'right_ankle_link'],
  },
  g1: {
    walk: [{ name: 'G1_Patrol_Walk', angle: 0, speed: 0.894 }],
    run: [],
    crouch: null,
    runAbove: Infinity,
    idle: 'G1_Combat_Aim',
    idleScale: 0.85,
    feet: ['left_ankle_roll_link', 'right_ankle_roll_link'],
  },
};
const IDLE_SPEED = 0.12; // below this the robot is standing, not stepping
const FOOT_CONTACTS = new Map(); // role -> { clipName: { down: [t], up: [t] } }, shared by all units of a role

// DELY-G2 skid-steer geometry (from the Wheel_L_* / Wheel_R_* nodes in dely_g2_rover.glb)
const ROVER_WHEEL_RADIUS = 0.112;
const ROVER_HALF_TRACK = 0.236;
const ROVER_TURN_RATE = 1.9; // rad/s hull turn on A/D

// Keep only the part of a velocity component that actually happened after collision:
// pushing into a wall leaves 0, never a phantom speed that keeps the legs walking.
function clampToActual(v, actual) {
  if (v > 0) return Math.max(0, Math.min(v, actual));
  if (v < 0) return Math.min(0, Math.max(v, actual));
  return 0;
}

function makeCallsignSprite(text, teamColorHex) {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 64;
  const ctx = c.getContext('2d');
  const tex = new THREE.CanvasTexture(c);
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(1.55, 0.38, 1);

  function redraw(label, hp, maxHp, isHuman) {
    ctx.clearRect(0, 0, 256, 64);
    ctx.fillStyle = 'rgba(8, 14, 20, 0.78)';
    ctx.fillRect(10, 6, 236, 46);
    ctx.strokeStyle = teamColorHex;
    ctx.lineWidth = 2;
    ctx.strokeRect(10, 6, 236, 46);
    ctx.fillStyle = isHuman ? '#ffffff' : '#bfd4e0';
    ctx.font = 'bold 17px monospace';
    ctx.textAlign = 'center';
    ctx.fillText(label.slice(0, 18), 128, 28);
    // HP bar
    ctx.fillStyle = 'rgba(255,255,255,0.16)';
    ctx.fillRect(24, 36, 208, 9);
    const pct = Math.max(0, Math.min(1, hp / Math.max(1, maxHp)));
    ctx.fillStyle = teamColorHex;
    ctx.fillRect(24, 36, 208 * pct, 9);
    tex.needsUpdate = true;
  }

  redraw(text, 100, 100, false);
  return { sprite, redraw };
}

export class SquadUnit {
  constructor(slotInfo, gltfInstance, scene, level, audio) {
    this.slot = slotInfo.slot;
    this.team = slotInfo.team; // 'alpha' | 'bravo'
    this.role = slotInfo.role; // 'h1' | 'g1' | 'rover'
    this.cfg = ROLE_CONFIG[this.role];
    this.scene = scene;
    this.level = level;
    this.audio = audio;

    this.owner = slotInfo.owner || null;
    this.callsign = slotInfo.callsign || slotInfo.label;
    this.isLocal = false;

    this.spawnPos = new THREE.Vector3(...slotInfo.spawn);
    this.spawnYaw = slotInfo.yaw;

    this.position = this.spawnPos.clone();
    this.velocity = new THREE.Vector3();
    this.yaw = this.spawnYaw;
    this.pitch = -0.04;
    this.hp = this.cfg.maxHp;
    this.maxHp = this.cfg.maxHp;
    this.alive = true;

    // Power, weapon, & stance telemetry (used when LOCAL)
    this.batteryWh = this.cfg.maxBattery;
    this.ammoSlugs = this.role === 'rover' ? 60 : this.role === 'g1' ? 48 : 36;
    this.coilHeat = 0.0;
    this.overheated = false;
    this.charging = false;
    this.chargeLevel = 0.0;
    this.fireCooldown = 0.0;
    this.nextPod = 1; // for DELY-G2 alternating Left/Right flank Gauss pods
    this.lidarActive = false;
    this.lidarWaveRadius = 0.0;
    this.thirdPerson = true; // Default 3rd-person in 3v3 squad mode so you see your H1/G1/Rover immediately (toggle V!)
    this.crouched = false;
    this.sprinting = false;
    this.grounded = true;
    this.landingTimer = 0.0;
    this.isRunningJump = false;
    this.prevYaw = this.yaw;
    this.turnDir = 0;
    this.turnHoldTimer = 0.0;
    this.recoilPitch = 0.0;
    this.recoilKick = 0.0;
    this.fallProgress = 0.0;
    this.stanceLabel = 'READY';

    // Locomotion animation state (driven by actual motion, see _animateLocomotion)
    this.locoClip = null;
    this.locoDir = 1;
    this.locoRunning = false;
    this.modelYawOffset = 0; // body turned toward travel direction when no clip covers it
    this.stepPrevT = null;
    this.stepPrevClip = null;

    // DELY-G2 drive state
    this.driveSpeed = 0; // signed speed along the hull axis (no side-slip)
    this.wheelAngleL = 0;
    this.wheelAngleR = 0;
    this.botSpeed = 0;

    // Remote interpolation targets
    this.netTargetPos = this.position.clone();
    this.netTargetYaw = this.yaw;
    this.netAnim = null;
    this.netAnimTime = 0;
    this.netTimeScale = 1;
    this.netYawOffset = 0;
    this.netWheelL = 0;
    this.netWheelR = 0;

    // Root & 3D Open-Source Robot Model
    this.root = new THREE.Group();
    this.root.position.copy(this.position);
    this.scene.add(this.root);

    this.model = gltfInstance.scene;
    // Blender +X forward -> rotate -PI/2 around Y so Three.js +Z is forward!
    this.model.rotation.y = -Math.PI / 2;
    this.model.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });
    this.root.add(this.model);

    // Team IFF Visual Indicator (ground ring + top beacon color: Cyan for ALPHA, Orange-Red for BRAVO)
    this.teamHex = this.team === 'alpha' ? 0x1ee6ff : 0xff5232;
    this.teamCss = this.team === 'alpha' ? '#24eeff' : '#ff5a3a';
    const iffRing = new THREE.Mesh(
      new THREE.RingGeometry(this.cfg.radius + 0.08, this.cfg.radius + 0.16, 28),
      new THREE.MeshBasicMaterial({ color: this.teamHex, side: THREE.DoubleSide, transparent: true, opacity: 0.72 })
    );
    iffRing.rotation.x = -Math.PI / 2;
    iffRing.position.y = 0.03;
    this.root.add(iffRing);

    // Floating overhead callsign & HP bar
    this.tag = makeCallsignSprite(this.callsign, this.teamCss);
    this.tag.sprite.position.set(0, this.cfg.tagHeight, 0);
    this.root.add(this.tag.sprite);

    // Role-specific animation / wheel rig
    this.mixer = null;
    this.actions = {};
    this.activeActionName = null;
    this.wheelsL = [];
    this.wheelsR = [];
    this.lasers = [];

    if (this.role === 'rover') {
      this.model.traverse((o) => {
        if (!o.name || !o.name.endsWith('_Root')) return;
        if (o.name.startsWith('Wheel_L_')) this.wheelsL.push(o);
        else if (o.name.startsWith('Wheel_R_')) this.wheelsR.push(o);
      });
      // Twin flank aiming lasers (team colored!)
      for (const sx of [-0.26, 0.26]) {
        const lGeo = new THREE.BufferGeometry().setFromPoints([
          new THREE.Vector3(sx, 0.37, 0.26),
          new THREE.Vector3(sx, 0.37, 13.0),
        ]);
        const line = new THREE.Line(
          lGeo,
          new THREE.LineBasicMaterial({ color: this.teamHex, transparent: true, opacity: 0.55 })
        );
        line.visible = false;
        this.root.add(line);
        this.lasers.push(line);
      }
    } else if (gltfInstance.animations && gltfInstance.animations.length > 0) {
      this.mixer = new THREE.AnimationMixer(this.model);
      for (const clip of gltfInstance.animations) {
        const act = this.mixer.clipAction(clip);
        if (clip.name === 'Jump_Tactical' || clip.name === 'Jump_Run_Fast') {
          act.setLoop(THREE.LoopOnce, 1);
          act.clampWhenFinished = true;
        }
        this.actions[clip.name] = act;
      }
      this._measureFootContacts();
      this._playAction(LOCOMOTION[this.role].idle, 0.0, LOCOMOTION[this.role].idleScale);
    }

    // Localized Hitboxes (Crit Head/Visor + Main Body)
    if (this.role === 'rover') {
      this.critHit = this._makeHitBox(0.46, 0.18, 0.18, [0, 0.48, 0.31], 'unit_crit');
      this.bodyHit = this._makeHitBox(0.68, 0.56, 0.72, [0, 0.32, 0.0], 'unit_body');
    } else if (this.role === 'g1') {
      this.critHit = this._makeHitBox(0.30, 0.28, 0.30, [0, 1.24, 0.03], 'unit_crit');
      this.bodyHit = this._makeHitBox(0.50, 0.96, 0.40, [0, 0.62, 0.0], 'unit_body');
    } else {
      this.critHit = this._makeHitBox(0.32, 0.32, 0.32, [0, 1.66, 0.03], 'unit_crit');
      this.bodyHit = this._makeHitBox(0.54, 1.32, 0.44, [0, 0.86, 0.0], 'unit_body');
    }
    this.level.shootableMeshes.push(this.critHit, this.bodyHit);

    // Tactical Bot AI state
    this.botWaypoints = this._buildTeamWaypoints();
    this.botWpIdx = Math.floor(Math.random() * this.botWaypoints.length);
    this.botBurstLeft = 0;
    this.botBurstTimer = 0;
    this.botFireCd = 0.6 + Math.random() * 0.8;
  }

  _makeHitBox(w, h, d, pos, hitType) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), new THREE.MeshBasicMaterial({ visible: false }));
    m.position.set(...pos);
    m.userData = { type: hitType, unit: this };
    this.root.add(m);
    return m;
  }

  _buildTeamWaypoints() {
    // Tactical routes across the Sector 01 Proving Ground yard
    if (this.role === 'rover') {
      return this.team === 'alpha'
        ? [[-8, 20], [8, 16], [10, -8], [-10, -14], [-8, 6]]
        : [[10, -18], [-10, -16], [-10, 10], [8, 14], [10, -4]];
    }
    return this.team === 'alpha'
      ? [[-16, 14], [-18, -10], [-4, -18], [12, -12], [14, 14]]
      : [[16, -16], [18, 10], [4, 18], [-12, 12], [-16, -12]];
  }

  get eyeY() {
    return this.position.y + (this.crouched ? this.cfg.eyeCrouch : this.cfg.eyeStand);
  }

  refreshTag() {
    const prefix = this.isLocal ? '[YOU] ' : this.owner ? '' : '[BOT] ';
    this.tag.redraw(`${prefix}${this.callsign}`, this.hp, this.maxHp, Boolean(this.owner));
    this.tag.sprite.visible = this.alive && !this.isLocal;
  }

  setRosterInfo(info, localClientId) {
    this.owner = info.owner;
    this.callsign = info.callsign;
    this.isLocal = Boolean(info.owner && info.owner === localClientId);
    this.hp = info.hp;
    this.alive = info.alive;
    this.refreshTag();
  }

  respawnAt(spawnArr, yawVal) {
    this.position.set(spawnArr[0], spawnArr[1], spawnArr[2]);
    this.velocity.set(0, 0, 0);
    this.yaw = yawVal;
    this.pitch = -0.04;
    this.hp = this.maxHp;
    this.batteryWh = this.cfg.maxBattery;
    this.ammoSlugs = this.role === 'rover' ? 60 : this.role === 'g1' ? 48 : 36;
    this.coilHeat = 0;
    this.overheated = false;
    this.alive = true;
    this.fallProgress = 0;
    this.driveSpeed = 0;
    this.botSpeed = 0;
    this.locoClip = null;
    this.modelYawOffset = 0;
    this.netYawOffset = 0;
    this.model.rotation.set(0, -Math.PI / 2, 0);
    this.root.rotation.set(0, this.yaw + Math.PI, 0);
    this.root.position.copy(this.position);
    this.netTargetPos.copy(this.position);
    this.netTargetYaw = this.yaw;
    this.refreshTag();
  }

  _playAction(name, fadeSec = 0.14, timeScale = 1.0) {
    const next = this.actions[name];
    if (!next) return;
    next.enabled = true;
    next.timeScale = timeScale;
    if (this.activeActionName === name) {
      next.setEffectiveWeight(1.0);
      if (!next.isRunning()) next.play();
      return;
    }
    const prev = this.activeActionName ? this.actions[this.activeActionName] : null;
    next.reset().setEffectiveWeight(1.0).play();
    if (prev && fadeSec > 0 && prev.timeScale !== 0) {
      next.crossFadeFrom(prev, fadeSec, false);
    } else if (prev) {
      prev.stop();
    }
    this.activeActionName = name;
  }

  _scrubAction(name, targetTime) {
    const act = this.actions[name];
    if (!act) return;
    if (this.activeActionName !== name) {
      for (const [k, a] of Object.entries(this.actions)) if (k !== name) a.stop();
      act.reset().play();
      this.activeActionName = name;
    }
    act.enabled = true;
    act.paused = false;
    act.setEffectiveWeight(1.0);
    act.timeScale = 0.0;
    act.time = targetTime;
    this.mixer.update(0.0);
  }

  /**
   * Samples each locomotion clip once per role to find when each foot touches down / lifts off,
   * so footstep sounds land on the actual foot strike.
   */
  _measureFootContacts() {
    const tbl = LOCOMOTION[this.role];
    if (FOOT_CONTACTS.has(this.role)) {
      this.footContacts = FOOT_CONTACTS.get(this.role);
      return;
    }
    const feet = [];
    this.model.traverse((o) => { if (o.isBone && tbl.feet.includes(o.name)) feet.push(o); });
    const contacts = {};
    if (feet.length === 2) {
      const v = new THREE.Vector3();
      const N = 72;
      for (const c of [...tbl.walk, ...tbl.run, ...(tbl.crouch || [])]) {
        const act = this.actions[c.name];
        if (!act) continue;
        this.mixer.stopAllAction();
        act.reset().setEffectiveWeight(1.0).play();
        const dur = act.getClip().duration;
        const heights = [[], []];
        for (let i = 0; i < N; i++) {
          act.time = (dur * i) / N;
          this.mixer.update(0.0);
          for (let k = 0; k < 2; k++) heights[k].push(feet[k].getWorldPosition(v).y);
        }
        const down = [], up = [];
        for (const h of heights) {
          const floor = Math.min(...h) + 0.012;
          const starts = [], ends = [];
          for (let i = 0; i < N; i++) {
            const was = h[(i + N - 1) % N] < floor, is = h[i] < floor;
            if (is && !was) starts.push(i);
            if (!is && was) ends.push(i);
          }
          // Keep real stance phases only: the ankle grazes the threshold for a frame or two at toe-off.
          for (const s of starts) {
            const e = ends.map((x) => (x > s ? x : x + N)).sort((a, b) => a - b)[0];
            if (e === undefined || e - s < N * 0.12) continue;
            down.push((dur * s) / N);
            up.push((dur * (e % N)) / N);
          }
        }
        contacts[c.name] = { down, up };
      }
      this.mixer.stopAllAction();
    }
    FOOT_CONTACTS.set(this.role, contacts);
    this.footContacts = contacts;
  }

  /**
   * Picks the locomotion clip and playback rate from how the robot is actually moving
   * (local forward / right speed in m/s, after collision), not from which keys are held.
   * Standing still against a wall therefore idles instead of walking in place, and the
   * clip slows down with the robot when it stops.
   */
  _animateLocomotion(dt, fwdSpeed, rightSpeed) {
    const tbl = LOCOMOTION[this.role];
    const speed = Math.hypot(fwdSpeed, rightSpeed);
    let targetOffset = 0;

    if (speed < IDLE_SPEED) {
      this.locoClip = null;
      this.locoRunning = false;
      if (tbl.turnLeft && this.turnDir > 0) {
        this._playAction(tbl.turnLeft, 0.10, 1.25);
        this.stanceLabel = 'TURN_LEFT_PIVOT';
      } else if (tbl.turnRight && this.turnDir < 0) {
        this._playAction(tbl.turnRight, 0.10, 1.25);
        this.stanceLabel = 'TURN_RIGHT_PIVOT';
      } else {
        this._playAction(tbl.idle, 0.2, tbl.idleScale);
        this.stanceLabel = this.crouched ? 'CROUCH_READY' : 'AIM_READY';
      }
    } else {
      this.locoRunning = tbl.run.length > 0 && !this.crouched &&
        speed > tbl.runAbove + (this.locoRunning ? -0.2 : 0.2);
      const set = this.crouched && tbl.crouch ? tbl.crouch : this.locoRunning ? tbl.run : tbl.walk;
      const heading = Math.atan2(rightSpeed, fwdSpeed);

      // Nearest clip direction, played forward or in reverse; small bias keeps the current clip.
      let best = null;
      for (const c of set) {
        for (const dir of [1, -1]) {
          const diff = this._wrap(heading - (dir > 0 ? c.angle : c.angle + Math.PI));
          const sticky = this.locoClip === c && this.locoDir === dir ? 0.18 : 0;
          const reversePenalty = dir < 0 ? 0.05 : 0; // on a tie, prefer the clip authored for that direction
          const cost = Math.abs(diff) - sticky + reversePenalty;
          if (!best || cost < best.cost) best = { c, dir, diff, cost };
        }
      }
      this.locoClip = best.c;
      this.locoDir = best.dir;
      // Turn the body by whatever angle the clip doesn't cover (e.g. G1 strafing, 45° vs 32° diagonals)
      targetOffset = THREE.MathUtils.clamp(best.diff, -Math.PI / 2, Math.PI / 2);
      this._playAction(best.c.name, 0.16, (best.dir * speed) / best.c.speed);
      this.stanceLabel = `${best.c.name.toUpperCase()}${best.dir < 0 ? '_REV' : ''} ${speed.toFixed(1)}m/s`;
    }

    this.modelYawOffset = this._lerpAngle(this.modelYawOffset, targetOffset, 1 - Math.exp(-10 * dt));
    this.model.rotation.y = -Math.PI / 2 - this.modelYawOffset;
  }

  // Plays a servo step when the active locomotion clip passes a foot touchdown.
  _footstepTick() {
    const c = this.locoClip;
    const act = c ? this.actions[c.name] : null;
    const marks = c && this.footContacts ? this.footContacts[c.name] : null;
    if (!act || !marks) {
      this.stepPrevT = null;
      return;
    }
    const t = act.time;
    const prev = this.stepPrevClip === c ? this.stepPrevT : null;
    this.stepPrevT = t;
    this.stepPrevClip = c;
    if (prev === null || t === prev) return;
    // Played in reverse, the clip's lift-offs are the touchdowns.
    const fwd = act.timeScale >= 0;
    const crossed = (m) => fwd
      ? (t > prev ? m > prev && m <= t : m > prev || m <= t)
      : (t < prev ? m < prev && m >= t : m < prev || m >= t);
    if ((fwd ? marks.down : marks.up).some(crossed)) this.audio.playServoStep(this.sprinting, this.crouched);
  }

  // Skid-steer: each side's wheels roll at hull speed -/+ the turn contribution.
  _spinWheels(dt, fwdSpeed, yawRate) {
    this.wheelAngleL += ((fwdSpeed - yawRate * ROVER_HALF_TRACK) / ROVER_WHEEL_RADIUS) * dt;
    this.wheelAngleR += ((fwdSpeed + yawRate * ROVER_HALF_TRACK) / ROVER_WHEEL_RADIUS) * dt;
    this._applyWheelAngles();
  }

  _applyWheelAngles() {
    for (const w of this.wheelsL) w.rotation.z = -this.wheelAngleL;
    for (const w of this.wheelsR) w.rotation.z = -this.wheelAngleR;
  }

  // --- LOCAL HUMAN PLAYER CONTROL ---
  updateLocal(dt, keys, camera, fpWeaponHolder, coilMats, muzzleLight, onFire) {
    if (!this.alive) {
      this.charging = false;
      this.audio.updateChargeWhine(false, 0);
      this._animateDeathFall(dt);
      // Orbit gently above downed chassis while waiting 4.5s respawn
      camera.position.set(this.position.x + 2.5, this.position.y + 2.8, this.position.z + 2.5);
      camera.lookAt(this.position.x, this.position.y + 0.5, this.position.z);
      return;
    }

    if (this.fireCooldown > 0) this.fireCooldown -= dt;

    let fwdIn = 0, rightIn = 0;
    if (keys['KeyW']) fwdIn += 1;
    if (keys['KeyS']) fwdIn -= 1;
    if (keys['KeyD']) rightIn += 1;
    if (keys['KeyA']) rightIn -= 1;
    const isRover = this.role === 'rover';

    // Keyboard turn support (ArrowLeft / ArrowRight)
    if (keys['ArrowLeft']) this.yaw += 2.25 * dt;
    if (keys['ArrowRight']) this.yaw -= 2.25 * dt;
    // DELY-G2 is skid-steered: A/D turn the hull in place, it cannot move sideways.
    if (isRover) {
      this.yaw -= rightIn * ROVER_TURN_RATE * dt;
      rightIn = 0;
    }

    const yawRate = (this.yaw - this.prevYaw) / Math.max(dt, 0.001);
    this.prevYaw = this.yaw;
    if (Math.abs(yawRate) > 0.25) {
      this.turnDir = yawRate > 0 ? 1 : -1;
      this.turnHoldTimer = 0.22;
    } else if (this.turnHoldTimer > 0) {
      this.turnHoldTimer = Math.max(0, this.turnHoldTimer - dt);
      if (this.turnHoldTimer <= 0) this.turnDir = 0;
    }

    const moving = Math.hypot(fwdIn, rightIn) > 0.05;

    // Humanoids only sprint forward / forward-diagonal (no clip or real gait for sprinting backward
    // or sideways); the rover can boost either way along its hull.
    const sprintDirOk = isRover ? fwdIn !== 0 : fwdIn > 0;
    this.sprinting = Boolean(keys['ShiftLeft'] || keys['ShiftRight']) && sprintDirOk && !this.crouched && this.batteryWh > 12;
    const isDiagonal = Math.abs(fwdIn) > 0.5 && Math.abs(rightIn) > 0.5;
    // Physically faithful Unitree H1 v1 locomotion speeds:
    // - Diagonal walk is natively omnidirectional (full walk speed, 0 deg torso heading)
    // - Diagonal run is capped to moderate jog speed (~72% of sagittal sprint) due to H1 v1 hip-roll limits & 1-DoF pitch-only ankles!
    const effSprintSpeed = (this.role === 'h1' && isDiagonal) ? this.cfg.sprintSpeed * 0.72 : this.cfg.sprintSpeed;
    const speed = !moving ? 0 : this.crouched ? this.cfg.crouchSpeed : this.sprinting ? effSprintSpeed : this.cfg.walkSpeed;

    const fwd = new THREE.Vector3(-Math.sin(this.yaw), 0, -Math.cos(this.yaw));
    const right = new THREE.Vector3(Math.cos(this.yaw), 0, -Math.sin(this.yaw));
    const moveDir = new THREE.Vector3().addScaledVector(fwd, fwdIn).addScaledVector(right, rightIn);
    if (moveDir.lengthSq() > 0.001) moveDir.normalize();

    const accel = 1 - Math.exp(-11 * dt); // frame-rate independent approach to target speed
    if (isRover) {
      // Wheels don't slide sideways: velocity always lies along the hull, even mid-turn.
      this.driveSpeed += (fwdIn * speed - this.driveSpeed) * accel;
      this.velocity.x = fwd.x * this.driveSpeed;
      this.velocity.z = fwd.z * this.driveSpeed;
    } else {
      this.velocity.x += (moveDir.x * speed - this.velocity.x) * accel;
      this.velocity.z += (moveDir.z * speed - this.velocity.z) * accel;
    }

    // Jump (for H1 & G1 humanoids; DELY-G2 Rover stays planted on its 6 wheels!)
    const wasGrounded = this.grounded;
    if (this.cfg.canJump && keys['Space'] && this.grounded) {
      this.crouched = false;
      const hv = Math.hypot(this.velocity.x, this.velocity.z);
      this.isRunningJump = this.sprinting || hv > this.cfg.sprintSpeed * 0.8;
      this.velocity.y = this.isRunningJump ? 6.0 : 5.6;
      if (this.isRunningJump && moveDir.lengthSq() > 0.01) {
        this.velocity.x += moveDir.x * 1.4;
        this.velocity.z += moveDir.z * 1.4;
      }
      this.grounded = false;
      this.landingTimer = 0;
      this.audio.playServoStep(true, false);
    }
    this.velocity.y -= 13.0 * dt;

    const preX = this.position.x, preZ = this.position.z;
    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;
    this.position.y += this.velocity.y * dt;

    const floorY = resolveWorldCollision(this.position, this.cfg.radius, this.cfg.height, this.level.colliders);
    // Velocity = what actually happened: walls cancel the blocked component (slide along them, no
    // phantom speed), so the animation below stops when the robot stops.
    const sdt = Math.max(dt, 1e-4);
    this.velocity.x = clampToActual(this.velocity.x, (this.position.x - preX) / sdt);
    this.velocity.z = clampToActual(this.velocity.z, (this.position.z - preZ) / sdt);
    if (isRover) this.driveSpeed = this.velocity.x * fwd.x + this.velocity.z * fwd.z;
    const fwdSpeed = this.velocity.x * fwd.x + this.velocity.z * fwd.z;
    const rightSpeed = this.velocity.x * right.x + this.velocity.z * right.z;
    if (this.position.y <= floorY) {
      const impV = -this.velocity.y;
      this.position.y = floorY;
      this.velocity.y = 0;
      this.grounded = true;
      if (!wasGrounded && impV > 1.8) {
        this.landingTimer = 0.34;
        this.recoilPitch -= Math.min(0.05, impV * 0.008);
        this.audio.playServoStep(true, false);
      }
    } else {
      this.grounded = false;
    }
    if (this.landingTimer > 0) this.landingTimer = Math.max(0, this.landingTimer - dt);

    // Battery, LiDAR & Coil Heat
    let drain = 1.2 + (this.sprinting ? 6.5 : moving ? 2.0 : 0) + (this.lidarActive ? 8.5 : 0);
    if (this.lidarActive) {
      this.lidarWaveRadius = (this.lidarWaveRadius + dt * 28.0) % 42.0;
      if (this.batteryWh < 5) this.lidarActive = false;
    }
    this.batteryWh = Math.max(0, this.batteryWh - drain * dt);

    // Weapon firing behavior per robot class!
    if (this.charging) {
      if (this.role === 'rover' || this.role === 'g1') {
        // DELY-G2 Twin Flank Gauss Pods & G1 4-Stage Gauss PDW auto-fire rapid volleys while holding LMB!
        this.chargeLevel = 0.55;
        if (this.fireCooldown <= 0 && !this.overheated && this.ammoSlugs > 0) {
          this._executeLocalShot(camera, muzzleLight, onFire, this.role === 'rover' ? 0.68 : 0.42);
        }
      } else {
        // Unitree H1 8-Stage Variable-Charge Gauss Carbine (0 -> 450V hold!)
        this.chargeLevel = Math.min(1.0, this.chargeLevel + dt * (this.overheated ? 0.35 : 1.08));
        this.audio.updateChargeWhine(true, this.chargeLevel);
      }
    } else {
      this.audio.updateChargeWhine(false, 0);
    }

    this.coilHeat = Math.max(0, this.coilHeat - (this.overheated ? 24 : 18) * dt);
    if (this.overheated && this.coilHeat < 30) this.overheated = false;

    // Recoil recovery & wheel spin (humanoid footsteps come from the animation, see _footstepTick)
    this.recoilPitch = THREE.MathUtils.lerp(this.recoilPitch, 0, Math.min(1, dt * 11));
    this.recoilKick = THREE.MathUtils.lerp(this.recoilKick, 0, Math.min(1, dt * 12));
    if (isRover) {
      this._spinWheels(dt, this.driveSpeed, yawRate);
      for (const l of this.lasers) l.visible = true;
      const rolling = Math.abs(this.driveSpeed) > IDLE_SPEED;
      this.stanceLabel = rolling ? `${this.sprinting ? 'ROVER_BOOST' : 'ROVER_6WD_DRIVE'} ${Math.abs(this.driveSpeed).toFixed(1)}m/s`
        : this.turnDir !== 0 ? 'ROVER_SKID_TURN' : 'ROVER_TWIN_AIM';
    }

    // Update Body Transform & MuJoCo IK Animations
    this.root.position.copy(this.position);
    this.root.rotation.y = this.yaw + Math.PI;
    this.root.visible = this.thirdPerson;

    if (this.role === 'h1' && this.mixer) {
      if (!this.grounded && this.isRunningJump && this.actions['Jump_Run_Fast']) {
        const u = THREE.MathUtils.clamp((6.0 - this.velocity.y) / 12.0, 0, 1);
        this._scrubAction('Jump_Run_Fast', 0.12 + u * 0.65);
        this.stanceLabel = this.velocity.y > 0.8 ? 'RUN_JUMP_LEAP' : 'RUN_JUMP_SPLIT';
      } else if (!this.grounded && this.actions['Jump_Tactical']) {
        const u = THREE.MathUtils.clamp((5.6 - this.velocity.y) / 11.2, 0, 1);
        this._scrubAction('Jump_Tactical', 0.24 + u * 0.61);
        this.stanceLabel = this.velocity.y > 0.6 ? 'JUMP_LAUNCH' : 'JUMP_AIR_TUCK';
      } else if (this.landingTimer > 0) {
        const uL = 1.0 - this.landingTimer / 0.34;
        if (this.isRunningJump && this.actions['Jump_Run_Fast']) {
          this._scrubAction('Jump_Run_Fast', 0.78 + uL * 0.33);
          this.stanceLabel = 'RUN_JUMP_LAND';
        } else {
          this._scrubAction('Jump_Tactical', 0.86 + uL * 0.33);
          this.stanceLabel = 'JUMP_LAND_ABSORB';
        }
      } else {
        this._animateLocomotion(dt, fwdSpeed, rightSpeed);
      }
      if (this.grounded && this.landingTimer <= 0) {
        this.mixer.update(dt);
        this._footstepTick();
      } else {
        this.locoClip = null;
      }
    } else if (this.role === 'g1' && this.mixer) {
      // No G1 jump clip: hold the current pose in the air instead of walking on nothing.
      if (this.grounded) {
        this._animateLocomotion(dt, fwdSpeed, rightSpeed);
        this.mixer.update(dt);
        this._footstepTick();
      }
    }

    // Update Camera (1st-Person RealSense/Visor OR 3rd-Person Squad View)
    this.pitch = THREE.MathUtils.clamp(this.pitch, this.cfg.minPitch, this.cfg.maxPitch);
    const effPitch = THREE.MathUtils.clamp(this.pitch + this.recoilPitch, this.cfg.minPitch, this.cfg.maxPitch);
    const camQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(effPitch, this.yaw, 0, 'YXZ'));
    camera.quaternion.copy(camQuat);

    if (!this.thirdPerson) {
      camera.position.set(this.position.x, this.eyeY, this.position.z);
      fpWeaponHolder.visible = (this.role !== 'rover');
      const glow = Math.min(1.0, this.chargeLevel * 0.8 + (this.coilHeat / 100) * 0.8);
      for (const cm of coilMats) {
        cm.emissive.setRGB(0.95 * glow, 0.35 * glow + this.chargeLevel * 0.35, this.chargeLevel * 0.55);
        cm.emissiveIntensity = glow * 2.4;
      }
      fpWeaponHolder.position.set(0.24, -0.22 - this.recoilKick * 0.12, -0.44 + this.recoilKick);
      fpWeaponHolder.rotation.set(this.recoilPitch * 1.5, 0, 0);
    } else {
      fpWeaponHolder.visible = false;
      const offset = new THREE.Vector3(0.45, this.cfg.thirdPersonUp, this.cfg.thirdPersonBack).applyQuaternion(camQuat);
      const pivot = new THREE.Vector3(this.position.x, this.eyeY - 0.12, this.position.z);
      camera.position.copy(pivot).add(offset);
      if (camera.position.y < 0.32) camera.position.y = 0.32;
    }
  }

  startCharge() {
    if (!this.alive || this.overheated || this.ammoSlugs <= 0 || this.batteryWh < 6) return;
    this.charging = true;
    if (this.role === 'h1') this.chargeLevel = Math.max(this.chargeLevel, 0.20);
  }

  releaseFire(camera, muzzleLight, onFire) {
    if (!this.charging) return;
    this.charging = false;
    this.audio.updateChargeWhine(false, 0);
    if (this.role === 'h1') {
      const ch = Math.max(0.24, Math.min(1.0, this.chargeLevel));
      this.chargeLevel = 0;
      this._executeLocalShot(camera, muzzleLight, onFire, ch);
    } else {
      this.chargeLevel = 0;
    }
  }

  _executeLocalShot(camera, muzzleLight, onFire, charge) {
    if (!this.alive || this.fireCooldown > 0 || this.ammoSlugs <= 0 || this.overheated) return;
    this.ammoSlugs--;
    if (this.role === 'rover') {
      this.fireCooldown = 0.24; // Alternating Twin Flank Gauss Pods!
      this.nextPod *= -1;
      this.coilHeat = Math.min(100, this.coilHeat + 9.0);
    } else if (this.role === 'g1') {
      this.fireCooldown = 0.16; // Rapid 4-Stage Gauss PDW!
      this.coilHeat = Math.min(100, this.coilHeat + 7.5);
    } else {
      this.fireCooldown = 0.25;
      this.coilHeat = Math.min(100, this.coilHeat + 11 + charge * 25);
    }
    if (this.coilHeat >= 98) this.overheated = true;
    this.batteryWh = Math.max(0, this.batteryWh - (4 + charge * 18));
    this.recoilPitch += 0.012 + charge * 0.042;
    this.recoilKick += 0.025 + charge * 0.07;

    this.audio.playGaussFire(charge, 0.0);
    const aimDir = new THREE.Vector3(0, 0, -1).applyQuaternion(camera.quaternion).normalize();
    let muzzle;
    if (this.role === 'rover') {
      muzzle = new THREE.Vector3(this.nextPod * 0.26, 0.38, 0.32)
        .applyAxisAngle(new THREE.Vector3(0, 1, 0), this.yaw + Math.PI)
        .add(this.position);
    } else if (!this.thirdPerson) {
      muzzle = new THREE.Vector3();
      muzzleLight.getWorldPosition(muzzle);
    } else {
      muzzle = new THREE.Vector3(this.position.x, this.eyeY - 0.15, this.position.z).addScaledVector(aimDir, 0.65);
    }
    onFire({ attacker: this, origin: camera.position.clone(), muzzle, direction: aimDir, charge });
  }

  serializeState() {
    const act = this.activeActionName ? this.actions[this.activeActionName] : null;
    return {
      slot: this.slot,
      x: +this.position.x.toFixed(3),
      y: +this.position.y.toFixed(3),
      z: +this.position.z.toFixed(3),
      yaw: +this.yaw.toFixed(3),
      pitch: +this.pitch.toFixed(3),
      anim: this.activeActionName || '',
      animT: act ? +act.time.toFixed(3) : 0,
      scrub: act ? act.timeScale === 0 : false,
      ts: act ? +act.timeScale.toFixed(3) : 1, // playback rate (negative = reversed), so remote feet match too
      yo: +this.modelYawOffset.toFixed(3),
      wl: +this.wheelAngleL.toFixed(2),
      wr: +this.wheelAngleR.toFixed(2),
    };
  }

  // --- REMOTE HUMAN PLAYER (OR NON-HOST BOT) INTERPOLATION ---
  applyNetState(msg) {
    this.netTargetPos.set(msg.x, msg.y, msg.z);
    this.netTargetYaw = msg.yaw;
    this.pitch = msg.pitch || 0;
    this.netAnim = msg.anim;
    this.netAnimTime = msg.animT || 0;
    this.netScrub = Boolean(msg.scrub);
    this.netTimeScale = typeof msg.ts === 'number' ? msg.ts : 1;
    this.netYawOffset = msg.yo || 0;
    this.netWheelL = msg.wl || 0;
    this.netWheelR = msg.wr || 0;
  }

  updateRemote(dt) {
    if (!this.alive) {
      this._animateDeathFall(dt);
      return;
    }
    this.root.visible = true;
    this.position.lerp(this.netTargetPos, Math.min(1, dt * 14));
    this.yaw = this._lerpAngle(this.yaw, this.netTargetYaw, Math.min(1, dt * 14));
    this.root.position.copy(this.position);
    this.root.rotation.y = this.yaw + Math.PI;

    if (this.role === 'rover') {
      const k = Math.min(1, dt * 14);
      this.wheelAngleL = THREE.MathUtils.lerp(this.wheelAngleL, this.netWheelL, k);
      this.wheelAngleR = THREE.MathUtils.lerp(this.wheelAngleR, this.netWheelR, k);
      this._applyWheelAngles();
    } else if (this.mixer && this.netAnim && this.actions[this.netAnim]) {
      if (this.netScrub) {
        this._scrubAction(this.netAnim, this.netAnimTime);
      } else {
        this._playAction(this.netAnim, 0.14, this.netTimeScale);
        this.mixer.update(dt);
      }
      this.modelYawOffset = this._lerpAngle(this.modelYawOffset, this.netYawOffset, 1 - Math.exp(-14 * dt));
      this.model.rotation.y = -Math.PI / 2 - this.modelYawOffset;
    }
  }

  // --- TEAM-AWARE TACTICAL SQUAD AI BOT (RUNS ON HOST CLIENT FOR UNCLAIMED SLOTS) ---
  updateBot(dt, allUnits, raycaster, onBotFire) {
    if (!this.alive) {
      this._animateDeathFall(dt);
      return;
    }
    this.root.visible = true;
    if (this.botFireCd > 0) this.botFireCd -= dt;

    // Find nearest visible enemy squad unit on the opposing team!
    let bestEnemy = null;
    let bestDist = 34.0;
    const myEye = new THREE.Vector3(this.position.x, this.position.y + this.cfg.eyeStand * 0.9, this.position.z);

    for (const u of allUnits) {
      if (!u.alive || u.team === this.team) continue;
      const d = this.position.distanceTo(u.position);
      if (d > bestDist) continue;
      const tPos = new THREE.Vector3(u.position.x, u.position.y + u.cfg.eyeStand * 0.72, u.position.z);
      const dir = tPos.clone().sub(myEye).normalize();
      raycaster.set(myEye, dir);
      raycaster.far = d - 0.5;
      const hits = raycaster.intersectObjects(this.level.shootableMeshes, false).filter((h) => {
        const tp = h.object.userData?.type;
        return tp !== 'unit_body' && tp !== 'unit_crit';
      });
      if (hits.length === 0) {
        bestDist = d;
        bestEnemy = u;
      }
    }

    let moveSpeed = 0;
    let desiredYaw = this.yaw;

    if (bestEnemy) {
      const dx = bestEnemy.position.x - this.position.x;
      const dz = bestEnemy.position.z - this.position.z;
      desiredYaw = Math.atan2(-dx, -dz); // matches local player yaw convention (yaw=0 -> -Z)
      const yawDiff = this._wrap(desiredYaw - this.yaw);

      // DELY-G2 verticality limit check against elevated targets!
      const elev = Math.atan2((bestEnemy.position.y + bestEnemy.cfg.eyeStand * 0.7) - 0.38, Math.max(0.5, bestDist));
      const elevBlocked = this.role === 'rover' && elev > 0.44;

      for (const l of this.lasers) l.visible = true;

      if (elevBlocked) {
        moveSpeed = -1.6;
      } else if (bestDist > 16.0 && Math.abs(yawDiff) < 0.5) {
        moveSpeed = this.cfg.walkSpeed * 0.75;
      } else if (Math.abs(yawDiff) < 0.25) {
        // Fire role-authentic Gauss shots!
        if (this.botFireCd <= 0) {
          this.botFireCd = this.role === 'rover' ? 0.52 : this.role === 'g1' ? 0.32 : 1.05;
          const charge = this.role === 'h1' ? 0.78 : this.role === 'rover' ? 0.65 : 0.42;
          this.nextPod *= -1;
          const muzzle = this.role === 'rover'
            ? new THREE.Vector3(this.nextPod * 0.26, 0.38, 0.32).applyAxisAngle(new THREE.Vector3(0, 1, 0), this.yaw + Math.PI).add(this.position)
            : new THREE.Vector3(this.position.x, this.position.y + this.cfg.eyeStand * 0.8, this.position.z);
          const aimTarget = new THREE.Vector3(
            bestEnemy.position.x + (Math.random() - 0.5) * 0.55,
            bestEnemy.position.y + bestEnemy.cfg.eyeStand * 0.7 + (Math.random() - 0.5) * 0.35,
            bestEnemy.position.z + (Math.random() - 0.5) * 0.55
          );
          const dir = aimTarget.sub(muzzle).normalize();
          onBotFire({ attacker: this, origin: muzzle, muzzle, direction: dir, charge });
        }
      }
    } else {
      for (const l of this.lasers) l.visible = false;
      const wp = this.botWaypoints[this.botWpIdx];
      const dx = wp[0] - this.position.x;
      const dz = wp[1] - this.position.z;
      if (Math.hypot(dx, dz) < 1.2) {
        this.botWpIdx = (this.botWpIdx + 1) % this.botWaypoints.length;
      } else {
        desiredYaw = Math.atan2(-dx, -dz);
        if (Math.abs(this._wrap(desiredYaw - this.yaw)) < 0.55) moveSpeed = this.cfg.walkSpeed * 0.68;
      }
    }

    const turnStep = Math.sign(this._wrap(desiredYaw - this.yaw)) * Math.min(Math.abs(this._wrap(desiredYaw - this.yaw)), 2.8 * dt);
    this.yaw = this._wrap(this.yaw + turnStep);
    this.root.rotation.y = this.yaw + Math.PI;
    const sdt = Math.max(dt, 1e-4);
    const yawRate = turnStep / sdt;
    this.turnDir = Math.abs(yawRate) > 0.25 ? Math.sign(yawRate) : 0;

    // Accelerate toward the commanded speed like the player does, instead of snapping to it.
    this.botSpeed += (moveSpeed - this.botSpeed) * (1 - Math.exp(-8 * dt));
    const fx = -Math.sin(this.yaw), fz = -Math.cos(this.yaw);
    let fwdSpeed = 0, rightSpeed = 0;
    if (Math.abs(this.botSpeed) > 0.02) {
      const px = this.position.x, pz = this.position.z;
      this.position.x += fx * this.botSpeed * dt;
      this.position.z += fz * this.botSpeed * dt;
      const fy = resolveWorldCollision(this.position, this.cfg.radius, this.cfg.height, this.level.colliders);
      this.position.y = fy;
      // Animate what actually happened: a bot pushing into a wall stands still instead of walking in place.
      const ax = (this.position.x - px) / sdt, az = (this.position.z - pz) / sdt;
      fwdSpeed = ax * fx + az * fz;
      rightSpeed = ax * -fz + az * fx;
      this.botSpeed = clampToActual(this.botSpeed, fwdSpeed);
    }
    this.root.position.copy(this.position);

    if (this.role === 'rover') {
      this._spinWheels(dt, fwdSpeed, yawRate);
    } else if (this.mixer) {
      this._animateLocomotion(dt, fwdSpeed, rightSpeed);
      this.mixer.update(dt);
    }
  }

  _animateDeathFall(dt) {
    for (const l of this.lasers) l.visible = false;
    if (this.fallProgress < 1.0) {
      this.fallProgress = Math.min(1.0, this.fallProgress + dt * 2.8);
      const e = this.fallProgress * this.fallProgress;
      if (this.role === 'rover') {
        this.model.rotation.z = e * 0.14;
      } else {
        this.model.rotation.z = e * (Math.PI * 0.46);
        this.root.position.y = this.position.y + 0.08 * e;
      }
    }
  }

  _wrap(a) {
    while (a > Math.PI) a -= Math.PI * 2;
    while (a < -Math.PI) a += Math.PI * 2;
    return a;
  }

  _lerpAngle(a, b, t) {
    return this._wrap(a + this._wrap(b - a) * t);
  }
}
