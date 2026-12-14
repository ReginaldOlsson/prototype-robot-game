import * as THREE from '../vendor/three.module.js';
import { resolveWorldCollision } from './level.js';

/**
 * H1-POLICY — Unitree H1 "Player-as-Brain" Controller
 *
 * Uses BOTH:
 *  - Real h1_policy_sim_rigged.glb (with all 4 MuJoCo Whole-Body IK actions: Walk_Aim,
 *    Run_Tactical, Crouch_Stealth, Aim_Sweep_Recoil) visible in Third-Person Tactical Mode (V)
 *  - Real gauss_carbine_8stage.glb as First-Person RealSense D435i Viewmodel with live glowing
 *    copper coils, charge heat, and IMU recoil kickback!
 */

export class H1PlayerController {
  constructor(scene, camera, h1Gltf, gaussGltf, level, audio) {
    this.scene = scene;
    this.camera = camera;
    this.level = level;
    this.audio = audio;

    // Start at South Perimeter Breach behind concrete barrier, facing North (-Z) into the yard!
    this.position = new THREE.Vector3(0.0, 0.0, 34.0);
    this.velocity = new THREE.Vector3();
    this.yaw = 0.0;       // Facing North (-Z) straight into Sector 01 Yard!
    this.pitch = -0.05;
    this.crouched = false;
    this.sprinting = false;
    this.grounded = true;
    this.thirdPerson = false;

    // Real Unitree H1 67.2V / 864Wh unified power bus + structural integrity + Gauss state
    this.integrity = 100.0;      // Chassis actuator/structural health (%)
    this.batteryWh = 864.0;      // Real H1 864 Wh pack
    this.maxBatteryWh = 864.0;
    this.ammoSlugs = 36;         // Ferromagnetic steel dowel armatures
    this.coilHeat = 0.0;         // 0..100% thermal saturation
    this.overheated = false;
    this.charging = false;
    this.chargeLevel = 0.0;      // 0..1 (maps to 0..450V capacitor bank!)
    this.fireCooldown = 0.0;

    // Livox Mid-360 3D LiDAR state
    this.lidarActive = false;
    this.lidarWaveRadius = 0.0;

    // IMU recoil & footstep audio timers
    this.recoilPitch = 0.0;
    this.recoilKick = 0.0;
    this.stepAccum = 0.0;
    this.lastNoiseLevel = 0.0;
    this.lastNoiseRange = 0.0;
    this.landingTimer = 0.0;
    this.jumpState = 'GROUND'; // GROUND | AIRBORNE | LANDING
    this.isRunningJump = false;
    this.strafeDir = 0;        // -1 = Left (A), +1 = Right (D), 0 = None
    this.prevYaw = this.yaw;
    this.turnDir = 0;          // +1 = Left Pivot, -1 = Right Pivot, 0 = None
    this.turnHoldTimer = 0.0;

    // --- 1) Third-Person Sim-Rigged Unitree H1 Body (with 4 MuJoCo IK clips!) ---
    this.bodyRoot = new THREE.Group();
    this.bodyRoot.position.copy(this.position);
    this.scene.add(this.bodyRoot);

    this.h1Model = h1Gltf.scene;
    this.h1Model.rotation.y = -Math.PI / 2; // Blender +X forward -> +Z forward
    this.h1Model.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });
    this.bodyRoot.add(this.h1Model);
    this.bodyRoot.visible = false; // Hidden in 1st-person RealSense view; shown when toggling V!

    this.mixer = new THREE.AnimationMixer(this.h1Model);
    this.actions = {};
    for (const clip of h1Gltf.animations) {
      const act = this.mixer.clipAction(clip);
      if (clip.name === 'Jump_Tactical' || clip.name === 'Jump_Run_Fast') {
        act.setLoop(THREE.LoopOnce, 1);
        act.clampWhenFinished = true;
      }
      this.actions[clip.name] = act;
    }
    this.activeActionName = null;
    this._playAction('Walk_Aim', 0.0, 0.0);

    // --- 2) First-Person 8-Stage Gauss Carbine Viewmodel attached to Camera ---
    this.fpWeaponHolder = new THREE.Group();
    this.fpWeaponHolder.position.set(0.24, -0.22, -0.44);
    this.camera.add(this.fpWeaponHolder);

    this.fpGun = gaussGltf.scene.clone(true);
    // Rotate Blender +X forward -> Three.js -Z (away from FPS camera!)
    this.fpGun.rotation.y = Math.PI / 2;
    this.fpGun.scale.setScalar(0.88);
    this.coilMats = [];
    this.fpGun.traverse((o) => {
      if (o.isMesh && o.material) {
        if (o.material.name === 'Copper_Coil' || (o.name && o.name.includes('CopperCoil'))) {
          o.material = o.material.clone();
          o.material.emissive = new THREE.Color(0x000000);
          o.material.emissiveIntensity = 0.0;
          this.coilMats.push(o.material);
        }
      }
    });
    this.fpWeaponHolder.add(this.fpGun);

    // Subtle blue-white electromagnetic arc light on muzzle during discharge
    this.muzzleLight = new THREE.PointLight(0x55d8ff, 0.0, 8.0);
    this.muzzleLight.position.set(0.0, 0.06, -0.35);
    this.fpWeaponHolder.add(this.muzzleLight);
    this.muzzleFlashTimer = 0.0;

    // Input state
    this.keys = {};
  }

  get eyeY() {
    return this.position.y + (this.crouched ? 1.22 : 1.66);
  }

  _playAction(name, fadeSec = 0.16, timeScale = 1.0) {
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

  // Directly scrubs a pose-driven action (Jump takeoff/tuck/landing) with guaranteed weight=1.0!
  _scrubAction(name, targetTime) {
    const act = this.actions[name];
    if (!act) return;
    if (this.activeActionName !== name) {
      for (const [k, a] of Object.entries(this.actions)) {
        if (k !== name) a.stop();
      }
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

  toggleCameraMode() {
    this.thirdPerson = !this.thirdPerson;
    this.bodyRoot.visible = this.thirdPerson;
    this.fpWeaponHolder.visible = !this.thirdPerson;
  }

  toggleLidar() {
    if (!this.lidarActive && this.batteryWh < 15) return;
    this.lidarActive = !this.lidarActive;
    if (this.lidarActive) {
      this.lidarWaveRadius = 1.0;
      this.audio.playLidarPing();
    }
  }

  startCharge() {
    if (this.integrity <= 0 || this.fireCooldown > 0 || this.ammoSlugs <= 0 || this.overheated) return;
    if (this.batteryWh < 8) return;
    this.charging = true;
    this.chargeLevel = Math.max(this.chargeLevel, 0.18);
  }

  releaseFire(onShotCallback) {
    if (!this.charging) return;
    this.charging = false;
    this.audio.updateChargeWhine(false, 0);

    const charge = Math.max(0.22, Math.min(1.0, this.chargeLevel));
    this.chargeLevel = 0.0;
    if (this.ammoSlugs <= 0 || this.fireCooldown > 0) return;

    this.ammoSlugs -= 1;
    this.fireCooldown = 0.24;

    // Real Gauss energy draw (low tap ~6Wh, full 450V AP shot ~26Wh) & copper coil heating
    this.batteryWh = Math.max(0, this.batteryWh - (5.0 + charge * 21.0));
    this.coilHeat = Math.min(100, this.coilHeat + 11.0 + charge * 26.0);
    if (this.coilHeat >= 98) this.overheated = true;

    // Real IMU recoil kickback proportional to armature kinetic impulse!
    this.recoilPitch += 0.015 + charge * 0.055;
    this.recoilKick += 0.03 + charge * 0.085;
    this.muzzleFlashTimer = 0.065;
    this.muzzleLight.intensity = 4.0 + charge * 8.0;

    // Acoustic signature: low-charge tap is stealthy (~4m), full 450V crack carries ~26m!
    this.lastNoiseLevel = charge;
    this.lastNoiseRange = charge < 0.45 ? 4.5 : 10.0 + charge * 18.0;

    this.audio.playGaussFire(charge, 0.0);

    // Compute aim origin & direction straight from RealSense sensor / camera center
    const aimDir = new THREE.Vector3(0, 0, -1).applyQuaternion(this.camera.quaternion).normalize();
    const muzzleWorld = new THREE.Vector3();
    if (!this.thirdPerson) {
      this.muzzleLight.getWorldPosition(muzzleWorld);
    } else {
      muzzleWorld.set(this.position.x, this.eyeY - 0.16, this.position.z).addScaledVector(aimDir, 0.65);
    }

    onShotCallback({
      origin: this.camera.position.clone(),
      muzzle: muzzleWorld,
      direction: aimDir,
      charge,
    });
  }

  takeHit(dmg) {
    if (this.integrity <= 0) return;
    this.integrity = Math.max(0, this.integrity - dmg);
    // Realistic IMU balance jolt when hit by a steel slug
    this.recoilPitch += (Math.random() - 0.3) * 0.045;
    this.audio.playMetalImpact(dmg >= 20, 0.5);
  }

  addBattery(whAmount, repairAmount = 22) {
    this.batteryWh = Math.min(this.maxBatteryWh, this.batteryWh + whAmount);
    this.integrity = Math.min(100, this.integrity + repairAmount);
    this.ammoSlugs = Math.min(48, this.ammoSlugs + 10);
    this.audio.playBatteryPickup();
  }

  update(dt) {
    if (this.integrity <= 0) {
      this.audio.updateChargeWhine(false, 0);
      return;
    }

    if (this.fireCooldown > 0) this.fireCooldown -= dt;
    this.lastNoiseLevel = Math.max(0, this.lastNoiseLevel - dt * 1.4);

    // Movement input in XZ plane relative to yaw
    let fwdInput = 0;
    let rightInput = 0;
    if (this.keys['KeyW']) fwdInput += 1;
    if (this.keys['KeyS']) fwdInput -= 1;
    if (this.keys['KeyD']) rightInput += 1;
    if (this.keys['KeyA']) rightInput -= 1;

    const moving = Math.hypot(fwdInput, rightInput) > 0.05;
    this.sprinting = Boolean(this.keys['ShiftLeft'] || this.keys['ShiftRight']) && moving && !this.crouched && this.batteryWh > 12;

    // Grounded Unitree H1 real locomotion speeds (matching our MuJoCo IK clips!)
    const targetSpeed = !moving ? 0.0 : this.crouched ? 2.1 : this.sprinting ? 5.6 : 3.2;

    const forward = new THREE.Vector3(-Math.sin(this.yaw), 0, -Math.cos(this.yaw));
    const right = new THREE.Vector3(Math.cos(this.yaw), 0, -Math.sin(this.yaw));
    const moveDir = new THREE.Vector3()
      .addScaledVector(forward, fwdInput)
      .addScaledVector(right, rightInput);
    if (moveDir.lengthSq() > 0.001) moveDir.normalize();

    this.velocity.x = THREE.MathUtils.lerp(this.velocity.x, moveDir.x * targetSpeed, Math.min(1, dt * 11));
    this.velocity.z = THREE.MathUtils.lerp(this.velocity.z, moveDir.z * targetSpeed, Math.min(1, dt * 11));

    // Optional keyboard smooth turn (ArrowLeft / ArrowRight) in addition to Mouse Look
    if (this.keys['ArrowLeft']) this.yaw += 2.2 * dt;
    if (this.keys['ArrowRight']) this.yaw -= 2.2 * dt;

    // Track yaw rate to trigger kinematic Turn_Left_Pivot / Turn_Right_Pivot animations!
    const yawRate = (this.yaw - this.prevYaw) / Math.max(dt, 0.001);
    this.prevYaw = this.yaw;
    if (Math.abs(yawRate) > 0.25) {
      this.turnDir = yawRate > 0 ? 1 : -1;
      this.turnHoldTimer = 0.24;
    } else if (this.turnHoldTimer > 0) {
      this.turnHoldTimer = Math.max(0, this.turnHoldTimer - dt);
      if (this.turnHoldTimer <= 0) this.turnDir = 0;
    }

    // Detect dominant lateral strafe (A / D) for kinematic Strafe_Walk_Left / Strafe_Walk_Right
    const isStrafe = Math.abs(rightInput) > 0.5 && Math.abs(fwdInput) < 0.5 && !this.crouched && !this.sprinting;
    this.strafeDir = isStrafe ? Math.sign(rightInput) : 0;

    // Gravity & kinematic tactical jump (Standing Jump_Tactical vs Running Jump_Run_Fast!)
    const wasGrounded = this.grounded;
    if (this.keys['Space'] && this.grounded) {
      this.crouched = false;
      const horizV = Math.hypot(this.velocity.x, this.velocity.z);
      this.isRunningJump = this.sprinting || horizV > 3.8;
      this.velocity.y = this.isRunningJump ? 6.0 : 5.6;
      if (this.isRunningJump && moveDir.lengthSq() > 0.01) {
        // Athletic single-leg takeoff forward momentum burst
        this.velocity.x += moveDir.x * 1.45;
        this.velocity.z += moveDir.z * 1.45;
      }
      this.grounded = false;
      this.jumpState = 'AIRBORNE';
      this.landingTimer = 0.0;
      this.batteryWh = Math.max(0, this.batteryWh - (this.isRunningJump ? 6.0 : 4.0));
      this.audio.playServoStep(true, false);
    }
    this.velocity.y -= 13.0 * dt;

    this.position.x += this.velocity.x * dt;
    this.position.z += this.velocity.z * dt;
    this.position.y += this.velocity.y * dt;

    const floorY = resolveWorldCollision(this.position, 0.36, this.crouched ? 1.35 : 1.82, this.level.colliders);
    if (this.position.y <= floorY) {
      this.position.y = floorY;
      const impactVel = -this.velocity.y;
      this.velocity.y = 0;
      this.grounded = true;
      if (!wasGrounded && impactVel > 1.8) {
        this.jumpState = 'LANDING';
        this.landingTimer = 0.34;
        this.recoilPitch -= Math.min(0.055, impactVel * 0.009); // IMU knee-absorption dip!
        this.audio.playServoStep(true, false);
        this.lastNoiseLevel = Math.max(this.lastNoiseLevel, 0.52);
        this.lastNoiseRange = Math.max(this.lastNoiseRange, 10.0);
      }
    } else {
      this.grounded = false;
      this.jumpState = 'AIRBORNE';
    }

    if (this.landingTimer > 0) {
      this.landingTimer = Math.max(0, this.landingTimer - dt);
      if (this.landingTimer <= 0 && this.grounded) this.jumpState = 'GROUND';
    }

    // Unified 864Wh power drain (idle compute + locomotion + active Livox Mid-360 LiDAR)
    let wattDrain = 1.4; // onboard compute idle
    if (this.sprinting) wattDrain += 7.5;
    else if (moving) wattDrain += 2.2;
    if (this.lidarActive) {
      wattDrain += 9.5;
      this.lidarWaveRadius = (this.lidarWaveRadius + dt * 28.0) % 42.0;
      if (this.batteryWh < 5) this.lidarActive = false;
    }
    this.batteryWh = Math.max(0, this.batteryWh - wattDrain * dt);

    // Capacitor charging + coil thermal cooling
    if (this.charging) {
      const chargeRate = this.overheated ? 0.35 : 1.05;
      this.chargeLevel = Math.min(1.0, this.chargeLevel + dt * chargeRate);
      this.batteryWh = Math.max(0, this.batteryWh - 4.0 * dt);
      this.audio.updateChargeWhine(true, this.chargeLevel);
      // Loud capacitor whine above 65% charge alerts very close rovers!
      if (this.chargeLevel > 0.65) {
        this.lastNoiseLevel = Math.max(this.lastNoiseLevel, 0.45);
        this.lastNoiseRange = Math.max(this.lastNoiseRange, 8.0);
      }
    } else {
      this.audio.updateChargeWhine(false, 0);
    }

    const coolRate = this.overheated ? 22.0 : 16.0;
    this.coilHeat = Math.max(0, this.coilHeat - coolRate * dt);
    if (this.overheated && this.coilHeat < 32.0) this.overheated = false;

    // Footstep servo audio & acoustic signature
    const horizSpeed = Math.hypot(this.velocity.x, this.velocity.z);
    if (this.grounded && horizSpeed > 0.5) {
      this.stepAccum += horizSpeed * dt;
      const stepStride = this.sprinting ? 1.85 : this.crouched ? 1.05 : 1.35;
      if (this.stepAccum >= stepStride) {
        this.stepAccum = 0;
        this.audio.playServoStep(this.sprinting, this.crouched);
        if (this.sprinting) {
          this.lastNoiseLevel = Math.max(this.lastNoiseLevel, 0.55);
          this.lastNoiseRange = Math.max(this.lastNoiseRange, 11.0);
        }
      }
    }

    // Damped IMU recoil recovery
    this.recoilPitch = THREE.MathUtils.lerp(this.recoilPitch, 0, Math.min(1, dt * 10));
    this.recoilKick = THREE.MathUtils.lerp(this.recoilKick, 0, Math.min(1, dt * 12));
    if (this.muzzleFlashTimer > 0) {
      this.muzzleFlashTimer -= dt;
      if (this.muzzleFlashTimer <= 0) this.muzzleLight.intensity = 0;
    }

    // Update glowing copper coil emissive intensity from live charge & heat
    const glow = Math.min(1.0, this.chargeLevel * 0.75 + (this.coilHeat / 100) * 0.85);
    for (const cm of this.coilMats) {
      cm.emissive.setRGB(0.95 * glow, 0.35 * glow + this.chargeLevel * 0.35, this.chargeLevel * 0.55);
      cm.emissiveIntensity = glow * 2.4;
    }

    // Update First-Person Viewmodel subtle IMU walk bob + recoil kick
    const bobPhase = performance.now() * (this.sprinting ? 0.013 : 0.0085);
    const bobAmp = moving && this.grounded ? (this.sprinting ? 0.016 : this.crouched ? 0.005 : 0.009) : 0.0015;
    this.fpWeaponHolder.position.set(
      0.24 + Math.cos(bobPhase * 0.5) * bobAmp,
      -0.22 + Math.sin(bobPhase) * bobAmp - this.recoilKick * 0.12,
      -0.44 + this.recoilKick
    );
    this.fpWeaponHolder.rotation.set(this.recoilPitch * 1.6, 0, 0);

    // Update Third-Person Sim-Rigged Unitree H1 Body & MuJoCo IK Animation Mixer!
    this.bodyRoot.position.copy(this.position);
    this.bodyRoot.rotation.y = this.yaw + Math.PI; // H1 front faces camera look direction (-Z at yaw=0)
    if (!this.grounded && this.isRunningJump && this.actions['Jump_Run_Fast']) {
      // Running Jump: single-leg takeoff drive -> mid-air split-hurdle stride -> forward reach [0.12s .. 0.77s]
      const uFlight = THREE.MathUtils.clamp((6.0 - this.velocity.y) / 12.0, 0.0, 1.0);
      this._scrubAction('Jump_Run_Fast', 0.12 + uFlight * 0.65);
    } else if (!this.grounded && this.actions['Jump_Tactical']) {
      // Standing/Walk Jump: vertical takeoff -> apex hurdle knee tuck -> touchdown prep [0.24s .. 0.85s]
      const uFlight = THREE.MathUtils.clamp((5.6 - this.velocity.y) / 11.2, 0.0, 1.0);
      this._scrubAction('Jump_Tactical', 0.24 + uFlight * 0.61);
    } else if (this.landingTimer > 0 && (this.actions['Jump_Run_Fast'] || this.actions['Jump_Tactical'])) {
      const uLand = 1.0 - this.landingTimer / 0.34;
      if (this.isRunningJump && this.actions['Jump_Run_Fast']) {
        this._scrubAction('Jump_Run_Fast', 0.78 + uLand * 0.33);
      } else {
        this._scrubAction('Jump_Tactical', 0.86 + uLand * 0.33);
      }
    } else {
      if (this.crouched) {
        this._playAction('Crouch_Stealth', 0.14, moving ? 1.15 : 0.0);
      } else if (this.sprinting) {
        this._playAction('Run_Tactical', 0.12, 1.15);
      } else if (this.strafeDir < 0 && this.actions['Strafe_Walk_Left']) {
        this._playAction('Strafe_Walk_Left', 0.12, 1.15);
      } else if (this.strafeDir > 0 && this.actions['Strafe_Walk_Right']) {
        this._playAction('Strafe_Walk_Right', 0.12, 1.15);
      } else if (moving) {
        this._playAction('Walk_Aim', 0.14, 1.1);
      } else if (this.turnDir > 0 && this.actions['Turn_Left_Pivot']) {
        this._playAction('Turn_Left_Pivot', 0.10, 1.25);
      } else if (this.turnDir < 0 && this.actions['Turn_Right_Pivot']) {
        this._playAction('Turn_Right_Pivot', 0.10, 1.25);
      } else {
        this._playAction('Aim_Sweep_Recoil', 0.18, 0.25);
      }
      this.mixer.update(dt);
    }

    // Position Camera (First-Person RealSense D435i OR Third-Person Tactical Chase Cam)
    const effPitch = Math.max(-1.25, Math.min(1.25, this.pitch + this.recoilPitch));
    const camQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(effPitch, this.yaw, 0, 'YXZ'));
    this.camera.quaternion.copy(camQuat);

    if (!this.thirdPerson) {
      this.camera.position.set(this.position.x, this.eyeY, this.position.z);
    } else {
      const lookBack = new THREE.Vector3(0.42, 0.42, 3.15).applyQuaternion(camQuat);
      const targetPivot = new THREE.Vector3(this.position.x, this.eyeY - 0.18, this.position.z);
      this.camera.position.copy(targetPivot).add(lookBack);
      if (this.camera.position.y < 0.35) this.camera.position.y = 0.35;
    }
  }
}
