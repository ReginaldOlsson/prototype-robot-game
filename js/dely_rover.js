import * as THREE from '../vendor/three.module.js';
import { resolveWorldCollision } from './level.js';

/**
 * DELY-G2 Dual-Gauss 6-Wheel Autonomous Rover Agent
 * Uses our real open-source GLB (DelyBot 6-wheel spec + slim Nano Banana rubber tires + twin 8-stage Gauss pods).
 *
 * Grounded Real-World Robotics Mechanics:
 *  - Skid-steer chassis aiming (must pivot whole 6-wheel hull to line up twin side-mounted Gauss pods!)
 *  - Alternating Left/Right Gauss volleys with audible capacitor charge-up telegraph & dual red aiming lasers
 *  - Front camera visor weak-point: 1 slug to the front visor BLINDS its optical perception!
 *  - Verticality counterplay: fixed flank Gauss guns cannot elevate > ~22 deg (climbing containers beats them!)
 *  - RF Mesh Alerting: when spotting H1, broadcasts an expanding RF pulse that alerts nearby rovers.
 */

export class DelyG2Rover {
  constructor(id, gltfSceneTemplate, waypoints, scene, level) {
    this.id = id;
    this.scene = scene;
    this.level = level;
    this.waypoints = waypoints.map((p) => new THREE.Vector3(p[0], 0, p[1]));
    this.wpIdx = 0;

    this.root = new THREE.Group();
    this.root.position.copy(this.waypoints[0]);
    this.scene.add(this.root);

    // Clone real dely_g2_rover.glb (Blender +X forward -> rotate -PI/2 around Y so +Z is forward!)
    this.model = gltfSceneTemplate.clone(true);
    this.model.rotation.y = -Math.PI / 2;
    this.model.traverse((obj) => {
      if (obj.isMesh) {
        obj.castShadow = true;
        obj.receiveShadow = true;
      }
    });
    this.root.add(this.model);

    // Locate all 6 slim rubber wheel nodes for real wheel rotation
    this.wheels = [];
    this.model.traverse((obj) => {
      if (obj.name && obj.name.startsWith('Wheel_') && obj.name.endsWith('_Root')) {
        this.wheels.push(obj);
      }
    });

    // Twin red aiming laser beams from the Left & Right flank Gauss pods
    const laserMat = new THREE.LineBasicMaterial({
      color: 0xff2626,
      transparent: true,
      opacity: 0.78,
    });
    this.lasers = [];
    for (const sideX of [-0.26, 0.26]) {
      const geo = new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(sideX, 0.37, 0.26),
        new THREE.Vector3(sideX, 0.37, 14.0),
      ]);
      const line = new THREE.Line(geo, laserMat.clone());
      line.visible = false;
      this.root.add(line);
      this.lasers.push(line);
    }

    // Status LED halo / RF alert ring above rover lid
    this.rfRingMat = new THREE.MeshBasicMaterial({
      color: 0xff5522,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.0,
    });
    this.rfRing = new THREE.Mesh(new THREE.RingGeometry(0.45, 0.62, 28), this.rfRingMat);
    this.rfRing.rotation.x = -Math.PI / 2;
    this.rfRing.position.y = 0.62;
    this.root.add(this.rfRing);
    this.rfPulse = 0;

    // Localized invisible hitboxes:
    // 1) Front camera visor weakpoint (blinds optical strip on 1 hit!)
    this.visorHit = new THREE.Mesh(
      new THREE.BoxGeometry(0.46, 0.16, 0.16),
      new THREE.MeshBasicMaterial({ visible: false })
    );
    this.visorHit.position.set(0, 0.48, 0.31);
    this.visorHit.userData = { type: 'rover_visor', entity: this };
    this.root.add(this.visorHit);

    // 2) Main armored chassis & twin Gauss flanks
    this.hullHit = new THREE.Mesh(
      new THREE.BoxGeometry(0.68, 0.56, 0.72),
      new THREE.MeshBasicMaterial({ visible: false })
    );
    this.hullHit.position.set(0, 0.32, 0.0);
    this.hullHit.userData = { type: 'rover_hull', entity: this };
    this.root.add(this.hullHit);

    level.shootableMeshes.push(this.visorHit, this.hullHit);

    // Tactical state
    this.hp = 100;
    this.alive = true;
    this.blinded = false;
    this.blindTimer = 0;
    this.state = 'PATROL'; // PATROL | SUSPICIOUS | COMBAT | BLINDED | DISABLED
    this.alertLevel = 0;   // 0..1
    this.lastKnownPos = null;
    this.investigateTimer = 0;
    this.chargeTimer = 0;
    this.fireCooldown = 0;
    this.nextPod = 1; // alternates +1 (left) and -1 (right) Gauss pods
    this.wheelAngle = 0;
    this.yaw = 0;
    this.elevationBlocked = false;
  }

  get position() {
    return this.root.position;
  }

  alertFromExternal(pos) {
    if (!this.alive || this.blinded) return;
    this.lastKnownPos = pos.clone();
    this.investigateTimer = 8.0;
    if (this.state === 'PATROL') {
      this.state = 'SUSPICIOUS';
      this.alertLevel = Math.max(this.alertLevel, 0.65);
    }
  }

  takeDamage(amount, hitPart, onEvent) {
    if (!this.alive) return;
    if (hitPart === 'rover_visor' && !this.blinded) {
      this.blinded = true;
      this.blindTimer = 10.0;
      this.state = 'BLINDED';
      this.hp -= Math.round(amount * 0.65);
      onEvent('visor_blind', this);
    } else {
      this.hp -= amount;
    }

    if (this.hp <= 0) {
      this.hp = 0;
      this.alive = false;
      this.state = 'DISABLED';
      this.lasers.forEach((l) => (l.visible = false));
      // Subtle slumped tilt on shutdown
      this.root.rotation.z = 0.08;
      this.root.rotation.x = 0.05;
      // Drop salvageable 67.2V battery cell next to disabled rover!
      this.level.spawnBatteryPickup(this.root.position.x + 0.5, 0, this.root.position.z + 0.4);
      onEvent('rover_disabled', this);
    } else if (!this.blinded && this.state === 'PATROL') {
      this.state = 'SUSPICIOUS';
      this.alertLevel = 0.75;
    }
  }

  _canSeePlayer(playerPos, playerEyeY, raycaster) {
    if (this.blinded) return false;
    const origin = new THREE.Vector3(this.root.position.x, 0.50, this.root.position.z);
    const target = new THREE.Vector3(playerPos.x, playerEyeY - 0.35, playerPos.z);
    const toPlayer = target.clone().sub(origin);
    const dist = toPlayer.length();
    if (dist > 25.0) return false;

    // Horizontal FOV check (130 deg front panoramic visor)
    const fwd = new THREE.Vector3(Math.sin(this.yaw), 0, Math.cos(this.yaw));
    const flatDir = new THREE.Vector3(toPlayer.x, 0, toPlayer.z).normalize();
    const cosAngle = fwd.dot(flatDir);
    if (cosAngle < Math.cos((65 * Math.PI) / 180)) return false;

    // Vertical FOV limit of low-slung front visor (~38 deg up)
    const pitch = Math.atan2(toPlayer.y, Math.hypot(toPlayer.x, toPlayer.z));
    if (pitch > 0.68) return false;

    // Line-of-sight occlusion raycast against level walls/containers
    raycaster.set(origin, toPlayer.normalize());
    raycaster.far = dist - 0.35;
    const hits = raycaster.intersectObjects(this.level.shootableMeshes, false);
    for (const h of hits) {
      if (h.object === this.visorHit || h.object === this.hullHit) continue;
      if (h.object.userData?.type === 'rover_hull' || h.object.userData?.type === 'rover_visor') continue;
      return false; // occluded by cover!
    }
    return true;
  }

  update(dt, player, raycaster, allRovers, audio, onRoverFire, onRFAlert) {
    // Animate RF mesh pulse ring
    if (this.rfPulse > 0) {
      this.rfPulse = Math.max(0, this.rfPulse - dt * 1.4);
      const s = 1.0 + (1.0 - this.rfPulse) * 14.0;
      this.rfRing.scale.set(s, s, 1);
      this.rfRingMat.opacity = this.rfPulse * 0.65;
    } else {
      this.rfRingMat.opacity = 0;
    }

    if (!this.alive) return;

    if (this.fireCooldown > 0) this.fireCooldown -= dt;

    // Blinded erratic diagnostic spin/retreat mode
    if (this.blinded) {
      this.state = 'BLINDED';
      this.yaw += dt * 1.85;
      this.root.rotation.y = this.yaw;
      this.wheelAngle += dt * 3.2;
      this.wheels.forEach((w) => (w.rotation.z = -this.wheelAngle));
      this.lasers.forEach((l, i) => {
        l.visible = Math.sin(performance.now() * 0.02 + i) > 0;
      });
      return;
    }

    const pPos = player.position;
    const sees = this._canSeePlayer(pPos, player.eyeY, raycaster);
    const distToPlayer = Math.hypot(pPos.x - this.root.position.x, pPos.z - this.root.position.z);

    // Acoustic detection if player sprints close behind or fires a loud high-charge Gauss shot
    const heardPlayer = player.lastNoiseLevel > 0.25 && distToPlayer < player.lastNoiseRange;
    if (heardPlayer && !sees) {
      this.lastKnownPos = pPos.clone();
      this.investigateTimer = 6.0;
      if (this.state === 'PATROL') this.state = 'SUSPICIOUS';
    }

    if (sees) {
      const detectRate = player.crouched ? 0.9 : 1.75;
      this.alertLevel = Math.min(1.0, this.alertLevel + dt * detectRate);
      this.lastKnownPos = pPos.clone();
      this.investigateTimer = 7.5;
      if (this.alertLevel >= 1.0 && this.state !== 'COMBAT') {
        this.state = 'COMBAT';
        this.rfPulse = 1.0;
        onRFAlert(this);
        // Broadcast RF mesh packet to nearby rovers within 24m!
        for (const other of allRovers) {
          if (other !== this && other.position.distanceTo(this.position) < 24.0) {
            other.alertFromExternal(pPos);
          }
        }
      } else if (this.state === 'PATROL' && this.alertLevel > 0.25) {
        this.state = 'SUSPICIOUS';
      }
    } else {
      this.alertLevel = Math.max(0, this.alertLevel - dt * 0.28);
      if (this.investigateTimer > 0) {
        this.investigateTimer -= dt;
      } else if (this.state !== 'PATROL') {
        this.state = 'PATROL';
        this.chargeTimer = 0;
      }
    }

    let moveSpeed = 0;
    let targetYaw = this.yaw;

    if (this.state === 'PATROL') {
      this.lasers.forEach((l) => (l.visible = false));
      const wp = this.waypoints[this.wpIdx];
      const dx = wp.x - this.root.position.x;
      const dz = wp.z - this.root.position.z;
      const d = Math.hypot(dx, dz);
      if (d < 0.75) {
        this.wpIdx = (this.wpIdx + 1) % this.waypoints.length;
      } else {
        targetYaw = Math.atan2(dx, dz);
        const yawDiff = this._wrapAngle(targetYaw - this.yaw);
        if (Math.abs(yawDiff) < 0.35) moveSpeed = 1.55;
      }
    } else if (this.state === 'SUSPICIOUS' || (this.state === 'COMBAT' && !sees)) {
      this.lasers.forEach((l) => (l.visible = true));
      this.chargeTimer = Math.max(0, this.chargeTimer - dt * 1.5);
      if (this.lastKnownPos) {
        const dx = this.lastKnownPos.x - this.root.position.x;
        const dz = this.lastKnownPos.z - this.root.position.z;
        if (Math.hypot(dx, dz) > 2.8) {
          targetYaw = Math.atan2(dx, dz);
          if (Math.abs(this._wrapAngle(targetYaw - this.yaw)) < 0.45) moveSpeed = 1.95;
        } else {
          // Scan left & right at last known coordinates
          targetYaw = this.yaw + Math.sin(performance.now() * 0.0025) * 0.9;
        }
      }
    } else if (this.state === 'COMBAT' && sees) {
      const dx = pPos.x - this.root.position.x;
      const dz = pPos.z - this.root.position.z;
      targetYaw = Math.atan2(dx, dz);
      const yawDiff = this._wrapAngle(targetYaw - this.yaw);

      // Verticality check! Fixed flank Gauss pods cannot pitch above ~22 deg!
      const elevAngle = Math.atan2((player.eyeY - 0.45) - 0.38, Math.max(0.5, distToPlayer));
      this.elevationBlocked = elevAngle > 0.39;

      this.lasers.forEach((l) => {
        l.visible = true;
        l.material.color.setHex(this.chargeTimer > 0.25 ? 0xffaa00 : 0xff2626);
      });

      if (this.elevationBlocked) {
        // Back up to gain firing angle!
        if (Math.abs(yawDiff) < 0.5) moveSpeed = -1.3;
        this.chargeTimer = 0;
      } else if (distToPlayer > 14.0 && Math.abs(yawDiff) < 0.3) {
        moveSpeed = 2.0;
      } else if (Math.abs(yawDiff) < 0.16 && this.fireCooldown <= 0) {
        // Skid-steer aligned! Charge alternating flank Gauss pod (0.65s audible telegraph)
        this.chargeTimer += dt;
        if (this.chargeTimer >= 0.68) {
          this.chargeTimer = 0;
          this.fireCooldown = 0.85;
          this.nextPod *= -1;
          const muzzleWorld = new THREE.Vector3(this.nextPod * 0.26, 0.38, 0.30)
            .applyAxisAngle(new THREE.Vector3(0, 1, 0), this.yaw)
            .add(this.root.position);
          const aimTarget = new THREE.Vector3(
            pPos.x + (Math.random() - 0.5) * 0.32,
            player.eyeY - 0.35 + (Math.random() - 0.5) * 0.24,
            pPos.z + (Math.random() - 0.5) * 0.32
          );
          audio.playGaussFire(0.72, distToPlayer);
          onRoverFire(this, muzzleWorld, aimTarget);
        }
      }
    }

    // Skid-steer yaw integration
    const turnRate = this.state === 'COMBAT' ? 2.45 : 1.75;
    const dyaw = this._wrapAngle(targetYaw - this.yaw);
    const stepYaw = Math.sign(dyaw) * Math.min(Math.abs(dyaw), turnRate * dt);
    this.yaw = this._wrapAngle(this.yaw + stepYaw);
    this.root.rotation.y = this.yaw;

    // Move along chassis heading & collide cleanly with walls/containers
    if (Math.abs(moveSpeed) > 0.01) {
      this.root.position.x += Math.sin(this.yaw) * moveSpeed * dt;
      this.root.position.z += Math.cos(this.yaw) * moveSpeed * dt;
      resolveWorldCollision(this.root.position, 0.45, 0.62, this.level.colliders);
      this.root.position.y = 0.0;
    }

    // Spin all 6 slim rubber wheels physically (omega = v / 0.112 + skid-steer differential!)
    const wheelDelta = (moveSpeed * dt) / 0.112 + Math.abs(stepYaw) * 0.8;
    this.wheelAngle += wheelDelta;
    for (const w of this.wheels) {
      w.rotation.z = -this.wheelAngle;
    }
  }

  _wrapAngle(a) {
    while (a > Math.PI) a -= Math.PI * 2;
    while (a < -Math.PI) a += Math.PI * 2;
    return a;
  }
}
