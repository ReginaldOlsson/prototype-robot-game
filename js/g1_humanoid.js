import * as THREE from '../vendor/three.module.js';
import { resolveWorldCollision } from './level.js';

/**
 * G1-PATROL — Unitree G1 Light COTS Perimeter Humanoid Enemy Agent
 * Uses our real simulation-rigged open-source g1_patrol_sim_rigged.glb (29-DoF Unitree G1
 * with MuJoCo Whole-Body IK G1_Patrol_Walk & G1_Combat_Aim + compact 4-Stage Gauss PDW).
 *
 * Tactical Contrast vs DELY-G2 Rover:
 *  - Compact 1.32m bipedal silhouette with high-vis orange proving-ground shoulder bands & red head visor
 *  - CAN pitch its arms upward to engage H1 on shipping container roofs (covering DELY-G2's blindspot!)
 *  - Fires rapid 3-round low-damage 4-Stage Gauss PDW bursts after a 0.65s target verification lock
 *  - Head optical sensor weakpoint (2.2x critical damage) & drops salvageable lithium cells when disabled
 */

export class G1PatrolHumanoid {
  constructor(id, gltfInstance, waypoints, scene, level) {
    this.id = id;
    this.scene = scene;
    this.level = level;
    this.waypoints = waypoints.map((p) => new THREE.Vector3(p[0], 0, p[1]));
    this.wpIdx = 0;

    this.root = new THREE.Group();
    this.root.position.copy(this.waypoints[0]);
    this.scene.add(this.root);

    // Real open-source Unitree G1 GLB (Blender +X forward -> rotate -PI/2 around Y so +Z is forward)
    this.model = gltfInstance.scene;
    this.model.rotation.y = -Math.PI / 2;
    this.model.traverse((o) => {
      if (o.isMesh) {
        o.castShadow = true;
        o.receiveShadow = true;
      }
    });
    this.root.add(this.model);

    // Real MuJoCo Whole-Body IK AnimationMixer
    this.mixer = new THREE.AnimationMixer(this.model);
    this.actions = {};
    for (const clip of gltfInstance.animations) {
      this.actions[clip.name] = this.mixer.clipAction(clip);
    }
    this.activeAction = null;
    this._playAction('G1_Patrol_Walk', 0.0, 1.0);

    // Aim laser beam from compact 4-stage Gauss PDW during combat lock
    const lGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-0.12, 0.96, 0.34),
      new THREE.Vector3(-0.12, 0.96, 14.0),
    ]);
    this.laserMat = new THREE.LineBasicMaterial({ color: 0xffaa22, transparent: true, opacity: 0.75 });
    this.laser = new THREE.Line(lGeo, this.laserMat);
    this.laser.visible = false;
    this.root.add(this.laser);

    // RF alert pulse ring
    this.rfRingMat = new THREE.MeshBasicMaterial({
      color: 0xff3860,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.0,
    });
    this.rfRing = new THREE.Mesh(new THREE.RingGeometry(0.4, 0.56, 24), this.rfRingMat);
    this.rfRing.rotation.x = -Math.PI / 2;
    this.rfRing.position.y = 1.35;
    this.root.add(this.rfRing);
    this.rfPulse = 0;

    // Localized Hitboxes (1.32m Unitree G1 proportions)
    this.headHit = new THREE.Mesh(
      new THREE.BoxGeometry(0.28, 0.28, 0.28),
      new THREE.MeshBasicMaterial({ visible: false })
    );
    this.headHit.position.set(0, 1.24, 0.03);
    this.headHit.userData = { type: 'g1_head', entity: this };
    this.root.add(this.headHit);

    this.torsoHit = new THREE.Mesh(
      new THREE.BoxGeometry(0.48, 0.95, 0.38),
      new THREE.MeshBasicMaterial({ visible: false })
    );
    this.torsoHit.position.set(0, 0.62, 0.0);
    this.torsoHit.userData = { type: 'g1_torso', entity: this };
    this.root.add(this.torsoHit);

    level.shootableMeshes.push(this.headHit, this.torsoHit);

    // Tactical state
    this.hp = 90;
    this.alive = true;
    this.state = 'PATROL'; // PATROL | SUSPICIOUS | COMBAT | DISABLED
    this.alertLevel = 0;
    this.lastKnownPos = null;
    this.investigateTimer = 0;
    this.burstLeft = 0;
    this.burstTimer = 0;
    this.fireCooldown = 0;
    this.yaw = 0;
    this.fallProgress = 0;
  }

  get position() {
    return this.root.position;
  }

  _playAction(name, fadeSec = 0.16, timeScale = 1.0) {
    const next = this.actions[name];
    if (!next) return;
    next.timeScale = timeScale;
    if (this.activeAction === name) {
      if (!next.isRunning()) next.play();
      return;
    }
    const prev = this.activeAction ? this.actions[this.activeAction] : null;
    next.reset().setEffectiveWeight(1.0).play();
    if (prev && fadeSec > 0) next.crossFadeFrom(prev, fadeSec, false);
    this.activeAction = name;
  }

  alertFromExternal(pos) {
    if (!this.alive) return;
    this.lastKnownPos = pos.clone();
    this.investigateTimer = 9.0;
    if (this.state === 'PATROL') {
      this.state = 'SUSPICIOUS';
      this.alertLevel = Math.max(this.alertLevel, 0.6);
    }
  }

  takeDamage(amount, hitPart, onEvent) {
    if (!this.alive) return;
    const isHead = hitPart === 'g1_head';
    const effDmg = isHead ? Math.round(amount * 2.2) : amount;
    this.hp -= effDmg;
    if (this.hp <= 0) {
      this.hp = 0;
      this.alive = false;
      this.state = 'DISABLED';
      this.laser.visible = false;
      this.mixer.stopAllAction();
      this.level.spawnBatteryPickup(this.root.position.x + 0.4, 0, this.root.position.z + 0.35);
      onEvent('g1_disabled', this, isHead);
    } else {
      if (isHead) onEvent('g1_headshot', this, true);
      if (this.state === 'PATROL') {
        this.state = 'SUSPICIOUS';
        this.alertLevel = 0.8;
      }
    }
  }

  _canSeePlayer(playerPos, playerEyeY, raycaster) {
    const origin = new THREE.Vector3(this.root.position.x, 1.24, this.root.position.z);
    const target = new THREE.Vector3(playerPos.x, playerEyeY - 0.3, playerPos.z);
    const toP = target.clone().sub(origin);
    const dist = toP.length();
    if (dist > 28.0) return false;

    const fwd = new THREE.Vector3(Math.sin(this.yaw), 0, Math.cos(this.yaw));
    const flatDir = new THREE.Vector3(toP.x, 0, toP.z).normalize();
    if (fwd.dot(flatDir) < Math.cos((68 * Math.PI) / 180)) return false;

    raycaster.set(origin, toP.normalize());
    raycaster.far = dist - 0.35;
    const hits = raycaster.intersectObjects(this.level.shootableMeshes, false);
    for (const h of hits) {
      const t = h.object.userData?.type;
      if (h.object === this.headHit || h.object === this.torsoHit) continue;
      if (t === 'g1_head' || t === 'g1_torso' || t === 'rover_hull' || t === 'rover_visor') continue;
      return false;
    }
    return true;
  }

  update(dt, player, raycaster, allRovers, allG1s, audio, onG1Fire, onRFAlert) {
    if (this.rfPulse > 0) {
      this.rfPulse = Math.max(0, this.rfPulse - dt * 1.4);
      const s = 1.0 + (1.0 - this.rfPulse) * 14.0;
      this.rfRing.scale.set(s, s, 1);
      this.rfRingMat.opacity = this.rfPulse * 0.65;
    } else {
      this.rfRingMat.opacity = 0;
    }

    if (!this.alive) {
      // Smooth mechanical fall backward onto ground on power shutdown
      if (this.fallProgress < 1.0) {
        this.fallProgress = Math.min(1.0, this.fallProgress + dt * 2.8);
        const eased = this.fallProgress * this.fallProgress;
        this.model.rotation.z = eased * (Math.PI * 0.47);
        this.root.position.y = 0.08 * eased;
      }
      return;
    }

    if (this.fireCooldown > 0) this.fireCooldown -= dt;

    const pPos = player.position;
    const sees = this._canSeePlayer(pPos, player.eyeY, raycaster);
    const distToPlayer = Math.hypot(pPos.x - this.root.position.x, pPos.z - this.root.position.z);

    if (player.lastNoiseLevel > 0.25 && distToPlayer < player.lastNoiseRange && !sees) {
      this.lastKnownPos = pPos.clone();
      this.investigateTimer = 7.0;
      if (this.state === 'PATROL') this.state = 'SUSPICIOUS';
    }

    if (sees) {
      const rate = player.crouched ? 1.1 : 2.1;
      this.alertLevel = Math.min(1.0, this.alertLevel + dt * rate);
      this.lastKnownPos = pPos.clone();
      this.investigateTimer = 8.0;
      if (this.alertLevel >= 1.0 && this.state !== 'COMBAT') {
        this.state = 'COMBAT';
        this.rfPulse = 1.0;
        onRFAlert(this);
        for (const r of allRovers) if (r.position.distanceTo(this.position) < 26) r.alertFromExternal(pPos);
        for (const g of allG1s) if (g !== this && g.position.distanceTo(this.position) < 26) g.alertFromExternal(pPos);
      } else if (this.state === 'PATROL' && this.alertLevel > 0.2) {
        this.state = 'SUSPICIOUS';
      }
    } else {
      this.alertLevel = Math.max(0, this.alertLevel - dt * 0.25);
      if (this.investigateTimer > 0) this.investigateTimer -= dt;
      else if (this.state !== 'PATROL') this.state = 'PATROL';
    }

    let moveSpeed = 0;
    let targetYaw = this.yaw;

    if (this.state === 'PATROL') {
      this.laser.visible = false;
      const wp = this.waypoints[this.wpIdx];
      const dx = wp.x - this.root.position.x;
      const dz = wp.z - this.root.position.z;
      if (Math.hypot(dx, dz) < 0.7) {
        this.wpIdx = (this.wpIdx + 1) % this.waypoints.length;
      } else {
        targetYaw = Math.atan2(dx, dz);
        if (Math.abs(this._wrap(targetYaw - this.yaw)) < 0.45) moveSpeed = 1.25;
      }
    } else if (this.state === 'SUSPICIOUS' || (this.state === 'COMBAT' && !sees)) {
      this.laser.visible = true;
      this.laserMat.color.setHex(0xffbb22);
      if (this.lastKnownPos) {
        const dx = this.lastKnownPos.x - this.root.position.x;
        const dz = this.lastKnownPos.z - this.root.position.z;
        if (Math.hypot(dx, dz) > 3.5) {
          targetYaw = Math.atan2(dx, dz);
          if (Math.abs(this._wrap(targetYaw - this.yaw)) < 0.5) moveSpeed = 1.65;
        } else {
          targetYaw = this.yaw + Math.sin(performance.now() * 0.003) * 0.8;
        }
      }
    } else if (this.state === 'COMBAT' && sees) {
      const dx = pPos.x - this.root.position.x;
      const dz = pPos.z - this.root.position.z;
      targetYaw = Math.atan2(dx, dz);
      this.laser.visible = true;
      this.laserMat.color.setHex(0xff3333);

      // Update laser line to point up/down at player's actual elevation (even on containers!)
      const relPos = new THREE.Vector3(dx, player.eyeY - 0.35 - 0.96, dz).applyAxisAngle(
        new THREE.Vector3(0, 1, 0),
        -this.yaw
      );
      const posAttr = this.laser.geometry.attributes.position;
      posAttr.setXYZ(1, relPos.x, 0.96 + relPos.y, relPos.z);
      posAttr.needsUpdate = true;

      if (distToPlayer > 17.0 && Math.abs(this._wrap(targetYaw - this.yaw)) < 0.4) {
        moveSpeed = 1.6;
      } else if (Math.abs(this._wrap(targetYaw - this.yaw)) < 0.25) {
        if (this.burstLeft > 0) {
          this.burstTimer -= dt;
          if (this.burstTimer <= 0) {
            this.burstLeft--;
            this.burstTimer = 0.14;
            const muzzle = new THREE.Vector3(-0.12, 0.96, 0.36)
              .applyAxisAngle(new THREE.Vector3(0, 1, 0), this.yaw)
              .add(this.root.position);
            const aimT = new THREE.Vector3(
              pPos.x + (Math.random() - 0.5) * 0.42,
              player.eyeY - 0.35 + (Math.random() - 0.5) * 0.30,
              pPos.z + (Math.random() - 0.5) * 0.42
            );
            audio.playGaussFire(0.38, distToPlayer); // light rapid 4-stage PDW snap!
            onG1Fire(this, muzzle, aimT);
          }
        } else if (this.fireCooldown <= 0) {
          this.burstLeft = 3;
          this.burstTimer = 0.05;
          this.fireCooldown = 1.45;
        }
      }
    }

    const dyaw = this._wrap(targetYaw - this.yaw);
    this.yaw = this._wrap(this.yaw + Math.sign(dyaw) * Math.min(Math.abs(dyaw), 3.4 * dt));
    this.root.rotation.y = this.yaw;

    if (moveSpeed > 0.05) {
      this.root.position.x += Math.sin(this.yaw) * moveSpeed * dt;
      this.root.position.z += Math.cos(this.yaw) * moveSpeed * dt;
      resolveWorldCollision(this.root.position, 0.34, 1.35, this.level.colliders);
      this.root.position.y = 0.0;
      this._playAction('G1_Patrol_Walk', 0.16, moveSpeed / 0.95);
    } else {
      this._playAction('G1_Combat_Aim', 0.16, 0.85);
    }
    this.mixer.update(dt);
  }

  _wrap(a) {
    while (a > Math.PI) a -= Math.PI * 2;
    while (a < -Math.PI) a += Math.PI * 2;
    return a;
  }
}
