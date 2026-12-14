import * as THREE from '../vendor/three.module.js';

/**
 * Act 1 — Sector 01: Outer Logistics Yard ("The Proving Ground")
 * Grounded Eastern-European military logistics base converted into an automated robotics test yard.
 * Provides:
 *   - Walkable AABB obstacles & elevated container roof + ramp (verticality vs DELY-G2!)
 *   - 2 rotating security CCTV cameras (destructible with silent low-charge Gauss taps)
 *   - Salvageable 67.2V battery crates (replenish H1's 864Wh power & repair actuators)
 *   - Control Bunker Telemetry Terminal (mission objective) + Extraction Pad
 *   - Livox Mid-360 LiDAR wireframe edge overlays for active 3D scanning
 */

function makeConcreteTexture() {
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 512;
  const g = c.getContext('2d');
  g.fillStyle = '#33383d';
  g.fillRect(0, 0, 512, 512);
  // Subtle concrete grain & expansion joints
  for (let i = 0; i < 6500; i++) {
    const v = 45 + Math.floor(Math.random() * 28);
    g.fillStyle = `rgb(${v},${v + 2},${v + 4})`;
    g.fillRect(Math.random() * 512, Math.random() * 512, 2, 2);
  }
  g.strokeStyle = 'rgba(18, 22, 25, 0.55)';
  g.lineWidth = 3;
  g.strokeRect(2, 2, 508, 508);
  g.beginPath();
  g.moveTo(256, 0);
  g.lineTo(256, 512);
  g.moveTo(0, 256);
  g.lineTo(512, 256);
  g.stroke();

  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(22, 22);
  return tex;
}

function makeContainerTexture(baseHex, stripeHex) {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 128;
  const g = c.getContext('2d');
  g.fillStyle = baseHex;
  g.fillRect(0, 0, 256, 128);
  // Corrugated steel vertical ribs
  for (let x = 0; x < 256; x += 12) {
    g.fillStyle = 'rgba(0,0,0,0.22)';
    g.fillRect(x, 0, 4, 128);
    g.fillStyle = 'rgba(255,255,255,0.06)';
    g.fillRect(x + 4, 0, 2, 128);
  }
  // Industrial stencil stripe
  g.fillStyle = stripeHex;
  g.fillRect(14, 16, 68, 12);
  g.fillStyle = 'rgba(235,235,230,0.75)';
  g.font = 'bold 14px monospace';
  g.fillText('PG-SEC01', 16, 46);
  const tex = new THREE.CanvasTexture(c);
  tex.wrapS = tex.wrapT = THREE.ClampToEdgeWrapping;
  return tex;
}

export function buildSector01Level(scene) {
  const colliders = []; // { minX, maxX, minY, maxY, minZ, maxZ, walkableTop, isRamp, rampDir }
  const shootableMeshes = [];
  const lidarWireframes = [];
  const cctvList = [];
  const batteryPickups = [];

  // Lighting: Crisp overcast Eastern-European military daylight/dusk (classic Project IGI atmosphere!)
  scene.background = new THREE.Color(0x4a5b6c);
  scene.fog = new THREE.FogExp2(0x465666, 0.0115);

  const hemi = new THREE.HemisphereLight(0xc2d8ee, 0x3b444c, 1.75);
  scene.add(hemi);

  const moonDir = new THREE.DirectionalLight(0xfff4e2, 2.05);
  moonDir.position.set(26, 42, 22);
  moonDir.castShadow = true;
  moonDir.shadow.mapSize.set(2048, 2048);
  moonDir.shadow.camera.near = 5;
  moonDir.shadow.camera.far = 130;
  const sc = 56;
  moonDir.shadow.camera.left = -sc;
  moonDir.shadow.camera.right = sc;
  moonDir.shadow.camera.top = sc;
  moonDir.shadow.camera.bottom = -sc;
  moonDir.shadow.bias = -0.0006;
  scene.add(moonDir);

  // Materials
  const concreteTex = makeConcreteTexture();
  const matGround = new THREE.MeshStandardMaterial({ map: concreteTex, roughness: 0.9, metalness: 0.05 });
  const matWall = new THREE.MeshStandardMaterial({ color: 0x454c52, roughness: 0.88, metalness: 0.08 });
  const matBarrier = new THREE.MeshStandardMaterial({ color: 0x5c6266, roughness: 0.86 });
  const matSteelDark = new THREE.MeshStandardMaterial({ color: 0x252a30, roughness: 0.55, metalness: 0.72 });
  const matOliveTruck = new THREE.MeshStandardMaterial({ color: 0x3a4332, roughness: 0.75, metalness: 0.25 });
  const matHazard = new THREE.MeshStandardMaterial({ color: 0xd9a816, roughness: 0.5 });
  const matContOlive = new THREE.MeshStandardMaterial({ map: makeContainerTexture('#3b4837', '#d8a618'), roughness: 0.72, metalness: 0.35 });
  const matContRust = new THREE.MeshStandardMaterial({ map: makeContainerTexture('#643c2c', '#e0d8c8'), roughness: 0.78, metalness: 0.32 });
  const matContSlate = new THREE.MeshStandardMaterial({ map: makeContainerTexture('#323e4a', '#d8a618'), roughness: 0.7, metalness: 0.38 });
  const matLidarEdge = new THREE.LineBasicMaterial({
    color: 0x22f5c8,
    transparent: true,
    opacity: 0.0,
    depthTest: true,
  });

  // Ground pad (120m x 120m)
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(120, 120), matGround);
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  ground.userData = { surface: 'concrete' };
  scene.add(ground);
  shootableMeshes.push(ground);

  // Painted yellow lane markings across logistics yard
  for (const lz of [-20, 0, 20]) {
    const stripe = new THREE.Mesh(new THREE.PlaneGeometry(58, 0.35), matHazard);
    stripe.rotation.x = -Math.PI / 2;
    stripe.position.set(0, 0.015, lz);
    scene.add(stripe);
  }

  // Helper: add solid box with collider + LiDAR wireframe overlay
  function addSolidBox(x, y, z, w, h, d, mat, walkableTop = true, addLidar = true) {
    const geom = new THREE.BoxGeometry(w, h, d);
    const mesh = new THREE.Mesh(geom, mat);
    mesh.position.set(x, y + h / 2, z);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.userData = { surface: mat === matSteelDark ? 'metal' : 'concrete' };
    scene.add(mesh);
    shootableMeshes.push(mesh);

    if (addLidar) {
      const edges = new THREE.EdgesGeometry(geom);
      const line = new THREE.LineSegments(edges, matLidarEdge);
      line.position.copy(mesh.position);
      scene.add(line);
      lidarWireframes.push(line);
    }

    colliders.push({
      minX: x - w / 2,
      maxX: x + w / 2,
      minY: y,
      maxY: y + h,
      minZ: z - d / 2,
      maxZ: z + d / 2,
      walkableTop,
    });
    return mesh;
  }

  // 1) Perimeter Security Walls (76m x 84m compound)
  addSolidBox(0, 0, -40, 76, 4.2, 1.2, matWall, false);
  addSolidBox(0, 0, 42, 76, 4.2, 1.2, matWall, false);
  addSolidBox(-38, 0, 1, 1.2, 4.2, 82, matWall, false);
  addSolidBox(38, 0, 1, 1.2, 4.2, 82, matWall, false);

  // 2) Insertion Cover Barriers (South, z ~ +30) — safe crouch-cover to scan yard first!
  addSolidBox(-3.5, 0, 29, 5.2, 1.15, 0.75, matBarrier, true);
  addSolidBox(4.8, 0, 26, 4.4, 1.15, 0.75, matBarrier, true);
  addSolidBox(-12, 0, 22, 6.2, 2.6, 2.5, matContOlive, true);

  // 3) Central Logistics Yard Shipping Containers & Tactical Lanes
  addSolidBox(-14, 0, 6, 2.6, 2.6, 8.2, matContSlate, true);
  addSolidBox(11, 0, 11, 6.4, 2.6, 2.6, matContRust, true);
  addSolidBox(16, 0, -2, 2.6, 2.6, 8.0, matContOlive, true);
  addSolidBox(-3, 0, -4, 6.8, 2.6, 2.6, matContRust, true);

  // Walkable Steel Ramp leading up onto the central container (-3, 0, -4) -> lets H1 climb above DELY-G2's gun cone!
  const rampW = 2.4, rampH = 2.6, rampL = 5.4;
  const rampX = -9.1, rampZ = -4.0;
  const rampGeom = new THREE.BoxGeometry(rampL, 0.22, rampW);
  const rampMesh = new THREE.Mesh(rampGeom, matSteelDark);
  const rampAngle = Math.atan2(rampH, rampL);
  rampMesh.position.set(rampX, rampH / 2 - 0.08, rampZ);
  rampMesh.rotation.z = rampAngle;
  rampMesh.castShadow = true;
  rampMesh.receiveShadow = true;
  scene.add(rampMesh);
  shootableMeshes.push(rampMesh);
  // Add stepped walkable ramp collider slices so player smoothly walks straight up onto the roof!
  const rampSteps = 14;
  for (let s = 0; s < rampSteps; s++) {
    const frac = (s + 1) / rampSteps;
    const sx = rampX - rampL / 2 + (s + 0.5) * (rampL / rampSteps);
    const sh = frac * rampH;
    colliders.push({
      minX: sx - (rampL / rampSteps) * 0.55,
      maxX: sx + (rampL / rampSteps) * 0.55,
      minY: 0,
      maxY: sh,
      minZ: rampZ - rampW / 2,
      maxZ: rampZ + rampW / 2,
      walkableTop: true,
      isRamp: true,
    });
  }

  // Low crouch-height jersey barriers across central yard
  addSolidBox(2, 0, 14, 4.6, 1.12, 0.7, matBarrier, true);
  addSolidBox(-6, 0, 12, 0.7, 1.12, 4.4, matBarrier, true);
  addSolidBox(8, 0, -10, 4.5, 1.12, 0.7, matBarrier, true);
  addSolidBox(-18, 0, -12, 4.8, 1.12, 0.7, matBarrier, true);

  // 4) Automated Barracks / Charging Bay (West side, x = -28, z = -4)
  addSolidBox(-29, 0, -4, 9.5, 4.0, 14.0, matWall, false);
  // Glowing amber charging-dock shutter door
  const dockDoor = new THREE.Mesh(
    new THREE.BoxGeometry(0.25, 2.4, 3.6),
    new THREE.MeshStandardMaterial({ color: 0x2b3036, emissive: 0x452605, roughness: 0.6 })
  );
  dockDoor.position.set(-24.2, 1.2, -4);
  scene.add(dockDoor);

  // 5) Retrofitted Unmanned Military Supply Truck (East side, x = 25, z = 18)
  // Classic Soviet Ural silhouette with welded steel windshield armor + roof LiDAR mast!
  addSolidBox(25, 0.7, 18, 2.7, 2.0, 5.2, matOliveTruck, true); // Cargo bed
  addSolidBox(25, 0.7, 14.2, 2.5, 1.85, 2.2, matOliveTruck, true); // Armored cab
  // Welded steel armor plate over windshield + roof LiDAR dome
  const visorPlate = new THREE.Mesh(new THREE.BoxGeometry(2.2, 0.65, 0.14), matSteelDark);
  visorPlate.position.set(25, 2.05, 13.06);
  scene.add(visorPlate);
  const truckLidar = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.18, 0.32, 16), matSteelDark);
  truckLidar.position.set(25, 2.75, 14.2);
  scene.add(truckLidar);
  const wheelMat = new THREE.MeshStandardMaterial({ color: 0x151719, roughness: 0.9 });
  for (const wx of [23.6, 26.4]) {
    for (const wz of [13.9, 17.0, 19.3]) {
      const w = new THREE.Mesh(new THREE.CylinderGeometry(0.55, 0.55, 0.36, 18), wheelMat);
      w.rotation.z = Math.PI / 2;
      w.position.set(wx, 0.55, wz);
      scene.add(w);
    }
  }

  // 6) Control Bunker (North, z = -29) housing the Sector 01 Telemetry Terminal
  addSolidBox(-6.5, 0, -29, 9.0, 3.8, 10.0, matWall, false); // West bunker wing
  addSolidBox(6.5, 0, -29, 9.0, 3.8, 10.0, matWall, false);  // East bunker wing
  addSolidBox(0, 0, -33.5, 4.4, 3.8, 1.0, matWall, false);   // Back wall
  addSolidBox(0, 3.4, -29, 4.4, 0.45, 10.0, matWall, false); // Bunker roof overhang

  // Telemetry Terminal Desk inside the open Control Bunker alcove (0, 0, -31.2)
  const terminalGroup = new THREE.Group();
  terminalGroup.position.set(0, 0, -31.2);
  const termBase = new THREE.Mesh(new THREE.BoxGeometry(1.6, 1.05, 0.85), matSteelDark);
  termBase.position.y = 0.525;
  terminalGroup.add(termBase);
  const termScreenMat = new THREE.MeshStandardMaterial({
    color: 0x093842,
    emissive: 0x10d8f2,
    emissiveIntensity: 1.6,
    roughness: 0.25,
  });
  const termScreen = new THREE.Mesh(new THREE.BoxGeometry(1.15, 0.58, 0.08), termScreenMat);
  termScreen.position.set(0, 1.38, -0.1);
  termScreen.rotation.x = -0.18;
  terminalGroup.add(termScreen);
  const termLight = new THREE.PointLight(0x16e0ff, 2.2, 10);
  termLight.position.set(0, 1.8, 0.6);
  terminalGroup.add(termLight);
  scene.add(terminalGroup);

  // 7) Extraction Zone Beacon (South-East Gate Pad, x = 22, z = 34)
  const extractGroup = new THREE.Group();
  extractGroup.position.set(22, 0.03, 34);
  const extractRingMat = new THREE.MeshBasicMaterial({
    color: 0x1ee690,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.25,
  });
  const extractRing = new THREE.Mesh(new THREE.RingGeometry(2.1, 2.6, 32), extractRingMat);
  extractRing.rotation.x = -Math.PI / 2;
  extractGroup.add(extractRing);
  const extractLight = new THREE.PointLight(0x22ff99, 0.0, 14);
  extractLight.position.y = 2.0;
  extractGroup.add(extractLight);
  scene.add(extractGroup);

  // 8) Floodlight Poles + Red Radar Tower + 2 Destructible Rotating Security CCTV Cameras
  function addFloodlightPole(x, z, withCCTV = false, cctvYawCenter = 0) {
    addSolidBox(x, 0, z, 0.32, 7.2, 0.32, matSteelDark, false, false);
    const lamp = new THREE.Mesh(
      new THREE.BoxGeometry(0.9, 0.22, 0.5),
      new THREE.MeshBasicMaterial({ color: 0xffd28a })
    );
    lamp.position.set(x, 7.2, z);
    scene.add(lamp);
    const pt = new THREE.PointLight(0xffb862, 18.0, 34, 1.5);
    pt.position.set(x, 6.8, z);
    scene.add(pt);

    if (withCCTV) {
      const camPivot = new THREE.Group();
      camPivot.position.set(x, 5.2, z);
      const body = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.24, 0.55), matSteelDark);
      body.position.set(0, 0, 0.25);
      const lensMat = new THREE.MeshStandardMaterial({
        color: 0x220404,
        emissive: 0xff2222,
        emissiveIntensity: 2.2,
      });
      const lens = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, 0.12, 12), lensMat);
      lens.rotation.x = Math.PI / 2;
      lens.position.set(0, 0, 0.55);
      // Translucent volumetric optical scan cone
      const coneMat = new THREE.MeshBasicMaterial({
        color: 0x38e2ff,
        transparent: true,
        opacity: 0.09,
        side: THREE.DoubleSide,
        depthWrite: false,
      });
      const cone = new THREE.Mesh(new THREE.ConeGeometry(4.6, 15.0, 18, 1, true), coneMat);
      cone.rotation.x = -Math.PI / 2;
      cone.position.set(0, 0, 8.0);

      // Generous invisible hit sphere around camera head for crisp stealth sniping
      const hitBox = new THREE.Mesh(
        new THREE.BoxGeometry(0.75, 0.65, 0.9),
        new THREE.MeshBasicMaterial({ visible: false })
      );
      hitBox.position.set(0, 0, 0.32);

      camPivot.add(body, lens, cone, hitBox);
      camPivot.rotation.x = 0.28; // angled down into yard
      scene.add(camPivot);

      const cctvEntry = {
        id: `CCTV-0${cctvList.length + 1}`,
        pivot: camPivot,
        lensMat,
        cone,
        coneMat,
        hitBox,
        yawCenter: cctvYawCenter,
        sweepAmp: 0.72,
        phase: cctvList.length * 2.1,
        alive: true,
        alertTimer: 0,
        position: new THREE.Vector3(x, 5.2, z),
      };
      hitBox.userData = { type: 'cctv', entity: cctvEntry };
      body.userData = { type: 'cctv', entity: cctvEntry };
      lens.userData = { type: 'cctv', entity: cctvEntry };
      shootableMeshes.push(hitBox, body, lens);
      cctvList.push(cctvEntry);
    }
  }

  addFloodlightPole(-16, 19, true, 0.35);   // CCTV-01 guarding south-west yard approach
  addFloodlightPole(14, -17, true, -2.55);  // CCTV-02 guarding north control bunker approach
  addFloodlightPole(-20, -24, false);
  addFloodlightPole(24, 6, false);

  // Iconic IGI Radar Lattice Tower in background north-east
  addSolidBox(28, 0, -32, 3.2, 16.0, 3.2, matSteelDark, false, true);
  const dish = new THREE.Mesh(new THREE.CylinderGeometry(2.8, 0.6, 1.0, 16), matWall);
  dish.rotation.x = Math.PI / 2.6;
  dish.position.set(28, 17.5, -32);
  scene.add(dish);
  const beacon = new THREE.Mesh(
    new THREE.SphereGeometry(0.28, 12, 12),
    new THREE.MeshBasicMaterial({ color: 0xff2211 })
  );
  beacon.position.set(28, 19.6, -32);
  scene.add(beacon);

  // 9) Salvageable 67.2V Battery Cell Crates
  function spawnBatteryPickup(x, y, z) {
    const grp = new THREE.Group();
    grp.position.set(x, y + 0.22, z);
    const box = new THREE.Mesh(
      new THREE.BoxGeometry(0.46, 0.32, 0.32),
      new THREE.MeshStandardMaterial({ color: 0x263238, roughness: 0.45, metalness: 0.45 })
    );
    const strip = new THREE.Mesh(
      new THREE.BoxGeometry(0.48, 0.08, 0.34),
      new THREE.MeshStandardMaterial({ color: 0x1ee690, emissive: 0x16d982, emissiveIntensity: 1.5 })
    );
    strip.position.y = 0.06;
    grp.add(box, strip);
    scene.add(grp);
    const item = { group: grp, position: grp.position, collected: false };
    batteryPickups.push(item);
    return item;
  }

  spawnBatteryPickup(-22.5, 0, -4.0);   // Outside Automated Charging Bay
  spawnBatteryPickup(-2.5, 2.6, -4.0);  // On top of the ramp-accessible container roof!
  spawnBatteryPickup(19.5, 0, 16.5);    // Next to the unmanned supply truck
  spawnBatteryPickup(-2.2, 0, -30.5);   // Inside Control Bunker

  return {
    colliders,
    shootableMeshes,
    lidarWireframes,
    matLidarEdge,
    cctvList,
    batteryPickups,
    spawnBatteryPickup,
    terminal: {
      position: new THREE.Vector3(0, 1.0, -31.2),
      screenMat: termScreenMat,
      light: termLight,
      hacked: false,
      progress: 0,
    },
    extraction: {
      position: new THREE.Vector3(22, 0, 34),
      ringMat: extractRingMat,
      light: extractLight,
      active: false,
    },
    radarDish: dish,
  };
}

/**
 * Resolves circle-vs-AABB collision in XZ + returns walkable floor height under (x, y, z).
 */
export function resolveWorldCollision(pos, radius, height, colliders) {
  let floorY = 0.0;
  for (const c of colliders) {
    // Check XZ overlap
    if (pos.x + radius > c.minX && pos.x - radius < c.maxX &&
        pos.z + radius > c.minZ && pos.z - radius < c.maxZ) {
      // Can we stand on top of this collider? (Step-up tolerance 0.48m for smooth ramp walking!)
      if (c.walkableTop && pos.y >= c.maxY - 0.52) {
        if (c.maxY > floorY) floorY = c.maxY;
        continue;
      }
      // Otherwise push horizontally out of solid obstacle if vertically overlapping
      if (pos.y < c.maxY - 0.05 && pos.y + height > c.minY) {
        const penLeft = (pos.x + radius) - c.minX;
        const penRight = c.maxX - (pos.x - radius);
        const penFront = (pos.z + radius) - c.minZ;
        const penBack = c.maxZ - (pos.z - radius);
        const minPen = Math.min(penLeft, penRight, penFront, penBack);
        if (minPen === penLeft) pos.x = c.minX - radius;
        else if (minPen === penRight) pos.x = c.maxX + radius;
        else if (minPen === penFront) pos.z = c.minZ - radius;
        else pos.z = c.maxZ + radius;
      }
    }
  }
  return floorY;
}
