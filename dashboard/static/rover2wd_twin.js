(() => {
  const container = document.getElementById("twin2wdCanvas");
  if (!container || typeof THREE === "undefined") return;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x070b14);
  scene.fog = new THREE.FogExp2(0x070b14, 0.09);

  const camera = new THREE.PerspectiveCamera(42, Math.max(1, container.clientWidth) / Math.max(1, container.clientHeight), 0.02, 40);
  camera.position.set(0.55, 0.50, 0.62);

  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(container.clientWidth || 640, container.clientHeight || 380, false);
  if (THREE.sRGBEncoding) renderer.outputEncoding = THREE.sRGBEncoding;
  container.appendChild(renderer.domElement);

  const controls = typeof THREE.OrbitControls === "function"
    ? new THREE.OrbitControls(camera, renderer.domElement)
    : null;
  if (controls) {
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.target.set(0, 0.08, 0);
    controls.minDistance = 0.25;
    controls.maxDistance = 6.0;
    controls.maxPolarAngle = Math.PI * 0.49;
  }

  scene.add(new THREE.AmbientLight(0xdbeafe, 1.45));
  const keyLight = new THREE.DirectionalLight(0xffffff, 2.2);
  keyLight.position.set(1.8, 3.0, 2.2);
  scene.add(keyLight);
  const rimLight = new THREE.DirectionalLight(0xff7a1a, 0.85);
  rimLight.position.set(-2.0, 1.2, -1.6);
  scene.add(rimLight);
  const violetFill = new THREE.DirectionalLight(0x8b5cf6, 0.75);
  violetFill.position.set(0.0, 0.8, -2.2);
  scene.add(violetFill);

  const grid = new THREE.GridHelper(6.0, 60, 0xff7a1a, 0x1e293b);
  grid.material.transparent = true;
  grid.material.opacity = 0.55;
  scene.add(grid);

  const roverRoot = new THREE.Group();
  scene.add(roverRoot);

  // Subtle heading arrow along -Z (forward)
  const noseGeo = new THREE.ConeGeometry(0.032, 0.09, 14);
  noseGeo.rotateX(-Math.PI / 2);
  const noseMesh = new THREE.Mesh(noseGeo, new THREE.MeshBasicMaterial({ color: 0xff7a1a, transparent: true, opacity: 0.85 }));
  noseMesh.position.set(0, 0.012, -0.17);
  roverRoot.add(noseMesh);

  // Ultrasonic 0deg Front & 180deg Rear proximity rings
  function makeUsArc(zOffset, rotY) {
    const geo = new THREE.RingGeometry(0.06, 0.11, 20, 1, -Math.PI * 0.22, Math.PI * 0.44);
    geo.rotateX(-Math.PI / 2);
    geo.rotateY(rotY);
    const mat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.35, side: THREE.DoubleSide });
    const m = new THREE.Mesh(geo, mat);
    m.position.set(0, 0.055, zOffset);
    roverRoot.add(m);
    return m;
  }
  const frontUsArc = makeUsArc(-0.09, -Math.PI / 2);
  const rearUsArc = makeUsArc(0.09, Math.PI / 2);

  // 64-ray VL53L5CX ToF visualizer originating at front mast (0, 0.155, -0.045) pointing -Z
  const tofGroup = new THREE.Group();
  tofGroup.position.set(0, 0.155, -0.045);
  roverRoot.add(tofGroup);

  const rayPositions = new Float32Array(64 * 2 * 3);
  const rayColors = new Float32Array(64 * 2 * 3);
  const rayGeo = new THREE.BufferGeometry();
  rayGeo.setAttribute("position", new THREE.BufferAttribute(rayPositions, 3));
  rayGeo.setAttribute("color", new THREE.BufferAttribute(rayColors, 3));
  const rayLines = new THREE.LineSegments(
    rayGeo,
    new THREE.LineBasicMaterial({ vertexColors: true, transparent: true, opacity: 0.78 })
  );
  tofGroup.add(rayLines);

  const dotGeo = new THREE.BufferGeometry();
  const dotPos = new Float32Array(64 * 3);
  const dotCol = new Float32Array(64 * 3);
  dotGeo.setAttribute("position", new THREE.BufferAttribute(dotPos, 3));
  dotGeo.setAttribute("color", new THREE.BufferAttribute(dotCol, 3));
  const dotCloud = new THREE.Points(
    dotGeo,
    new THREE.PointsMaterial({ size: 0.018, vertexColors: true })
  );
  tofGroup.add(dotCloud);

  // Fixed world-space 3D scanner layers (Ferrolho flat squares + persistent surfels)
  const world3dGroup = new THREE.Group();
  scene.add(world3dGroup);

  const livePlanesGroup = new THREE.Group();
  world3dGroup.add(livePlanesGroup);

  const surfelMapGroup = new THREE.Group();
  world3dGroup.add(surfelMapGroup);

  // Smooth 16x16 interpolated depth surface mesh in ToF sensor frame
  const depthMeshGeo = new THREE.BufferGeometry();
  const depthMeshPos = new Float32Array(16 * 16 * 3);
  const depthMeshCol = new Float32Array(16 * 16 * 3);
  const depthMeshIdx = [];
  for (let r = 0; r < 15; r += 1) {
    for (let c = 0; c < 15; c += 1) {
      const i0 = r * 16 + c;
      const i1 = i0 + 1;
      const i2 = (r + 1) * 16 + c;
      const i3 = i2 + 1;
      depthMeshIdx.push(i0, i2, i1, i1, i2, i3);
    }
  }
  depthMeshGeo.setIndex(depthMeshIdx);
  depthMeshGeo.setAttribute("position", new THREE.BufferAttribute(depthMeshPos, 3));
  depthMeshGeo.setAttribute("color", new THREE.BufferAttribute(depthMeshCol, 3));
  const depthMesh = new THREE.Mesh(
    depthMeshGeo,
    new THREE.MeshBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.42,
      side: THREE.DoubleSide,
      wireframe: false,
      depthWrite: false,
    })
  );
  depthMesh.visible = false;
  tofGroup.add(depthMesh);

  const fovRad = (45 * Math.PI) / 180;
  const tanHalf = Math.tan(fovRad * 0.5);
  const depth16Dirs = [];
  for (let r = 0; r < 16; r += 1) {
    const v = 1.0 - (2.0 * (r + 0.5)) / 16.0;
    for (let c = 0; c < 16; c += 1) {
      const u = (2.0 * (c + 0.5)) / 16.0 - 1.0;
      depth16Dirs.push(new THREE.Vector3(u * tanHalf, v * tanHalf, -1.0).normalize());
    }
  }

  let showFlatSq = true;
  let showSurfelMap = true;
  let showDepthMesh = true;

  function makeQuadMesh(corners, colorHex, opacity, withEdge) {
    // Convert ROS world (x, y, z) -> Three.js (-y, z, -x)
    const verts = new Float32Array(12);
    for (let i = 0; i < 4; i += 1) {
      const pt = corners[i];
      verts[i * 3] = -Number(pt[1] || 0);
      verts[i * 3 + 1] = Number(pt[2] || 0);
      verts[i * 3 + 2] = -Number(pt[0] || 0);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.BufferAttribute(verts, 3));
    geo.setIndex([0, 1, 2, 0, 2, 3]);
    geo.computeVertexNormals();
    const mat = new THREE.MeshBasicMaterial({
      color: colorHex,
      transparent: true,
      opacity,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const mesh = new THREE.Mesh(geo, mat);
    if (withEdge) {
      const edges = new THREE.LineSegments(
        new THREE.EdgesGeometry(geo),
        new THREE.LineBasicMaterial({ color: colorHex, transparent: true, opacity: Math.min(1, opacity + 0.38) })
      );
      mesh.add(edges);
    }
    return mesh;
  }

  function clearGroupChildren(group) {
    while (group.children.length > 0) {
      const child = group.children.pop();
      if (child.geometry) child.geometry.dispose();
      if (child.material) child.material.dispose();
      if (child.children) {
        child.children.forEach((sub) => {
          if (sub.geometry) sub.geometry.dispose();
          if (sub.material) sub.material.dispose();
        });
      }
    }
  }

  window.onRover2wdScene3d = (msg) => {
    if (!msg) return;

    if (showFlatSq && Array.isArray(msg.live_planes)) {
      clearGroupChildren(livePlanesGroup);
      msg.live_planes.forEach((pl, idx) => {
        if (!Array.isArray(pl.corners) || pl.corners.length < 4) return;
        const col = pl.kind === "wall" ? (idx === 0 ? 0x22d3ee : 0x34d399) : pl.kind === "floor" ? 0x64748b : 0xfbbf24;
        livePlanesGroup.add(makeQuadMesh(pl.corners, col, 0.34, true));
        if (Array.isArray(pl.c) && Array.isArray(pl.n)) {
          const orig = new THREE.Vector3(-pl.c[1], pl.c[2], -pl.c[0]);
          const dir = new THREE.Vector3(-pl.n[1], pl.n[2], -pl.n[0]).normalize();
          livePlanesGroup.add(new THREE.ArrowHelper(dir, orig, 0.18, col, 0.05, 0.03));
        }
      });
      livePlanesGroup.visible = true;
    } else {
      livePlanesGroup.visible = false;
    }

    if (showSurfelMap && Array.isArray(msg.surfels)) {
      clearGroupChildren(surfelMapGroup);
      msg.surfels.forEach((s) => {
        if (!Array.isArray(s.corners) || s.corners.length < 4) return;
        const col = s.kind === "wall" ? 0x0284c7 : 0xd97706;
        surfelMapGroup.add(makeQuadMesh(s.corners, col, 0.24, true));
      });
      surfelMapGroup.visible = true;
    } else {
      surfelMapGroup.visible = false;
    }

    if (showDepthMesh && Array.isArray(msg.depth_16x16_mm) && msg.depth_16x16_mm.length === 256) {
      const tmp = new THREE.Color();
      let anyValid = false;
      for (let i = 0; i < 256; i += 1) {
        const mm = Number(msg.depth_16x16_mm[i] || 0);
        const ok = mm >= 60 && mm < 3500;
        const d = ok ? Math.min(2.6, mm / 1000.0) : 0.05;
        if (ok) anyValid = true;
        const dir = depth16Dirs[i];
        depthMeshPos[i * 3] = dir.x * d;
        depthMeshPos[i * 3 + 1] = dir.y * d;
        depthMeshPos[i * 3 + 2] = dir.z * d;
        tmp.setHex(!ok ? 0x0f172a : d < 0.3 ? 0xef4444 : d < 0.7 ? 0xf59e0b : d < 1.3 ? 0x10b981 : 0x38bdf8);
        depthMeshCol[i * 3] = tmp.r;
        depthMeshCol[i * 3 + 1] = tmp.g;
        depthMeshCol[i * 3 + 2] = tmp.b;
      }
      depthMeshGeo.attributes.position.needsUpdate = true;
      depthMeshGeo.attributes.color.needsUpdate = true;
      depthMesh.visible = anyValid;
    } else {
      depthMesh.visible = false;
    }
  };

  function bindToggleBtn(id, getter, setter, labelOn) {
    const btn = document.getElementById(id);
    if (!btn) return;
    btn.classList.toggle("active", getter());
    btn.addEventListener("click", () => {
      setter(!getter());
      btn.classList.toggle("active", getter());
      btn.blur();
    });
  }
  bindToggleBtn("btnTwinFlatSq", () => showFlatSq, (v) => { showFlatSq = v; livePlanesGroup.visible = v; });
  bindToggleBtn("btnTwinSurfel", () => showSurfelMap, (v) => { showSurfelMap = v; surfelMapGroup.visible = v; });
  bindToggleBtn("btnTwinDepthMesh", () => showDepthMesh, (v) => { showDepthMesh = v; depthMesh.visible = v; });

  const rayDirs = [];
  for (let r = 0; r < 8; r += 1) {
    const v = 1.0 - (2.0 * (r + 0.5)) / 8.0; // +1 top .. -1 bottom
    for (let c = 0; c < 8; c += 1) {
      const u = (2.0 * (c + 0.5)) / 8.0 - 1.0; // -1 left .. +1 right
      const vec = new THREE.Vector3(u * tanHalf, v * tanHalf, -1.0).normalize();
      rayDirs.push(vec);
    }
  }

  function updateTofRays(tofArray, dim) {
    const use4 = dim === 4;
    const count = use4 ? 16 : 64;
    const tmpColor = new THREE.Color();
    for (let i = 0; i < 64; i += 1) {
      const srcIdx = use4 ? Math.floor(i / 4) : i;
      const valid = i < count && tofArray && tofArray[srcIdx] > 15 && tofArray[srcIdx] < 3950;
      const distM = valid ? Math.min(2.6, tofArray[srcIdx] / 1000.0) : 0.0;
      const dir = rayDirs[i];
      const base = i * 6;

      rayPositions[base] = 0;
      rayPositions[base + 1] = 0;
      rayPositions[base + 2] = 0;
      rayPositions[base + 3] = dir.x * distM;
      rayPositions[base + 4] = dir.y * distM;
      rayPositions[base + 5] = dir.z * distM;

      if (!valid) {
        tmpColor.setHex(0x1e293b);
      } else if (distM < 0.25) {
        tmpColor.setHex(0xef4444);
      } else if (distM < 0.55) {
        tmpColor.setHex(0xff7a1a);
      } else if (distM < 1.1) {
        tmpColor.setHex(0x10b981);
      } else {
        tmpColor.setHex(0x38bdf8);
      }

      rayColors[base] = 0.25;
      rayColors[base + 1] = 0.35;
      rayColors[base + 2] = 0.55;
      rayColors[base + 3] = tmpColor.r;
      rayColors[base + 4] = tmpColor.g;
      rayColors[base + 5] = tmpColor.b;

      dotPos[i * 3] = dir.x * distM;
      dotPos[i * 3 + 1] = dir.y * distM;
      dotPos[i * 3 + 2] = dir.z * distM;
      dotCol[i * 3] = tmpColor.r;
      dotCol[i * 3 + 1] = tmpColor.g;
      dotCol[i * 3 + 2] = tmpColor.b;
    }
    rayGeo.attributes.position.needsUpdate = true;
    rayGeo.attributes.color.needsUpdate = true;
    dotGeo.attributes.position.needsUpdate = true;
    dotGeo.attributes.color.needsUpdate = true;
  }

  // Fallback placeholder + async Tripo GLB loader
  const statusEl = document.getElementById("twin2wdStatus");
  const placeholder = new THREE.Mesh(
    new THREE.BoxGeometry(0.14, 0.04, 0.16),
    new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.7 })
  );
  placeholder.position.y = 0.04;
  roverRoot.add(placeholder);

  async function load2wdGlb() {
    if (typeof THREE.GLTFLoader !== "function") return;
    const loader = new THREE.GLTFLoader();
    if (typeof MeshoptDecoder !== "undefined") {
      try {
        if (MeshoptDecoder.ready) await MeshoptDecoder.ready;
        loader.setMeshoptDecoder(MeshoptDecoder);
      } catch {
        // ignore meshopt init warning
      }
    }
    loader.load(
      "/static/rover2wd_model.glb",
      (gltf) => {
        const model = gltf.scene;
        model.updateMatrixWorld(true);
        const box = new THREE.Box3().setFromObject(model);
        const c = box.getCenter(new THREE.Vector3());
        model.position.x -= c.x;
        model.position.z -= c.z;
        model.position.y -= box.min.y;
        roverRoot.remove(placeholder);
        roverRoot.add(model);
        if (statusEl) {
          statusEl.textContent = "3D GLB LIVE";
          statusEl.className = "pill pill-ok";
        }
      },
      undefined,
      () => {
        if (statusEl) {
          statusEl.textContent = "3D FALLBACK";
          statusEl.className = "pill pill-warn";
        }
      }
    );
  }
  load2wdGlb();

  let camPreset = "follow";
  const targetQuat = new THREE.Quaternion();
  const desiredPos = new THREE.Vector3(0, 0, 0);
  const desiredWorldOffset = new THREE.Vector3(0, 0, 0);
  const attEuler = new THREE.Euler(0, 0, 0, "YXZ");
  let worldFollowPos = true;

  document.querySelectorAll("[data-twin2wd-cam]").forEach((btn) => {
    btn.addEventListener("click", () => {
      camPreset = btn.dataset.twin2wdCam;
      worldFollowPos = camPreset === "follow" || camPreset === "top" || camPreset === "fpv";
      document.querySelectorAll("[data-twin2wd-cam]").forEach((b) => b.classList.toggle("active", b === btn));
      if (camPreset === "orbit") {
        camera.position.set(0.55, 0.50, 0.62);
        if (controls) controls.target.set(0, 0.08, 0);
      } else if (camPreset === "follow") {
        camera.position.set(roverRoot.position.x + 0.52, 0.44, roverRoot.position.z + 0.56);
        if (controls) controls.target.set(roverRoot.position.x, 0.08, roverRoot.position.z);
      } else if (camPreset === "top") {
        camera.position.set(roverRoot.position.x, 1.85, roverRoot.position.z + 0.02);
        if (controls) controls.target.copy(roverRoot.position);
      } else if (camPreset === "fpv") {
        camera.position.set(roverRoot.position.x, 0.28, roverRoot.position.z + 0.36);
      }
      btn.blur();
    });
  });

  window.onRover2wdTelemetry = (t) => {
    if (!t) return;
    const poseX = Number(t.pose?.x || 0);
    const poseY = Number(t.pose?.y || 0);
    const yawRad = Number(t.pose?.yaw ?? t.pose?.yaw_rad ?? 0);

    if (worldFollowPos && t.pose) {
      // ROS ENU (x fwd, y left) -> Three.js (-Z fwd, -X left)
      desiredPos.set(-poseY, 0, -poseX);
      desiredWorldOffset.set(0, 0, 0);
    } else {
      desiredPos.set(0, 0, 0);
      // In Orbit mode, keep rover centered while translating world 3D room relative to rover!
      desiredWorldOffset.set(poseY, 0, poseX);
    }

    const rollRad = (Number(t.imu_rpy_deg?.roll || 0) * Math.PI) / 180.0;
    const pitchRad = (Number(t.imu_rpy_deg?.pitch || 0) * Math.PI) / 180.0;
    attEuler.set(-pitchRad, yawRad, -rollRad, "YXZ");
    targetQuat.setFromEuler(attEuler);

    const tofArr = Array.isArray(t.tof_mm) ? t.tof_mm : (Array.isArray(t.tof?.mm) ? t.tof.mm : null);
    if (tofArr) {
      const res = Number(t.tof_resolution ?? t.tof?.resolution ?? 64);
      const dim = res === 16 ? 4 : 8;
      updateTofRays(tofArr, dim);
      if (t.tuning) {
        tofGroup.rotation.x = (-Number(t.tuning.tof_pitch_deg || 0) * Math.PI) / 180;
      }
    }

    const aux = t.aux_sensors || t.aux || {};
    const fUs = Number(aux.front_us_mm || 4000);
    const rUs = Number(aux.rear_mm || 4000);
    frontUsArc.material.color.setHex(fUs < 220 ? 0xef4444 : fUs < 500 ? 0xff7a1a : 0x38bdf8);
    frontUsArc.material.opacity = fUs < 1500 ? 0.65 : 0.22;
    rearUsArc.material.color.setHex(rUs < 220 ? 0xef4444 : rUs < 500 ? 0xff7a1a : 0x8b5cf6);
    rearUsArc.material.opacity = rUs < 1500 ? 0.65 : 0.22;
  };

  window.resizeRover2wd3d = () => {
    const w = container.clientWidth;
    const h = container.clientHeight;
    if (w > 10 && h > 10) {
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h, false);
    }
  };
  window.addEventListener("resize", window.resizeRover2wd3d);
  if (typeof ResizeObserver === "function") {
    const ro = new ResizeObserver(() => window.resizeRover2wd3d());
    ro.observe(container);
  }
  requestAnimationFrame(window.resizeRover2wd3d);

  function animate() {
    requestAnimationFrame(animate);
    roverRoot.position.lerp(desiredPos, 0.22);
    roverRoot.quaternion.slerp(targetQuat, 0.28);
    world3dGroup.position.lerp(desiredWorldOffset, 0.22);
    if (controls) {
      if (camPreset === "follow" || camPreset === "top") {
        controls.target.lerp(new THREE.Vector3(roverRoot.position.x, 0.08, roverRoot.position.z), 0.2);
      } else if (camPreset === "fpv") {
        const back = new THREE.Vector3(0, 0.22, 0.42).applyQuaternion(roverRoot.quaternion);
        const ahead = new THREE.Vector3(0, 0.08, -0.55).applyQuaternion(roverRoot.quaternion);
        camera.position.lerp(roverRoot.position.clone().add(back), 0.18);
        controls.target.lerp(roverRoot.position.clone().add(ahead), 0.25);
      }
      controls.update();
    }
    renderer.render(scene, camera);
  }
  updateTofRays(null, 8);
  animate();
})();
