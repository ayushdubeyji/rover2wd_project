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

  // 64-ray VL53L5CX ToF visualizer mounted on physical front mast (supports 180 deg mount flip)
  const tofYawGroup = new THREE.Group();
  tofYawGroup.position.set(0, 0.155, -0.032);
  tofYawGroup.rotation.y = 0;
  roverRoot.add(tofYawGroup);

  const tofGroup = new THREE.Group();
  tofGroup.position.set(0, 0, -0.012);
  tofYawGroup.add(tofGroup);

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

  // Fixed world-space 3D scanner layers: extruded architectural walls + TSDF surface mesh
  const world3dGroup = new THREE.Group();
  scene.add(world3dGroup);
  world3dGroup.add(grid);

  const walls3dGroup = new THREE.Group();
  world3dGroup.add(walls3dGroup);

  const tsdfMeshGroup = new THREE.Group();
  world3dGroup.add(tsdfMeshGroup);

  const tsdfMat = new THREE.MeshStandardMaterial({
    vertexColors: true,
    roughness: 0.45,
    metalness: 0.08,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.86,
  });
  const tsdfSurfaceMesh = new THREE.Mesh(new THREE.BufferGeometry(), tsdfMat);
  tsdfSurfaceMesh.visible = false;
  tsdfMeshGroup.add(tsdfSurfaceMesh);

  const parallaxGeo = new THREE.BufferGeometry();
  const parallaxPtsObj = new THREE.Points(
    parallaxGeo,
    new THREE.PointsMaterial({ color: 0x34d399, size: 0.024, transparent: true, opacity: 0.82, sizeAttenuation: true })
  );
  parallaxPtsObj.visible = false;
  walls3dGroup.add(parallaxPtsObj);

  const wallMat = new THREE.MeshStandardMaterial({
    color: 0x0ea5e9,
    emissive: 0x0369a1,
    emissiveIntensity: 0.32,
    roughness: 0.38,
    metalness: 0.12,
    transparent: true,
    opacity: 0.62,
  });
  const wallEdgeMat = new THREE.LineBasicMaterial({ color: 0x7dd3fc, transparent: true, opacity: 0.92 });
  const wallGeomGroup = new THREE.Group();
  walls3dGroup.add(wallGeomGroup);

  // Smooth 16x16 interpolated depth surface mesh in ToF sensor frame (discontinuity-culled)
  const depthMeshGeo = new THREE.BufferGeometry();
  const depthMeshPos = new Float32Array(16 * 16 * 3);
  const depthMeshCol = new Float32Array(16 * 16 * 3);
  const depthCellM = new Float32Array(16 * 16);
  const depthCellOk = new Uint8Array(16 * 16);
  depthMeshGeo.setAttribute("position", new THREE.BufferAttribute(depthMeshPos, 3));
  depthMeshGeo.setAttribute("color", new THREE.BufferAttribute(depthMeshCol, 3));
  const depthMesh = new THREE.Mesh(
    depthMeshGeo,
    new THREE.MeshBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.48,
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
      depth16Dirs.push(new THREE.Vector3(u * tanHalf, v * tanHalf, -1.0));
    }
  }

  let showWalls3d = true;
  let showTsdfSurface = true;
  let showDepthMesh = true;

  function clearGroupChildren(group) {
    while (group.children.length > 0) {
      const child = group.children.pop();
      if (child.geometry) child.geometry.dispose();
      if (child.children) {
        child.children.forEach((sub) => {
          if (sub.geometry) sub.geometry.dispose();
        });
      }
    }
  }

  function makeWallBlock(w) {
    const x0 = Number(w.x0 || 0);
    const y0 = Number(w.y0 || 0);
    const x1 = Number(w.x1 || 0);
    const y1 = Number(w.y1 || 0);
    const z0 = Math.max(0.0, Number(w.z0 ?? 0.0));
    const z1 = Math.max(z0 + 0.14, Number(w.z1 ?? 0.34));
    // ROS (x, y, z) -> Three.js (-y, z, -x)
    const dx3 = -y1 - (-y0);
    const dz3 = -x1 - (-x0);
    const segLen = Math.hypot(dx3, dz3);
    if (segLen < 0.08) return null;
    const wallH = z1 - z0;
    const boxGeo = new THREE.BoxGeometry(segLen, wallH, 0.045);
    const mesh = new THREE.Mesh(boxGeo, wallMat);
    mesh.position.set((-y0 - y1) * 0.5, z0 + wallH * 0.5, (-x0 - x1) * 0.5);
    mesh.rotation.y = -Math.atan2(dz3, dx3);
    const rim = new THREE.LineSegments(new THREE.EdgesGeometry(boxGeo), wallEdgeMat);
    mesh.add(rim);
    return mesh;
  }

  window.onRover2wdScene3d = (msg) => {
    if (!msg) return;
    if (msg.tof_yaw_deg !== undefined) syncTofYaw(msg.tof_yaw_deg);

    if (showWalls3d) {
      clearGroupChildren(wallGeomGroup);
      if (Array.isArray(msg.walls_3d) && msg.walls_3d.length > 0) {
        msg.walls_3d.forEach((w) => {
          const block = makeWallBlock(w);
          if (block) wallGeomGroup.add(block);
        });
      }
      if (Array.isArray(msg.parallax_pts) && msg.parallax_pts.length >= 1) {
        const pts = msg.parallax_pts;
        const isNested = Array.isArray(pts[0]);
        const n = isNested ? pts.length : Math.floor(pts.length / 3);
        const pos = new Float32Array(n * 3);
        let validCount = 0;
        for (let i = 0; i < n; i += 1) {
          const rx = Number(isNested ? pts[i][0] : pts[i * 3]);
          const ry = Number(isNested ? pts[i][1] : pts[i * 3 + 1]);
          const rz = Number(isNested ? pts[i][2] : pts[i * 3 + 2]);
          if (Number.isFinite(rx) && Number.isFinite(ry) && Number.isFinite(rz)) {
            pos[validCount * 3] = -ry;
            pos[validCount * 3 + 1] = rz;
            pos[validCount * 3 + 2] = -rx;
            validCount += 1;
          }
        }
        if (validCount > 0) {
          parallaxGeo.setAttribute("position", new THREE.BufferAttribute(pos.subarray(0, validCount * 3), 3));
          parallaxGeo.computeBoundingSphere();
          parallaxPtsObj.visible = true;
        } else {
          parallaxPtsObj.visible = false;
        }
      } else {
        parallaxPtsObj.visible = false;
      }
      walls3dGroup.visible = true;
    } else {
      walls3dGroup.visible = false;
    }

    if (showTsdfSurface && msg.tsdf_mesh && Array.isArray(msg.tsdf_mesh.v) && Array.isArray(msg.tsdf_mesh.i) && msg.tsdf_mesh.i.length >= 3) {
      const rv = msg.tsdf_mesh.v;
      const ri = msg.tsdf_mesh.i;
      const nVerts = Math.floor(rv.length / 3);
      const pos = new Float32Array(nVerts * 3);
      const col = new Float32Array(nVerts * 3);
      const cTmp = new THREE.Color();
      for (let i = 0; i < nVerts; i += 1) {
        const rx = Number(rv[i * 3] || 0);
        const ry = Number(rv[i * 3 + 1] || 0);
        const rz = Number(rv[i * 3 + 2] || 0);
        pos[i * 3] = -ry;
        pos[i * 3 + 1] = rz;
        pos[i * 3 + 2] = -rx;
        const hNorm = Math.max(0.0, Math.min(1.0, rz / 0.55));
        cTmp.setHSL(0.54 - hNorm * 0.14, 0.78, 0.44 + hNorm * 0.18);
        col[i * 3] = cTmp.r;
        col[i * 3 + 1] = cTmp.g;
        col[i * 3 + 2] = cTmp.b;
      }
      const nextGeo = new THREE.BufferGeometry();
      nextGeo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
      nextGeo.setAttribute("color", new THREE.BufferAttribute(col, 3));
      nextGeo.setIndex(ri);
      nextGeo.computeVertexNormals();
      tsdfSurfaceMesh.geometry.dispose();
      tsdfSurfaceMesh.geometry = nextGeo;
      tsdfSurfaceMesh.visible = true;
      tsdfMeshGroup.visible = true;
    } else {
      tsdfSurfaceMesh.visible = false;
      tsdfMeshGroup.visible = false;
    }

    if (showDepthMesh && Array.isArray(msg.depth_16x16_mm) && msg.depth_16x16_mm.length === 256) {
      const tmp = new THREE.Color();
      let anyValid = false;
      for (let i = 0; i < 256; i += 1) {
        const mm = Number(msg.depth_16x16_mm[i] || 0);
        const ok = mm >= 60 && mm < 3400;
        const d = ok ? Math.min(2.6, mm / 1000.0) : 0.0;
        depthCellOk[i] = ok ? 1 : 0;
        depthCellM[i] = d;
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
      const validTris = [];
      for (let r = 0; r < 15; r += 1) {
        for (let c = 0; c < 15; c += 1) {
          const i0 = r * 16 + c;
          const i1 = i0 + 1;
          const i2 = (r + 1) * 16 + c;
          const i3 = i2 + 1;
          if (depthCellOk[i0] && depthCellOk[i1] && depthCellOk[i2]) {
            const dMin = Math.min(depthCellM[i0], depthCellM[i1], depthCellM[i2]);
            const dMax = Math.max(depthCellM[i0], depthCellM[i1], depthCellM[i2]);
            if (dMax - dMin <= 0.35) validTris.push(i0, i2, i1);
          }
          if (depthCellOk[i1] && depthCellOk[i2] && depthCellOk[i3]) {
            const dMin = Math.min(depthCellM[i1], depthCellM[i2], depthCellM[i3]);
            const dMax = Math.max(depthCellM[i1], depthCellM[i2], depthCellM[i3]);
            if (dMax - dMin <= 0.35) validTris.push(i1, i2, i3);
          }
        }
      }
      depthMeshGeo.setIndex(validTris);
      depthMeshGeo.attributes.position.needsUpdate = true;
      depthMeshGeo.attributes.color.needsUpdate = true;
      depthMesh.visible = anyValid && validTris.length >= 3;
    } else {
      depthMesh.visible = false;
    }
  };

  function bindToggleBtn(id, getter, setter) {
    const btn = document.getElementById(id);
    if (!btn) return;
    btn.classList.toggle("active", getter());
    btn.addEventListener("click", () => {
      setter(!getter());
      btn.classList.toggle("active", getter());
      btn.blur();
    });
  }
  bindToggleBtn("btnTwinFlatSq", () => showWalls3d, (v) => { showWalls3d = v; walls3dGroup.visible = v; });
  bindToggleBtn("btnTwinSurfel", () => showTsdfSurface, (v) => { showTsdfSurface = v; tsdfMeshGroup.visible = v; });
  bindToggleBtn("btnTwinDepthMesh", () => showDepthMesh, (v) => { showDepthMesh = v; depthMesh.visible = v; });

  let tofYawDeg = 0;
  const tofFlipBtn = document.getElementById("btnTwinTofFlip");
  function syncTofYaw(deg) {
    tofYawDeg = Number.isFinite(Number(deg)) ? Number(deg) : 0;
    const flipped = Math.abs(((tofYawDeg + 180) % 360) - 180) > 90;
    tofYawGroup.rotation.y = flipped ? Math.PI : 0;
    if (tofFlipBtn) tofFlipBtn.classList.toggle("active", flipped);
  }
  if (tofFlipBtn) {
    tofFlipBtn.addEventListener("click", () => {
      const nextDeg = Math.abs(((tofYawDeg + 180) % 360) - 180) > 90 ? 0 : 180;
      syncTofYaw(nextDeg);
      if (typeof window.sendRover2wdWsCmd === "function") {
        window.sendRover2wdWsCmd({ cmd: "set_tof_yaw", tof_yaw_deg: nextDeg });
      }
      tofFlipBtn.blur();
    });
  }

  const rayDirs = [];
  for (let r = 0; r < 8; r += 1) {
    const v = 1.0 - (2.0 * (r + 0.5)) / 8.0; // +1 top .. -1 bottom
    for (let c = 0; c < 8; c += 1) {
      const u = (2.0 * (c + 0.5)) / 8.0 - 1.0; // -1 left .. +1 right
      const vec = new THREE.Vector3(u * tanHalf, v * tanHalf, -1.0);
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
        model.rotation.y = Math.PI;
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

  function applyCamPreset(preset) {
    camPreset = preset || "follow";
    worldFollowPos = camPreset === "follow" || camPreset === "top" || camPreset === "fpv";
    document.querySelectorAll("[data-twin2wd-cam]").forEach((b) => b.classList.toggle("active", b.dataset.twin2wdCam === camPreset));
    if (camPreset === "orbit") {
      camera.position.set(0.55, 0.50, 0.62);
      if (controls) controls.target.set(0, 0.08, 0);
    } else if (camPreset === "follow") {
      camera.position.set(roverRoot.position.x + 0.52, 0.44, roverRoot.position.z + 0.56);
      if (controls) controls.target.set(roverRoot.position.x, 0.08, roverRoot.position.z);
    } else if (camPreset === "top") {
      camera.position.set(roverRoot.position.x, 1.85, roverRoot.position.z + 0.02);
      if (controls) controls.target.set(roverRoot.position.x, 0.08, roverRoot.position.z);
    } else if (camPreset === "fpv") {
      camera.position.set(roverRoot.position.x, 0.28, roverRoot.position.z + 0.36);
    }
  }

  document.querySelectorAll("[data-twin2wd-cam]").forEach((btn) => {
    btn.addEventListener("click", () => {
      applyCamPreset(btn.dataset.twin2wdCam);
      btn.blur();
    });
  });

  const reset3dBtn = document.getElementById("reset3dCamBtn");
  if (reset3dBtn) {
    reset3dBtn.addEventListener("click", () => {
      applyCamPreset(camPreset);
      reset3dBtn.blur();
    });
  }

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
    if (t.tof_yaw_deg !== undefined) syncTofYaw(t.tof_yaw_deg);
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
        const prevTx = controls.target.x;
        const prevTz = controls.target.z;
        controls.target.lerp(new THREE.Vector3(roverRoot.position.x, 0.08, roverRoot.position.z), 0.2);
        camera.position.x += controls.target.x - prevTx;
        camera.position.z += controls.target.z - prevTz;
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
