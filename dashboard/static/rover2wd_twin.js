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
  renderer.setSize(container.clientWidth || 640, container.clientHeight || 380);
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

  const fovRad = (45 * Math.PI) / 180;
  const tanHalf = Math.tan(fovRad * 0.5);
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

  let camPreset = "orbit";
  const targetQuat = new THREE.Quaternion();
  const desiredPos = new THREE.Vector3(0, 0, 0);
  let worldFollowPos = false;

  document.querySelectorAll("[data-twin2wd-cam]").forEach((btn) => {
    btn.addEventListener("click", () => {
      camPreset = btn.dataset.twin2wdCam;
      worldFollowPos = camPreset === "follow";
      document.querySelectorAll("[data-twin2wd-cam]").forEach((b) => b.classList.toggle("active", b === btn));
      if (camPreset === "orbit") {
        camera.position.set(0.52, 0.44, 0.56);
        if (controls) controls.target.set(0, 0.08, 0);
      } else if (camPreset === "top") {
        camera.position.set(0, 1.35, 0.01);
        if (controls) controls.target.copy(roverRoot.position);
      } else if (camPreset === "fpv") {
        camera.position.set(roverRoot.position.x, 0.24, roverRoot.position.z + 0.30);
      }
      btn.blur();
    });
  });

  window.onRover2wdTelemetry = (t) => {
    if (!t) return;
    if (worldFollowPos && t.pose) {
      // ROS ENU (x fwd, y left) -> Three.js (-Z fwd, -X left)
      desiredPos.set(-Number(t.pose.y || 0), 0, -Number(t.pose.x || 0));
    } else {
      desiredPos.set(0, 0, 0);
    }

    if (t.quat) {
      // Convert ROS quaternion (x=fwd, y=left, z=up) into Three.js (x=right=-y, y=up=z, z=back=-x)
      const qx = Number(t.quat.x || 0);
      const qy = Number(t.quat.y || 0);
      const qz = Number(t.quat.z || 0);
      const qw = Number(t.quat.w ?? 1);
      targetQuat.set(-qy, qz, -qx, qw).normalize();
    } else if (t.pose) {
      targetQuat.setFromAxisAngle(new THREE.Vector3(0, 1, 0), Number(t.pose.yaw_rad || 0));
    }

    if (t.tof && Array.isArray(t.tof.mm)) {
      const dim = t.tof.resolution === 16 ? 4 : 8;
      updateTofRays(t.tof.mm, dim);
      if (t.tuning) {
        tofGroup.rotation.x = (-Number(t.tuning.tof_pitch_deg || 0) * Math.PI) / 180;
      }
    }

    const aux = t.aux || {};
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
      renderer.setSize(w, h);
    }
  };
  window.addEventListener("resize", window.resizeRover2wd3d);

  function animate() {
    requestAnimationFrame(animate);
    roverRoot.position.lerp(desiredPos, 0.22);
    roverRoot.quaternion.slerp(targetQuat, 0.28);
    if (controls) {
      if (camPreset === "follow") {
        controls.target.lerp(new THREE.Vector3(roverRoot.position.x, 0.08, roverRoot.position.z), 0.2);
      }
      controls.update();
    }
    renderer.render(scene, camera);
  }
  updateTofRays(null, 8);
  animate();
})();
