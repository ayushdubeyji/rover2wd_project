(() => {
  const MODE_MANUAL = 0;
  const MODE_HIGH_SPEED_SCURVE = 1;
  const MODE_SEMI_AUTO_ASSIST = 2;
  const MODE_ROS2_NAV = 3;
  const MODE_TABLE = 5;
  const MODE_AUTO_MAP = 6;
  const MODE_ANIMAL = 7;
  const MODE_ESTOP = 255;

  const state = {
    ws: null,
    telemetry: null,
    map: null,
    walls3d: [],
    viewScalePxPerM: 68,
    panOffsetXM: 0.0,
    panOffsetYM: 0.0,
    followRover2d: true,
    suppressNextMapClickUntil: 0,
    keysDown: new Set(),
    joyActive: false,
    joyNormX: 0.0,
    joyNormY: 0.0,
    driveInterval: null,
    tuningDirtyUntil: 0,
    runtimeDirtyUntil: 0,
  };

  const els = {
    connBadge: document.getElementById("connBadge"),
    runtimeBadge: document.getElementById("runtimeBadge"),
    wifiBadge: document.getElementById("wifiBadge"),
    espnowBadge: document.getElementById("espnowBadge"),
    batteryBadge: document.getElementById("batteryBadge"),
    runtimeModeSelect: document.getElementById("runtimeModeSelect"),
    liveHostInput: document.getElementById("liveHostInput"),
    serialPortSelect: document.getElementById("serialPortSelect"),
    applyRuntimeBtn: document.getElementById("applyRuntimeBtn"),
    modeBtns: Array.from(document.querySelectorAll(".mode-btn")),
    estopBtn: document.getElementById("estopBtn"),
    clearEstopBtn: document.getElementById("clearEstopBtn"),
    drawerToggleBtn: document.getElementById("drawerToggleBtn"),
    workspaceGrid: document.getElementById("workspaceGrid"),
    poseHud: document.getElementById("poseHud"),
    mapSourceSelect: document.getElementById("mapSourceSelect"),
    scan360Btn: document.getElementById("scan360Btn"),
    returnHomeBtn: document.getElementById("returnHomeBtn"),
    zeroOdomBtn: document.getElementById("zeroOdomBtn"),
    clearMapBtn: document.getElementById("clearMapBtn"),
    follow2dBtn: document.getElementById("follow2dBtn"),
    recenterMapBtn: document.getElementById("recenterMapBtn"),
    zoomInMapBtn: document.getElementById("zoomInMapBtn"),
    zoomOutMapBtn: document.getElementById("zoomOutMapBtn"),
    zoomLevelBadge: document.getElementById("zoomLevelBadge"),
    mapCanvas: document.getElementById("mapCanvas"),
    mapStatsText: document.getElementById("mapStatsText"),
    recoveryStateBadge: document.getElementById("recoveryStateBadge"),
    navGoalBadge: document.getElementById("navGoalBadge"),
    tofResBadge: document.getElementById("tofResBadge"),
    clearLeftVal: document.getElementById("clearLeftVal"),
    clearCenterVal: document.getElementById("clearCenterVal"),
    clearRightVal: document.getElementById("clearRightVal"),
    clearFrontUsCard: document.getElementById("clearFrontUsCard"),
    clearFrontUsVal: document.getElementById("clearFrontUsVal"),
    clearRearCard: document.getElementById("clearRearCard"),
    clearRearVal: document.getElementById("clearRearVal"),
    tofHeatmapGrid: document.getElementById("tofHeatmapGrid"),
    cmdVelReadout: document.getElementById("cmdVelReadout"),
    joystickPad: document.getElementById("joystickPad"),
    joystickKnob: document.getElementById("joystickKnob"),
    keyW: document.getElementById("keyW"),
    keyA: document.getElementById("keyA"),
    keyS: document.getElementById("keyS"),
    keyD: document.getElementById("keyD"),
    seqReadout: document.getElementById("seqReadout"),
    maxPwmSlider: document.getElementById("maxPwmSlider"),
    maxPwmOut: document.getElementById("maxPwmOut"),
    driveSpeedSlider: document.getElementById("driveSpeedSlider"),
    driveSpeedOut: document.getElementById("driveSpeedOut"),
    speedPresetBtns: Array.from(document.querySelectorAll("[data-speed-pct]")),
    pwmWarnBadge: document.getElementById("pwmWarnBadge"),
    pwmPreset85Btn: document.getElementById("pwmPreset85Btn"),
    pwmPreset95Btn: document.getElementById("pwmPreset95Btn"),
    leftTrimSlider: document.getElementById("leftTrimSlider"),
    leftTrimOut: document.getElementById("leftTrimOut"),
    rightTrimSlider: document.getElementById("rightTrimSlider"),
    rightTrimOut: document.getElementById("rightTrimOut"),
    scurveKpSlider: document.getElementById("scurveKpSlider"),
    scurveKpOut: document.getElementById("scurveKpOut"),
    estopDistSlider: document.getElementById("estopDistSlider"),
    estopDistOut: document.getElementById("estopDistOut"),
    tofPitchSlider: document.getElementById("tofPitchSlider"),
    tofPitchOut: document.getElementById("tofPitchOut"),
    wheelTrackInput: document.getElementById("wheelTrackInput"),
    encSlotsInput: document.getElementById("encSlotsInput"),
    invertLeftToggle: document.getElementById("invertLeftToggle"),
    invertRightToggle: document.getElementById("invertRightToggle"),
    magFusionToggle: document.getElementById("magFusionToggle"),
    i2c1MhzToggle: document.getElementById("i2c1MhzToggle"),
    singleEncToggle: document.getElementById("singleEncToggle"),
    telWifiCh: document.getElementById("telWifiCh"),
    telEspnow: document.getElementById("telEspnow"),
    telEncoders: document.getElementById("telEncoders"),
    telPwm: document.getElementById("telPwm"),
    telImuRpy: document.getElementById("telImuRpy"),
    telI2cAddrs: document.getElementById("telI2cAddrs"),
    telRearSensor: document.getElementById("telRearSensor"),
    telBattery: document.getElementById("telBattery"),
    otaForm: document.getElementById("otaForm"),
    otaModeSelect: document.getElementById("otaModeSelect"),
    otaHostInput: document.getElementById("otaHostInput"),
    otaFileInput: document.getElementById("otaFileInput"),
    otaProgress: document.getElementById("otaProgress"),
    otaStatusText: document.getElementById("otaStatusText"),
  };

  const offscreenGridCanvas = document.createElement("canvas");
  const offscreenGridCtx = offscreenGridCanvas.getContext("2d");

  function sendWs(payload) {
    if (state.ws && state.ws.readyState === WebSocket.OPEN) {
      state.ws.send(JSON.stringify(payload));
    }
  }
  window.sendRover2wdWsCmd = sendWs;

  function connectWebSocket() {
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    const wsUrl = window.FLEET_CONFIG
      ? window.FLEET_CONFIG.get2wdWsUrl()
      : `${proto}//${window.location.host}/ws`;
    const ws = new WebSocket(wsUrl);
    state.ws = ws;
    window.trigger2wdEstop = () => sendWs({ cmd: "estop" });

    ws.addEventListener("open", () => {
      els.connBadge.textContent = "WS CONNECTED";
      els.connBadge.className = "pill pill-ok";
    });

    ws.addEventListener("message", (ev) => {
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch {
        return;
      }
      if (msg.type === "telemetry") {
        state.telemetry = msg;
        renderTelemetryHud(msg);
      } else if (msg.type === "map") {
        state.map = msg;
        rebuildOffscreenOccupancy(msg);
        renderMapStats(msg);
      } else if (msg.type === "scene_3d") {
        if (Array.isArray(msg.walls_3d)) {
          state.walls3d = msg.walls_3d;
        }
        if (typeof window.onRover2wdScene3d === "function") {
          window.onRover2wdScene3d(msg);
        }
      }
    });

    ws.addEventListener("close", () => {
      els.connBadge.textContent = "RECONNECTING...";
      els.connBadge.className = "pill pill-offline";
      setTimeout(connectWebSocket, 1200);
    });
  }

  function tofColorCss(mm) {
    if (mm >= 3950) {
      return "#1e293b";
    }
    if (mm < 250) {
      return "#dc2626";
    }
    if (mm < 550) {
      return "#ea580c";
    }
    if (mm < 950) {
      return "#d97706";
    }
    if (mm < 1800) {
      return "#059669";
    }
    return "#0284c7";
  }

  function ensureTofCells(dim) {
    const targetCount = dim * dim;
    if (els.tofHeatmapGrid.children.length === targetCount) {
      return;
    }
    els.tofHeatmapGrid.className = `tof-grid grid-${dim}`;
    els.tofHeatmapGrid.replaceChildren();
    for (let i = 0; i < targetCount; i += 1) {
      const cell = document.createElement("div");
      cell.className = "tof-cell";
      cell.setAttribute("role", "gridcell");
      els.tofHeatmapGrid.appendChild(cell);
    }
  }

  function syncRuntimeInputsVisibility() {
    const mode = els.runtimeModeSelect.value;
    if (els.liveHostInput) {
      els.liveHostInput.classList.toggle("hidden", mode !== "live");
    }
    if (els.serialPortSelect) {
      els.serialPortSelect.classList.toggle("hidden", mode !== "serial");
    }
  }

  async function refreshSerialPorts() {
    if (!els.serialPortSelect) return;
    try {
      const apiBase = window.FLEET_CONFIG ? window.FLEET_CONFIG.get2wdHttpBase() : "";
      const resp = await fetch(`${apiBase}/api/serial_ports`);
      if (!resp.ok) return;
      const data = await resp.json();
      const current = els.serialPortSelect.value;
      els.serialPortSelect.replaceChildren();
      const autoOpt = document.createElement("option");
      autoOpt.value = "auto";
      autoOpt.textContent = data.preferred ? `AUTO (${data.preferred})` : "AUTO (COM)";
      els.serialPortSelect.appendChild(autoOpt);
      for (const p of data.ports || []) {
        const opt = document.createElement("option");
        opt.value = p.device;
        opt.textContent = `${p.device} — ${p.description.slice(0, 24)}`;
        els.serialPortSelect.appendChild(opt);
      }
      if (current && Array.from(els.serialPortSelect.options).some((o) => o.value === current)) {
        els.serialPortSelect.value = current;
      }
    } catch {
      // ignore polling error
    }
  }

  function renderTelemetryHud(t) {
    els.connBadge.textContent = t.connected ? "ROVER LINKED" : "ROVER WAITING";
    els.connBadge.className = t.connected ? "pill pill-ok" : "pill pill-warn";
    els.connBadge.title = t.connected
      ? `Receiving live telemetry (${t.rover_ip || t.serial_port || "USB"})`
      : "Rover keeps Wi-Fi OFF while S3 ESP-NOW is connected. Turn S3 off for Wi-Fi UDP or plug 2WD USB.";
    const rtLabel = t.runtime_mode === "serial_live" && t.serial_port ? `SERIAL (${t.serial_port})` : t.runtime_mode.toUpperCase();
    els.runtimeBadge.textContent = `MODE: ${rtLabel}`;
    const rtCompact = document.getElementById("runtimeBadgeCompact");
    if (rtCompact) {
      rtCompact.textContent = t.runtime_mode === "serial_live" ? (t.serial_port || "COM") : (t.runtime_mode === "sim" || t.runtime_mode === "standalone_sim" ? "SIM" : "UDP");
    }
    if (Date.now() > state.runtimeDirtyUntil && document.activeElement !== els.liveHostInput && document.activeElement !== els.serialPortSelect) {
      const isSim = t.runtime_mode === "sim" || t.runtime_mode === "standalone_sim";
      const isSerial = t.runtime_mode === "serial_live";
      els.runtimeModeSelect.value = isSim ? "sim" : (isSerial ? "serial" : "live");
      syncRuntimeInputsVisibility();
      if (!isSim && !isSerial && t.rover_ip && t.rover_ip !== "127.0.0.1") {
        els.liveHostInput.value = t.rover_ip;
        els.otaHostInput.value = t.rover_ip;
      }
      if (isSerial && t.serial_port && els.serialPortSelect) {
        if (!Array.from(els.serialPortSelect.options).some((o) => o.value === t.serial_port)) {
          const opt = document.createElement("option");
          opt.value = t.serial_port;
          opt.textContent = t.serial_port;
          els.serialPortSelect.appendChild(opt);
        }
        els.serialPortSelect.value = t.serial_port;
      }
    }
    els.wifiBadge.textContent = `CH ${t.wifi_channel}`;
    els.espnowBadge.textContent = t.espnow_ready ? "ESP-NOW READY" : "ESP-NOW IDLE";
    els.espnowBadge.className = t.espnow_ready ? "pill pill-ok" : "pill pill-neutral";

    const volts = (t.battery_mv / 1000).toFixed(2);
    els.batteryBadge.textContent = `${volts} V`;
    els.batteryBadge.className = t.battery_mv < 6800 ? "pill pill-offline" : "pill pill-ok";

    els.poseHud.textContent = `X: ${t.pose.x.toFixed(2)}m | Y: ${t.pose.y.toFixed(2)}m | Yaw: ${t.pose.yaw_deg.toFixed(1)}°`;
    els.cmdVelReadout.textContent = `V: ${t.velocity.linear_mps.toFixed(2)} m/s | W: ${t.velocity.angular_radps.toFixed(2)} rad/s`;
    els.seqReadout.textContent = `SEQ #${t.seq}`;

    const isEstop = t.status.estop_active || t.mode === MODE_ESTOP;
    els.estopBtn.classList.toggle("latched", isEstop);
    els.estopBtn.textContent = isEstop ? "E-STOP LATCHED" : "E-STOP [SPACE]";
    els.clearEstopBtn.classList.toggle("hidden", !isEstop);

    for (const btn of els.modeBtns) {
      const m = Number(btn.dataset.mode);
      btn.classList.toggle("active", !isEstop && t.mode === m);
    }

    els.scan360Btn.textContent = t.status.spin_360_active ? "Scanning 360°..." : "360° Room Scan";

    if (t.nav_goal) {
      els.navGoalBadge.className = "pill pill-ok";
      els.navGoalBadge.textContent = `GOAL: (${t.nav_goal.x.toFixed(2)}, ${t.nav_goal.y.toFixed(2)})`;
    } else {
      els.navGoalBadge.className = "pill pill-hidden";
    }
    if (els.recoveryStateBadge) {
      const rec = t.recovery_state || "IDLE";
      if (rec && rec !== "IDLE" && rec !== "NAVIGATING") {
        els.recoveryStateBadge.className = "pill pill-warn";
        els.recoveryStateBadge.textContent = `REC: ${rec}`;
      } else {
        els.recoveryStateBadge.className = "pill pill-hidden";
      }
    }

    const dim = t.tof_grid_dim || 8;
    els.tofResBadge.textContent = `${dim}x${dim} mm`;
    ensureTofCells(dim);
    const cells = els.tofHeatmapGrid.children;
    for (let i = 0; i < cells.length && i < t.tof_mm.length; i += 1) {
      const mm = t.tof_mm[i];
      const isInf = mm >= 3995;
      cells[i].style.backgroundColor = tofColorCss(mm);
      cells[i].classList.toggle("tof-inf", isInf);
      cells[i].textContent = isInf ? "INF" : String(mm);
    }

    els.clearLeftVal.textContent = `${t.clearance_mm.left} mm`;
    els.clearCenterVal.textContent = `${t.clearance_mm.center} mm`;
    els.clearRightVal.textContent = `${t.clearance_mm.right} mm`;

    const aux = t.aux_sensors || {};
    const mask = aux.sensor_mask || 0;
    const hasFrontUs = (mask & 0x04) !== 0;
    const frontUsMm = aux.front_us_mm != null ? aux.front_us_mm : (aux.side_left_mm || 4000);
    const hasRear = (mask & 0x03) !== 0;
    const estopMm = (t.tuning && t.tuning.emergency_stop_mm) || 250;
    if (els.clearFrontUsVal) {
      els.clearFrontUsVal.textContent = hasFrontUs
        ? (frontUsMm >= 2000 ? "CLEAR" : `${frontUsMm} mm`)
        : "OPT";
      if (els.clearFrontUsCard) {
        els.clearFrontUsCard.classList.remove("card-danger", "card-warn", "card-ok");
        if (hasFrontUs && frontUsMm < estopMm) {
          els.clearFrontUsCard.classList.add("card-danger");
        } else if (hasFrontUs && frontUsMm < 550) {
          els.clearFrontUsCard.classList.add("card-warn");
        } else if (hasFrontUs) {
          els.clearFrontUsCard.classList.add("card-ok");
        }
      }
    }
    if (els.clearRearVal) {
      const isCliff = (mask & 0x10) && (aux.cliff_mask & 1);
      els.clearRearVal.textContent = isCliff
        ? "CLIFF!"
        : (hasRear ? (aux.rear_mm >= 2000 ? "CLEAR" : `${aux.rear_mm} mm`) : "OPT");
      if (els.clearRearCard) {
        els.clearRearCard.classList.remove("card-danger", "card-warn", "card-ok");
        if (isCliff || (hasRear && aux.rear_mm < estopMm)) {
          els.clearRearCard.classList.add("card-danger");
        } else if (hasRear && aux.rear_mm < 550) {
          els.clearRearCard.classList.add("card-warn");
        } else if (hasRear) {
          els.clearRearCard.classList.add("card-ok");
        }
      }
    }

    els.telWifiCh.textContent = `Ch ${t.wifi_channel}`;
    els.telEspnow.textContent = t.espnow_ready ? "READY" : "STANDBY";
    els.telEncoders.textContent = `${t.encoders.left_ticks} / ${t.encoders.right_ticks}`;
    els.telPwm.textContent = `${t.pwm.left_permille} / ${t.pwm.right_permille} ‰`;
    els.telImuRpy.textContent = `${t.imu_rpy_deg.roll.toFixed(1)}° / ${t.imu_rpy_deg.pitch.toFixed(1)}° / ${t.imu_rpy_deg.yaw.toFixed(1)}°`;
    els.telI2cAddrs.textContent = `${t.imu_addr} / ${t.mag_addr}`;
    if (els.telRearSensor) {
      const tags = [];
      if (hasFrontUs) tags.push(`F-US ${frontUsMm >= 2000 ? "CLR" : `${frontUsMm}mm`}`);
      if (mask & 0x01) tags.push(`R-US ${aux.rear_mm >= 2000 ? "CLR" : `${aux.rear_mm}mm`}`);
      else if (mask & 0x02) tags.push(`R-AUX ${aux.rear_mm}mm`);
      if (mask & 0x08) tags.push(`R ${aux.side_right_mm}mm`);
      if (mask & 0x10) tags.push((aux.cliff_mask & 1) ? "CLIFF!" : "IR OK");
      els.telRearSensor.textContent = tags.length ? tags.join(" | ") : "Optional (None)";
    }
    els.telBattery.textContent = `${volts} V (${t.battery_mv} mV)`;

    if (Date.now() > state.tuningDirtyUntil && t.tuning) {
      const pwmPct = Number(t.tuning.max_pwm_pct);
      els.maxPwmSlider.value = String(pwmPct);
      els.maxPwmOut.textContent = `${pwmPct}%`;
      if (els.driveSpeedSlider) els.driveSpeedSlider.value = String(pwmPct);
      if (els.driveSpeedOut) els.driveSpeedOut.textContent = `${pwmPct}%`;
      if (els.pwmWarnBadge) {
        els.pwmWarnBadge.classList.toggle("pill-hidden", pwmPct <= 85);
      }
      els.leftTrimSlider.value = String(t.tuning.left_trim_pct);
      els.leftTrimOut.textContent = `${t.tuning.left_trim_pct}%`;
      els.rightTrimSlider.value = String(t.tuning.right_trim_pct);
      els.rightTrimOut.textContent = `${t.tuning.right_trim_pct}%`;
      els.scurveKpSlider.value = String(t.tuning.scurve_kp);
      els.scurveKpOut.textContent = Number(t.tuning.scurve_kp).toFixed(2);
      if (els.estopDistSlider && els.estopDistOut) {
        els.estopDistSlider.value = String(t.tuning.emergency_stop_mm || 250);
        els.estopDistOut.textContent = `${t.tuning.emergency_stop_mm || 250} mm`;
      }
      els.tofPitchSlider.value = String(t.tuning.tof_pitch_deg);
      els.tofPitchOut.textContent = `${Number(t.tuning.tof_pitch_deg).toFixed(1)}°`;
      if (els.wheelTrackInput && document.activeElement !== els.wheelTrackInput) {
        els.wheelTrackInput.value = Number(t.tuning.wheel_separation_m || 0.136).toFixed(3);
      }
      if (els.encSlotsInput && document.activeElement !== els.encSlotsInput) {
        els.encSlotsInput.value = String(t.tuning.encoder_slots || 20);
      }
      if (els.invertLeftToggle) els.invertLeftToggle.checked = Boolean(t.tuning.invert_left);
      if (els.invertRightToggle) els.invertRightToggle.checked = Boolean(t.tuning.invert_right);
      els.magFusionToggle.checked = Boolean(t.tuning.use_magnetometer);
      if (els.i2c1MhzToggle) els.i2c1MhzToggle.checked = Boolean(t.tuning.i2c_1mhz);
      if (els.singleEncToggle) els.singleEncToggle.checked = Boolean(t.tuning.single_encoder);
      syncRangeFallbackProgress();
    }
    if (typeof window.onRover2wdTelemetry === "function") {
      window.onRover2wdTelemetry(t);
    }
  }

  function rebuildOffscreenOccupancy(mapMsg) {
    const w = mapMsg.width;
    const h = mapMsg.height;
    offscreenGridCanvas.width = w;
    offscreenGridCanvas.height = h;
    const img = offscreenGridCtx.createImageData(w, h);
    const buf = img.data;
    const cells = mapMsg.data;

    for (let gy = 0; gy < h; gy += 1) {
      const canvasRow = h - 1 - gy;
      for (let gx = 0; gx < w; gx += 1) {
        const val = cells[gy * w + gx];
        const idx = (canvasRow * w + gx) * 4;
        if (val < 0) {
          buf[idx] = 11;
          buf[idx + 1] = 18;
          buf[idx + 2] = 32;
          buf[idx + 3] = 255;
        } else if (val >= 65) {
          buf[idx] = 255;
          buf[idx + 1] = 122;
          buf[idx + 2] = 26;
          buf[idx + 3] = 255;
        } else if (val <= 35) {
          buf[idx] = 30;
          buf[idx + 1] = 41;
          buf[idx + 2] = 59;
          buf[idx + 3] = 255;
        } else {
          buf[idx] = 51;
          buf[idx + 1] = 65;
          buf[idx + 2] = 85;
          buf[idx + 3] = 255;
        }
      }
    }
    offscreenGridCtx.putImageData(img, 0, 0);
  }

  function renderMapStats(m) {
    const srcNote =
      m.requested_source === "slam" && !m.slam_available
        ? "SLAM waiting -> Fallback active"
        : `Source: ${m.source}`;
    els.mapStatsText.textContent = `${srcNote} | Free: ${m.stats.free} | Obstacles: ${m.stats.occupied} | Click map to Nav`;
  }

  function worldToCanvas(wx, wy, cw, ch) {
    const px = cw * 0.5 + (wx - state.panOffsetXM) * state.viewScalePxPerM;
    const py = ch * 0.5 - (wy - state.panOffsetYM) * state.viewScalePxPerM;
    return [px, py];
  }

  function canvasToWorld(px, py, cw, ch) {
    const wx = (px - cw * 0.5) / state.viewScalePxPerM + state.panOffsetXM;
    const wy = (ch * 0.5 - py) / state.viewScalePxPerM + state.panOffsetYM;
    return [wx, wy];
  }

  function renderMapFrame() {
    if (state.followRover2d && state.telemetry && state.telemetry.pose) {
      state.panOffsetXM = Number(state.telemetry.pose.x || 0);
      state.panOffsetYM = Number(state.telemetry.pose.y || 0);
    }
    const canvas = els.mapCanvas;
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    const cw = Math.max(200, Math.floor(rect.width));
    const ch = Math.max(200, Math.floor(rect.height));
    if (canvas.width !== Math.floor(cw * dpr) || canvas.height !== Math.floor(ch * dpr)) {
      canvas.width = Math.floor(cw * dpr);
      canvas.height = Math.floor(ch * dpr);
    }

    const ctx = canvas.getContext("2d");
    ctx.save();
    ctx.scale(dpr, dpr);
    ctx.fillStyle = "#f8fafc";
    ctx.fillRect(0, 0, cw, ch);

    if (state.map && offscreenGridCanvas.width > 0) {
      const m = state.map;
      const worldMinX = m.origin.x;
      const worldMaxY = m.origin.y + m.height * m.resolution;
      const [tlX, tlY] = worldToCanvas(worldMinX, worldMaxY, cw, ch);
      const drawW = m.width * m.resolution * state.viewScalePxPerM;
      const drawH = m.height * m.resolution * state.viewScalePxPerM;
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(offscreenGridCanvas, tlX, tlY, drawW, drawH);
    }

    ctx.lineWidth = 1;
    for (let gx = -6; gx <= 6; gx += 0.5) {
      const [px] = worldToCanvas(gx, 0, cw, ch);
      if (px >= 0 && px <= cw) {
        ctx.strokeStyle = Number.isInteger(gx) ? "rgba(15, 23, 42, 0.14)" : "rgba(15, 23, 42, 0.06)";
        ctx.beginPath();
        ctx.moveTo(px, 0);
        ctx.lineTo(px, ch);
        ctx.stroke();
      }
    }
    for (let gy = -6; gy <= 6; gy += 0.5) {
      const [, py] = worldToCanvas(0, gy, cw, ch);
      if (py >= 0 && py <= ch) {
        ctx.strokeStyle = Number.isInteger(gy) ? "rgba(15, 23, 42, 0.14)" : "rgba(15, 23, 42, 0.06)";
        ctx.beginPath();
        ctx.moveTo(0, py);
        ctx.lineTo(cw, py);
        ctx.stroke();
      }
    }

    const [ox, oy] = worldToCanvas(0, 0, cw, ch);
    ctx.strokeStyle = "rgba(4, 120, 87, 0.72)";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(ox - 10, oy);
    ctx.lineTo(ox + 10, oy);
    ctx.moveTo(ox, oy - 10);
    ctx.lineTo(ox, oy + 10);
    ctx.stroke();

    if (Array.isArray(state.walls3d) && state.walls3d.length > 0) {
      ctx.save();
      ctx.lineCap = "round";
      ctx.strokeStyle = "#0284c7";
      ctx.lineWidth = 3.2;
      ctx.beginPath();
      for (let i = 0; i < state.walls3d.length; i += 1) {
        const w = state.walls3d[i];
        const [wx0, wy0] = worldToCanvas(Number(w.x0 || 0), Number(w.y0 || 0), cw, ch);
        const [wx1, wy1] = worldToCanvas(Number(w.x1 || 0), Number(w.y1 || 0), cw, ch);
        ctx.moveTo(wx0, wy0);
        ctx.lineTo(wx1, wy1);
      }
      ctx.stroke();
      ctx.restore();
    }

    const t = state.telemetry;
    if (t) {
      if (t.breadcrumbs && t.breadcrumbs.length > 1) {
        ctx.strokeStyle = "rgba(5, 150, 105, 0.85)";
        ctx.lineWidth = 2.2;
        ctx.beginPath();
        for (let i = 0; i < t.breadcrumbs.length; i += 1) {
          const [bx, by] = worldToCanvas(t.breadcrumbs[i][0], t.breadcrumbs[i][1], cw, ch);
          if (i === 0) {
            ctx.moveTo(bx, by);
          } else {
            ctx.lineTo(bx, by);
          }
        }
        ctx.stroke();
      }

      const [rx, ry] = worldToCanvas(t.pose.x, t.pose.y, cw, ch);

      if (t.nav_goal) {
        const [gx, gy] = worldToCanvas(t.nav_goal.x, t.nav_goal.y, cw, ch);
        ctx.save();
        ctx.setLineDash([6, 5]);
        ctx.strokeStyle = "#d97706";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(rx, ry);
        ctx.lineTo(gx, gy);
        ctx.stroke();
        ctx.restore();

        ctx.strokeStyle = "#d97706";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(gx, gy, 8, 0, Math.PI * 2);
        ctx.stroke();
      }

      ctx.save();
      ctx.translate(rx, ry);
      ctx.rotate(-t.pose.yaw);

      const fovHalfRad = (22.5 * Math.PI) / 180;
      const tofYawOffRad = ((Number(t.tof_yaw_deg || 0)) * Math.PI) / 180;
      const tofOx = 4 * Math.cos(tofYawOffRad);
      const coneLenPx = Math.min(1.2, (t.clearance_mm.center || 1000) / 1000) * state.viewScalePxPerM;
      ctx.fillStyle = "rgba(2, 132, 199, 0.16)";
      ctx.beginPath();
      ctx.moveTo(tofOx, 0);
      ctx.arc(tofOx, 0, Math.max(18, coneLenPx), tofYawOffRad - fovHalfRad, tofYawOffRad + fovHalfRad);
      ctx.closePath();
      ctx.fill();

      const aux = t.aux_sensors || {};
      const auxMask = aux.sensor_mask || 0;
      const estopM = ((t.tuning && t.tuning.emergency_stop_mm) || 250) / 1000;
      if (auxMask & 0x04) {
        const fUsMm = aux.front_us_mm != null ? aux.front_us_mm : (aux.side_left_mm || 4000);
        const fDistM = Math.min(1.6, Math.max(0.08, (fUsMm >= 2000 ? 1500 : fUsMm) / 1000));
        const fLenPx = fDistM * state.viewScalePxPerM;
        const fBlocked = fUsMm < estopM * 1000;
        ctx.fillStyle = fBlocked
          ? "rgba(220, 38, 38, 0.25)"
          : (fUsMm < 550 ? "rgba(217, 119, 6, 0.18)" : "rgba(5, 150, 105, 0.12)");
        ctx.beginPath();
        ctx.moveTo(4, 0);
        ctx.arc(4, 0, Math.max(14, fLenPx), -0.24, 0.24);
        ctx.closePath();
        ctx.fill();
        if (fUsMm < 2000) {
          ctx.strokeStyle = fBlocked ? "#dc2626" : "#d97706";
          ctx.lineWidth = 2.0;
          ctx.beginPath();
          ctx.arc(4, 0, Math.max(14, fLenPx), -0.24, 0.24);
          ctx.stroke();
        }
      }
      if (auxMask & 0x03) {
        const rearDistM = Math.min(1.6, Math.max(0.08, (aux.rear_mm >= 2000 ? 1500 : aux.rear_mm) / 1000));
        const rLenPx = rearDistM * state.viewScalePxPerM;
        const blocked = (auxMask & 0x20) || (aux.rear_mm < estopM * 1000);
        ctx.fillStyle = blocked
          ? "rgba(220, 38, 38, 0.28)"
          : (aux.rear_mm < 550 ? "rgba(217, 119, 6, 0.20)" : "rgba(5, 150, 105, 0.14)");
        ctx.beginPath();
        ctx.moveTo(-4, 0);
        ctx.arc(-4, 0, Math.max(14, rLenPx), Math.PI - 0.24, Math.PI + 0.24);
        ctx.closePath();
        ctx.fill();
        if (aux.rear_mm < 2000) {
          ctx.strokeStyle = blocked ? "#dc2626" : "#d97706";
          ctx.lineWidth = 2.2;
          ctx.beginPath();
          ctx.arc(-4, 0, Math.max(14, rLenPx), Math.PI - 0.24, Math.PI + 0.24);
          ctx.stroke();
        }
      }

      const bodyLen = Math.max(16, 0.13 * state.viewScalePxPerM);
      const bodyWid = Math.max(14, 0.16 * state.viewScalePxPerM);
      ctx.fillStyle = t.status.estop_active ? "#dc2626" : "#0f172a";
      ctx.strokeStyle = t.status.estop_active ? "#991b1b" : "#0284c7";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.roundRect(-bodyLen * 0.5, -bodyWid * 0.5, bodyLen, bodyWid, 4);
      ctx.fill();
      ctx.stroke();

      const arrowLen = Math.max(22, bodyLen * 1.15);
      ctx.strokeStyle = "#10b981";
      ctx.fillStyle = "#10b981";
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(-2, 0);
      ctx.lineTo(arrowLen, 0);
      ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(arrowLen + 7, 0);
      ctx.lineTo(arrowLen - 4, -6);
      ctx.lineTo(arrowLen - 4, 6);
      ctx.closePath();
      ctx.fill();

      ctx.restore();
    }

    ctx.restore();
    requestAnimationFrame(renderMapFrame);
  }

  function computeDriveVector() {
    if (state.joyActive) {
      return { throttle: state.joyNormY, steer: -state.joyNormX };
    }
    let thr = 0;
    let str = 0;
    if (state.keysDown.has("KeyW") || state.keysDown.has("ArrowUp")) thr += 1;
    if (state.keysDown.has("KeyS") || state.keysDown.has("ArrowDown")) thr -= 1;
    if (state.keysDown.has("KeyA") || state.keysDown.has("ArrowLeft")) str += 1;
    if (state.keysDown.has("KeyD") || state.keysDown.has("ArrowRight")) str -= 1;
    return { throttle: thr, steer: str * 0.72 };
  }

  function transmitActiveDrive() {
    const vec = computeDriveVector();
    const activeMode = state.telemetry ? state.telemetry.mode : MODE_MANUAL;
    const isZero = Math.abs(vec.throttle) < 0.01 && Math.abs(vec.steer) < 0.01;
    const inAutoMode =
      activeMode === MODE_HIGH_SPEED_SCURVE ||
      activeMode === MODE_ROS2_NAV ||
      activeMode === MODE_AUTO_MAP ||
      activeMode === MODE_TABLE ||
      activeMode === MODE_ANIMAL;
    if (isZero && inAutoMode) {
      return;
    }
    if (activeMode === MODE_SEMI_AUTO_ASSIST) {
      sendWs({
        cmd: "semi_auto_drive",
        throttle_permille: Math.round(vec.throttle * 1000),
        steer_permille: Math.round(vec.steer * 1000),
      });
    } else {
      sendWs({
        cmd: "manual_drive",
        throttle_permille: Math.round(vec.throttle * 1000),
        steer_permille: Math.round(vec.steer * 1000),
      });
    }
  }

  function refreshDriveLoop() {
    const anyActive = state.joyActive || state.keysDown.size > 0;
    els.keyW.classList.toggle("pressed", state.keysDown.has("KeyW") || state.keysDown.has("ArrowUp"));
    els.keyS.classList.toggle("pressed", state.keysDown.has("KeyS") || state.keysDown.has("ArrowDown"));
    els.keyA.classList.toggle("pressed", state.keysDown.has("KeyA") || state.keysDown.has("ArrowLeft"));
    els.keyD.classList.toggle("pressed", state.keysDown.has("KeyD") || state.keysDown.has("ArrowRight"));

    if (anyActive && !state.driveInterval) {
      transmitActiveDrive();
      state.driveInterval = setInterval(transmitActiveDrive, 60);
    } else if (!anyActive && state.driveInterval) {
      clearInterval(state.driveInterval);
      state.driveInterval = null;
      transmitActiveDrive();
    }
  }

  function setupKeyboardSafetyAndDrive() {
    const driveCodes = new Set(["KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"]);

    window.addEventListener(
      "keydown",
      (e) => {
        const tag = document.activeElement ? document.activeElement.tagName : "";
        const inTextEntry =
          tag === "TEXTAREA" ||
          (tag === "INPUT" && document.activeElement.type === "text");

        if (e.code === "Space" && !inTextEntry) {
          e.preventDefault();
          sendWs({ cmd: "estop" });
          return;
        }
        if (window.FLEET_CONFIG && !window.FLEET_CONFIG.shouldControl2wdKeys()) {
          return;
        }
        if (!inTextEntry && driveCodes.has(e.code)) {
          e.preventDefault();
          state.keysDown.add(e.code);
          refreshDriveLoop();
        }
      },
      { capture: true }
    );

    window.addEventListener("keyup", (e) => {
      if (state.keysDown.delete(e.code)) {
        refreshDriveLoop();
      }
    });

    window.addEventListener("blur", () => {
      if (state.keysDown.size > 0) {
        state.keysDown.clear();
        refreshDriveLoop();
      }
    });
  }

  function setupVirtualJoystick() {
    const pad = els.joystickPad;
    const knob = els.joystickKnob;
    const maxRadius = 46;

    function updateFromPointer(e) {
      const rect = pad.getBoundingClientRect();
      const cx = rect.left + rect.width * 0.5;
      const cy = rect.top + rect.height * 0.5;
      let dx = e.clientX - cx;
      let dy = e.clientY - cy;
      const dist = Math.hypot(dx, dy);
      if (dist > maxRadius) {
        dx = (dx / dist) * maxRadius;
        dy = (dy / dist) * maxRadius;
      }
      knob.style.transform = `translate(${dx}px, ${dy}px)`;
      state.joyNormX = dx / maxRadius;
      state.joyNormY = -dy / maxRadius;
    }

    pad.addEventListener("pointerdown", (e) => {
      pad.setPointerCapture(e.pointerId);
      state.joyActive = true;
      updateFromPointer(e);
      refreshDriveLoop();
    });

    pad.addEventListener("pointermove", (e) => {
      if (!state.joyActive) return;
      updateFromPointer(e);
    });

    function releaseJoystick() {
      if (!state.joyActive) return;
      state.joyActive = false;
      state.joyNormX = 0;
      state.joyNormY = 0;
      knob.style.transform = "translate(0px, 0px)";
      refreshDriveLoop();
    }

    pad.addEventListener("pointerup", releaseJoystick);
    pad.addEventListener("pointercancel", releaseJoystick);
  }

  function syncRangeFallbackProgress() {
    if (CSS.supports("accent-color", "auto")) {
      return;
    }
    for (const el of document.querySelectorAll('input[type="range"]')) {
      const min = Number(el.min || 0);
      const max = Number(el.max || 100);
      const val = Number(el.value || 0);
      const pct = ((val - min) / Math.max(1e-6, max - min)) * 100;
      el.style.setProperty("--progress", `${pct.toFixed(1)}%`);
    }
  }

  function publishTuningUpdate(explicitPwm) {
    state.tuningDirtyUntil = Date.now() + 1800;
    const pwmPct = explicitPwm !== undefined ? Number(explicitPwm) : Number(els.maxPwmSlider.value);
    els.maxPwmSlider.value = String(pwmPct);
    if (els.driveSpeedSlider) els.driveSpeedSlider.value = String(pwmPct);
    const estopMm = els.estopDistSlider ? Number(els.estopDistSlider.value) : 250;
    const wheelSep = els.wheelTrackInput ? Number(els.wheelTrackInput.value) : 0.136;
    const encSlots = els.encSlotsInput ? Number(els.encSlotsInput.value) : 20;
    const payload = {
      cmd: "tuning",
      max_pwm_pct: pwmPct,
      left_trim_pct: Number(els.leftTrimSlider.value),
      right_trim_pct: Number(els.rightTrimSlider.value),
      scurve_kp: Number(els.scurveKpSlider.value),
      emergency_stop_mm: Math.max(80, Math.min(1500, Math.round(estopMm || 250))),
      tof_pitch_deg: Number(els.tofPitchSlider.value),
      wheel_separation_m: Math.max(0.05, Math.min(0.50, wheelSep || 0.136)),
      encoder_slots: Math.max(1, Math.min(400, Math.round(encSlots || 20))),
      invert_left: els.invertLeftToggle ? Boolean(els.invertLeftToggle.checked) : true,
      invert_right: els.invertRightToggle ? Boolean(els.invertRightToggle.checked) : false,
      use_magnetometer: Boolean(els.magFusionToggle.checked),
      i2c_1mhz: els.i2c1MhzToggle ? Boolean(els.i2c1MhzToggle.checked) : false,
      single_encoder: els.singleEncToggle ? Boolean(els.singleEncToggle.checked) : false,
    };
    els.maxPwmOut.textContent = `${payload.max_pwm_pct}%`;
    if (els.driveSpeedOut) els.driveSpeedOut.textContent = `${payload.max_pwm_pct}%`;
    if (els.pwmWarnBadge) {
      els.pwmWarnBadge.classList.toggle("pill-hidden", payload.max_pwm_pct <= 85);
    }
    els.leftTrimOut.textContent = `${payload.left_trim_pct}%`;
    els.rightTrimOut.textContent = `${payload.right_trim_pct}%`;
    els.scurveKpOut.textContent = payload.scurve_kp.toFixed(2);
    if (els.estopDistOut) els.estopDistOut.textContent = `${payload.emergency_stop_mm} mm`;
    els.tofPitchOut.textContent = `${payload.tof_pitch_deg.toFixed(1)}°`;
    syncRangeFallbackProgress();
    sendWs(payload);
  }

  function setupControlsAndBlurProtection() {
    for (const btn of els.modeBtns) {
      btn.addEventListener("click", () => {
        sendWs({ cmd: "set_mode", mode: Number(btn.dataset.mode) });
        btn.blur();
      });
    }

    els.estopBtn.addEventListener("click", () => {
      sendWs({ cmd: "estop" });
      els.estopBtn.blur();
    });

    els.clearEstopBtn.addEventListener("click", () => {
      sendWs({ cmd: "clear_estop", mode: MODE_MANUAL });
      els.clearEstopBtn.blur();
    });

    els.scan360Btn.addEventListener("click", () => {
      sendWs({ cmd: "scan_360" });
      els.scan360Btn.blur();
    });

    els.returnHomeBtn.addEventListener("click", () => {
      sendWs({ cmd: "return_home" });
      els.returnHomeBtn.blur();
    });

    els.zeroOdomBtn.addEventListener("click", () => {
      state.walls3d = [];
      sendWs({ cmd: "zero_odom" });
      els.zeroOdomBtn.blur();
    });

    if (els.clearMapBtn) {
      els.clearMapBtn.addEventListener("click", () => {
        state.walls3d = [];
        sendWs({ cmd: "clear_map" });
        els.clearMapBtn.blur();
      });
    }

    function syncZoomBadge() {
      if (els.zoomLevelBadge) {
        els.zoomLevelBadge.textContent = `${(state.viewScalePxPerM / 68).toFixed(1)}×`;
      }
      if (els.follow2dBtn) {
        els.follow2dBtn.classList.toggle("active", state.followRover2d);
      }
    }
    syncZoomBadge();

    if (els.follow2dBtn) {
      els.follow2dBtn.addEventListener("click", () => {
        state.followRover2d = !state.followRover2d;
        syncZoomBadge();
        els.follow2dBtn.blur();
      });
    }

    els.recenterMapBtn.addEventListener("click", () => {
      state.followRover2d = true;
      state.panOffsetXM = (state.telemetry && state.telemetry.pose) ? Number(state.telemetry.pose.x || 0) : 0.0;
      state.panOffsetYM = (state.telemetry && state.telemetry.pose) ? Number(state.telemetry.pose.y || 0) : 0.0;
      state.viewScalePxPerM = 68;
      syncZoomBadge();
      els.recenterMapBtn.blur();
    });

    if (els.zoomInMapBtn) {
      els.zoomInMapBtn.addEventListener("click", () => {
        state.viewScalePxPerM = Math.max(28, Math.min(220, state.viewScalePxPerM * 1.25));
        syncZoomBadge();
        els.zoomInMapBtn.blur();
      });
    }

    if (els.zoomOutMapBtn) {
      els.zoomOutMapBtn.addEventListener("click", () => {
        state.viewScalePxPerM = Math.max(28, Math.min(220, state.viewScalePxPerM * 0.80));
        syncZoomBadge();
        els.zoomOutMapBtn.blur();
      });
    }

    els.drawerToggleBtn.addEventListener("click", () => {
      const collapsed = els.workspaceGrid.classList.toggle("drawer-collapsed");
      els.drawerToggleBtn.setAttribute("aria-expanded", String(!collapsed));
      els.drawerToggleBtn.blur();
      requestAnimationFrame(() => {
        window.dispatchEvent(new Event("resize"));
        if (typeof window.resizeRover2wd3d === "function") window.resizeRover2wd3d();
      });
    });

    els.mapSourceSelect.addEventListener("change", () => {
      sendWs({ cmd: "map_source", source: els.mapSourceSelect.value });
      els.mapSourceSelect.blur();
    });

    function submitRuntimeSwitch() {
      const det = document.querySelector(".runtime-details");
      if (det) det.removeAttribute("open");
      state.runtimeDirtyUntil = Date.now() + 1200;
      const modeVal = els.runtimeModeSelect.value;
      const isSim = modeVal === "sim";
      const isSerial = modeVal === "serial";
      const host = (els.liveHostInput.value || "rover2wd.local").trim();
      const comPort = els.serialPortSelect ? (els.serialPortSelect.value || "auto") : "auto";
      syncRuntimeInputsVisibility();
      if (isSerial) {
        sendWs({ cmd: "switch_runtime", mode: "serial_live", serial_port: comPort });
      } else {
        if (!isSim && host) {
          els.otaHostInput.value = host;
        }
        sendWs({ cmd: "switch_runtime", sim: isSim, rover_ip: host || "rover2wd.local" });
      }
      els.runtimeModeSelect.blur();
      els.liveHostInput.blur();
      if (els.serialPortSelect) els.serialPortSelect.blur();
      els.applyRuntimeBtn.blur();
    }

    els.runtimeModeSelect.addEventListener("change", () => {
      syncRuntimeInputsVisibility();
      if (els.runtimeModeSelect.value === "serial") {
        refreshSerialPorts();
      }
      submitRuntimeSwitch();
    });
    els.applyRuntimeBtn.addEventListener("click", submitRuntimeSwitch);
    els.liveHostInput.addEventListener("keydown", (e) => {
      if (e.key === "Enter") {
        e.preventDefault();
        submitRuntimeSwitch();
      }
    });

    if (els.pwmPreset85Btn) {
      els.pwmPreset85Btn.addEventListener("click", () => {
        publishTuningUpdate(85);
        els.pwmPreset85Btn.blur();
      });
    }
    if (els.pwmPreset95Btn) {
      els.pwmPreset95Btn.addEventListener("click", () => {
        publishTuningUpdate(95);
        els.pwmPreset95Btn.blur();
      });
    }
    if (els.driveSpeedSlider) {
      els.driveSpeedSlider.addEventListener("input", () => {
        publishTuningUpdate(els.driveSpeedSlider.value);
      });
      els.driveSpeedSlider.addEventListener("change", () => {
        publishTuningUpdate(els.driveSpeedSlider.value);
        els.driveSpeedSlider.blur();
      });
    }
    for (const spBtn of els.speedPresetBtns || []) {
      spBtn.addEventListener("click", () => {
        publishTuningUpdate(spBtn.dataset.speedPct);
        spBtn.blur();
      });
    }

    const tuningInputs = [
      els.maxPwmSlider,
      els.leftTrimSlider,
      els.rightTrimSlider,
      els.scurveKpSlider,
      els.estopDistSlider,
      els.tofPitchSlider,
      els.wheelTrackInput,
      els.encSlotsInput,
      els.invertLeftToggle,
      els.invertRightToggle,
      els.magFusionToggle,
      els.i2c1MhzToggle,
      els.singleEncToggle,
    ].filter(Boolean);
    for (const inputEl of tuningInputs) {
      inputEl.addEventListener("input", () => {
        publishTuningUpdate();
      });
      inputEl.addEventListener("change", () => {
        publishTuningUpdate();
        inputEl.blur();
      });
    }

    for (const ctrl of document.querySelectorAll('input[type="range"], select')) {
      ctrl.addEventListener("change", () => ctrl.blur());
    }

    let panPointerId = null;
    let panStartClientX = 0;
    let panStartClientY = 0;
    let panStartWorldX = 0;
    let panStartWorldY = 0;
    let panMoved = false;

    els.mapCanvas.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      panPointerId = e.pointerId;
      panStartClientX = e.clientX;
      panStartClientY = e.clientY;
      panStartWorldX = state.panOffsetXM;
      panStartWorldY = state.panOffsetYM;
      panMoved = false;
      try {
        els.mapCanvas.setPointerCapture(e.pointerId);
      } catch (_) {}
    });

    els.mapCanvas.addEventListener("pointermove", (e) => {
      if (panPointerId !== e.pointerId) return;
      const dx = e.clientX - panStartClientX;
      const dy = e.clientY - panStartClientY;
      if (!panMoved && Math.hypot(dx, dy) > 5) {
        panMoved = true;
        state.followRover2d = false;
        syncZoomBadge();
      }
      if (panMoved) {
        state.panOffsetXM = panStartWorldX - dx / state.viewScalePxPerM;
        state.panOffsetYM = panStartWorldY + dy / state.viewScalePxPerM;
      }
    });

    function finishPan(e) {
      if (panPointerId !== e.pointerId) return;
      if (panMoved) {
        state.suppressNextMapClickUntil = Date.now() + 200;
      }
      panPointerId = null;
      panMoved = false;
      try {
        els.mapCanvas.releasePointerCapture(e.pointerId);
      } catch (_) {}
    }
    els.mapCanvas.addEventListener("pointerup", finishPan);
    els.mapCanvas.addEventListener("pointercancel", finishPan);

    els.mapCanvas.addEventListener("click", (e) => {
      if (Date.now() < state.suppressNextMapClickUntil) return;
      const rect = els.mapCanvas.getBoundingClientRect();
      const [wx, wy] = canvasToWorld(e.clientX - rect.left, e.clientY - rect.top, rect.width, rect.height);
      sendWs({ cmd: "nav_goal", x: Number(wx.toFixed(3)), y: Number(wy.toFixed(3)) });
    });

    els.mapCanvas.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        const factor = e.deltaY < 0 ? 1.12 : 0.89;
        state.viewScalePxPerM = Math.max(28, Math.min(220, state.viewScalePxPerM * factor));
        syncZoomBadge();
      },
      { passive: false }
    );
  }

  function setupOtaUpload() {
    els.otaForm.addEventListener("submit", (e) => {
      e.preventDefault();
      const file = els.otaFileInput.files && els.otaFileInput.files[0];
      if (!file) {
        els.otaStatusText.textContent = "Select a .bin firmware file first.";
        return;
      }

      const route = els.otaModeSelect.value;
      const targetHost = (els.otaHostInput.value || "rover2wd.local").trim();
      const apiBase = window.FLEET_CONFIG ? window.FLEET_CONFIG.get2wdHttpBase() : "";
      const url =
        route === "direct"
          ? `http://${targetHost}/update`
          : `${apiBase}/api/ota?target=${encodeURIComponent(targetHost)}`;

      const formData = new FormData();
      formData.append("update", file, file.name);

      const xhr = new XMLHttpRequest();
      xhr.open("POST", url, true);
      els.otaProgress.value = 0;
      els.otaStatusText.textContent = `Uploading ${file.name} (${(file.size / 1024).toFixed(1)} KB)...`;

      xhr.upload.addEventListener("progress", (ev) => {
        if (ev.lengthComputable) {
          els.otaProgress.value = Math.round((ev.loaded / ev.total) * 100);
        }
      });

      xhr.addEventListener("load", () => {
        if (xhr.status >= 200 && xhr.status < 300) {
          els.otaProgress.value = 100;
          els.otaStatusText.textContent = `OTA complete (${xhr.status}). Rover rebooting.`;
        } else {
          els.otaStatusText.textContent = `OTA error (${xhr.status}): ${xhr.responseText.slice(0, 120)}`;
        }
      });

      xhr.addEventListener("error", () => {
        els.otaStatusText.textContent = `Network error reaching ${url}`;
      });

      xhr.send(formData);
    });
  }

  ensureTofCells(8);
  syncRangeFallbackProgress();
  syncRuntimeInputsVisibility();
  refreshSerialPorts();
  setupKeyboardSafetyAndDrive();
  setupVirtualJoystick();
  setupControlsAndBlurProtection();
  setupOtaUpload();
  connectWebSocket();
  requestAnimationFrame(renderMapFrame);
})();
