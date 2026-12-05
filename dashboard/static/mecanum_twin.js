        // WebSocket Connection
        let ws = null;
        let activeMode = 1;
        let vx = 0, vy = 0, vz = 0;
        let pan = 1500, tilt = 1500;

        let crashProtOn = true;
        const modeNames = {
            1: "Holonomic", 2: "Pure Strafe", 3: "Pivot (Tank)",
            4: "Diagonal", 5: "Heading-Lock", 6: "Orbit", 7: "Semi-Auto (Tank)",
            9: "Full Auto (ROS2 VFH+)"
        };

        function toggleCrashProt() {
            crashProtOn = !crashProtOn;
            const btn = document.getElementById('btn-crash-prot');
            if (btn) {
                btn.innerText = crashProtOn ? "ON (ALL MODES)" : "OFF";
                btn.style.color = crashProtOn ? "#10b981" : "#ef4444";
                btn.style.borderColor = crashProtOn ? "#10b981" : "#ef4444";
                btn.style.background = crashProtOn ? "rgba(16, 185, 129, 0.2)" : "rgba(239, 68, 68, 0.15)";
            }
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({ type: "set_mode", mode: activeMode, crash_prot: crashProtOn }));
            }
        }

        function connectWS() {
            const wsUri = window.FLEET_CONFIG
                ? window.FLEET_CONFIG.getMecanumWsUrl()
                : (((window.location.protocol === "https:" ? "wss://" : "ws://") + window.location.host + "/ws/telemetry"));
            ws = new WebSocket(wsUri);

            ws.onopen = () => {
                document.getElementById('status-badge').className = "badge online";
                document.getElementById('status-badge').innerText = "ONLINE (20Hz)";
            };

            ws.onclose = () => {
                document.getElementById('status-badge').className = "badge offline";
                document.getElementById('status-badge').innerText = "RECONNECTING...";
                setTimeout(connectWS, 1000);
            };

            ws.onmessage = (event) => {
                try {
                    const data = JSON.parse(event.data);
                    updateTelemetryUI(data);
                } catch (e) {}
            };
        }

        function setMode(modeId) {
            activeMode = modeId;
            document.querySelectorAll('.btn-mode').forEach((btn) => {
                const m = parseInt(btn.getAttribute('data-mode') || btn.getAttribute('onclick')?.match(/\d+/)?.[0]);
                btn.classList.toggle('active', m === modeId);
            });
            document.getElementById('active-mode-label').innerText = modeNames[modeId] || ("Mode " + modeId);
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({ type: "set_mode", mode: modeId }));
            }
        }

        function updateGimbal() {
            pan = parseFloat(document.getElementById('pan-slider').value);
            tilt = parseFloat(document.getElementById('tilt-slider').value);
            document.getElementById('pan-val').innerText = pan + " us";
            document.getElementById('tilt-val').innerText = tilt + " us";
            renderGimbal2DCanvas();
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({ type: "pan_tilt", pan: pan, tilt: tilt }));
            }
        }

        function renderGimbal2DCanvas() {
            const canvas = document.getElementById('gimbal-2d-canvas');
            if (!canvas) return;
            const ctx = canvas.getContext('2d');
            const w = canvas.width;
            const h = canvas.height;
            ctx.clearRect(0, 0, w, h);

            // Crosshair lines
            ctx.strokeStyle = 'rgba(56, 189, 248, 0.2)';
            ctx.lineWidth = 1;
            ctx.beginPath();
            ctx.moveTo(w / 2, 0); ctx.lineTo(w / 2, h);
            ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2);
            ctx.arc(w / 2, h / 2, 25, 0, Math.PI * 2);
            ctx.stroke();

            // Pan 1000..2000 -> 0..w, Tilt 1000..2000 -> 0..h
            const nx = Math.max(0, Math.min(1, (pan - 1000) / 1000.0));
            const ny = Math.max(0, Math.min(1, (tilt - 1000) / 1000.0));
            const cx = Math.max(6, Math.min(w - 6, nx * w));
            const cy = Math.max(6, Math.min(h - 6, ny * h));

            ctx.strokeStyle = '#00e5ff';
            ctx.lineWidth = 1.5;
            ctx.beginPath();
            ctx.arc(cx, cy, 7, 0, Math.PI * 2);
            ctx.stroke();
            ctx.fillStyle = '#00e5ff';
            ctx.beginPath();
            ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
            ctx.fill();

            const ro = document.getElementById('gimbal-pos-readout');
            if (ro) ro.innerText = `${Math.round(pan)} us / ${Math.round(tilt)} us`;
        }

        function setGimbalPreset(p, t) {
            pan = p;
            tilt = t;
            const pSlider = document.getElementById('pan-slider');
            const tSlider = document.getElementById('tilt-slider');
            if (pSlider) pSlider.value = pan;
            if (tSlider) tSlider.value = tilt;
            const pVal = document.getElementById('pan-val');
            const tVal = document.getElementById('tilt-val');
            if (pVal) pVal.innerText = pan + " us";
            if (tVal) tVal.innerText = tilt + " us";
            renderGimbal2DCanvas();
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({ type: "pan_tilt", pan: pan, tilt: tilt }));
            }
        }

        function setupGimbal2DCanvas() {
            const canvas = document.getElementById('gimbal-2d-canvas');
            if (!canvas) return;
            let isDragging = false;
            const handlePtr = (clientX, clientY) => {
                const rect = canvas.getBoundingClientRect();
                const rx = Math.max(0, Math.min(1, (clientX - rect.left) / rect.width));
                const ry = Math.max(0, Math.min(1, (clientY - rect.top) / rect.height));
                setGimbalPreset(Math.round(1000 + rx * 1000), Math.round(1000 + ry * 1000));
            };
            canvas.addEventListener('mousedown', (e) => { isDragging = true; handlePtr(e.clientX, e.clientY); });
            window.addEventListener('mousemove', (e) => { if (isDragging) handlePtr(e.clientX, e.clientY); });
            window.addEventListener('mouseup', () => { isDragging = false; });
            canvas.addEventListener('touchstart', (e) => {
                e.preventDefault();
                if (e.touches.length > 0) { isDragging = true; handlePtr(e.touches[0].clientX, e.touches[0].clientY); }
            }, { passive: false });
            canvas.addEventListener('touchmove', (e) => {
                e.preventDefault();
                if (isDragging && e.touches.length > 0) { handlePtr(e.touches[0].clientX, e.touches[0].clientY); }
            }, { passive: false });
            window.addEventListener('touchend', () => { isDragging = false; });
            renderGimbal2DCanvas();
        }

        function sendControl() {
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({
                    type: "control",
                    vx: vx,
                    vy: vy,
                    vz: vz,
                    speed: Math.round(speedCeiling * 100),
                    pan: pan,
                    tilt: tilt,
                    mode: activeMode
                }));
            }
        }

        // Joystick Logic
        function setupJoystick(zoneId, knobId, onMove) {
            const zone = document.getElementById(zoneId);
            const knob = document.getElementById(knobId);
            const maxRadius = zone.offsetWidth / 2 - 25;
            let activeTouchId = null;

            function handleStart(e) {
                e.preventDefault();
                const touch = e.targetTouches ? e.targetTouches[0] : e;
                activeTouchId = touch.identifier ?? 'mouse';
                window.addEventListener(e.type === 'touchstart' ? 'touchmove' : 'mousemove', handleMove, { passive: false });
                window.addEventListener(e.type === 'touchstart' ? 'touchend' : 'mouseup', handleEnd);
            }

            function handleMove(e) {
                e.preventDefault();
                let touch = null;
                if (e.targetTouches) {
                    for (let t of e.targetTouches) {
                        if (t.identifier === activeTouchId) { touch = t; break; }
                    }
                } else {
                    touch = e;
                }
                if (!touch) return;

                const rect = zone.getBoundingClientRect();
                const centerX = rect.left + rect.width / 2;
                const centerY = rect.top + rect.height / 2;
                let dx = touch.clientX - centerX;
                let dy = touch.clientY - centerY;
                const dist = Math.hypot(dx, dy);

                if (dist > maxRadius) {
                    dx = (dx / dist) * maxRadius;
                    dy = (dy / dist) * maxRadius;
                }

                knob.style.transform = `translate(${dx}px, ${dy}px)`;
                onMove(dx / maxRadius, -dy / maxRadius);
            }

            function handleEnd(e) {
                knob.style.transform = `translate(0px, 0px)`;
                onMove(0, 0);
                window.removeEventListener('touchmove', handleMove);
                window.removeEventListener('mousemove', handleMove);
                window.removeEventListener('touchend', handleEnd);
                window.removeEventListener('mouseup', handleEnd);
            }

            zone.addEventListener('touchstart', handleStart, { passive: false });
            zone.addEventListener('mousedown', handleStart);
        }

        if (document.getElementById('joy-trans')) {
            setupJoystick('joy-trans', 'knob-trans', (normX, normY) => {
                vx = normY; // forward/backward
                vy = normX; // strafe left/right
                sendControl();
            });
        }

        if (document.getElementById('joy-rot')) {
            setupJoystick('joy-rot', 'knob-rot', (normX, normY) => {
                vz = -normX * 2.0; // rotation yaw rad/s
                sendControl();
            });
        }

        setupGimbal2DCanvas();

        // Charts & Rolling History Data
        const MAX_POINTS = 60;
        const histYaw = [];
        const histMag = [];
        const histFL = [];
        const histFR = [];
        const histRL = [];
        const histRR = [];
        const histTickRate = [];

        const compassCanvas = document.getElementById('compass-canvas');
        const compassCtx = compassCanvas.getContext('2d');

        const chartHeadingCanvas = document.getElementById('chart-heading');
        const chartHeadingCtx = chartHeadingCanvas.getContext('2d');

        const chartPwmCanvas = document.getElementById('chart-pwm');
        const chartPwmCtx = chartPwmCanvas.getContext('2d');

        const chartTickRateCanvas = document.getElementById('chart-tickrate');
        const chartTickRateCtx = chartTickRateCanvas.getContext('2d');

        function updateTelemetryUI(t) {
            if (t.remote_mode !== undefined) {
                const pill = document.getElementById('host-remote-mode-pill');
                if (pill) {
                    if (t.remote_mode === 'GIMBAL') {
                        pill.innerText = 'S3: GIMBAL MODE';
                        pill.style.background = 'rgba(0, 229, 255, 0.2)';
                        pill.style.color = '#00e5ff';
                        pill.style.borderColor = '#00e5ff';
                    } else {
                        pill.innerText = 'S3: DRIVE MODE';
                        pill.style.background = 'rgba(16, 185, 129, 0.2)';
                        pill.style.color = '#10b981';
                        pill.style.borderColor = '#10b981';
                    }
                }
            }
            if (t.pan !== undefined && t.tilt !== undefined) {
                pan = t.pan;
                tilt = t.tilt;
                const pSlider = document.getElementById('pan-slider');
                const tSlider = document.getElementById('tilt-slider');
                if (pSlider) pSlider.value = pan;
                if (tSlider) tSlider.value = tilt;
                const pVal = document.getElementById('pan-val');
                const tVal = document.getElementById('tilt-val');
                if (pVal) pVal.innerText = pan + " us";
                if (tVal) tVal.innerText = tilt + " us";
                renderGimbal2DCanvas();
            }

            const yawDeg = (t.yaw * 180 / Math.PI).toFixed(1);
            const magDeg = ((t.mag_heading || 0.0) * 180 / Math.PI).toFixed(1);
            const tickRate = (t.tick_rate || 0.0).toFixed(1);

            const elYaw = document.getElementById('val-yaw');
            if (elYaw) elYaw.innerText = `${yawDeg}° / ${magDeg}°`;
            const elTicks = document.getElementById('val-ticks');
            if (elTicks) elTicks.innerText = t.encoder_ticks || 0;
            const elTickRate = document.getElementById('val-tickrate');
            if (elTickRate) elTickRate.innerText = tickRate + " Hz";
            const elMotors = document.getElementById('val-motors');
            if (elMotors) elMotors.innerText = `${t.pwm_fl || 0}, ${t.pwm_fr || 0}, ${t.pwm_rl || 0}, ${t.pwm_rr || 0}`;
            const elChartHead = document.getElementById('chart-heading-val');
            if (elChartHead) elChartHead.innerText = `${yawDeg}° / ${magDeg}°`;
            const elChartTR = document.getElementById('chart-tickrate-val');
            if (elChartTR) elChartTR.innerText = `${tickRate} Hz`;

            // Push to rolling history
            histYaw.push(t.yaw * 180 / Math.PI);
            histMag.push((t.mag_heading || 0.0) * 180 / Math.PI);
            histFL.push(t.pwm_fl || 0);
            histFR.push(t.pwm_fr || 0);
            histRL.push(t.pwm_rl || 0);
            histRR.push(t.pwm_rr || 0);
            histTickRate.push(t.tick_rate || 0.0);

            if (histYaw.length > MAX_POINTS) {
                histYaw.shift(); histMag.shift();
                histFL.shift(); histFR.shift(); histRL.shift(); histRR.shift();
                histTickRate.shift();
            }

            // Redraw Visualizations
            drawCompass(t.yaw, t.mag_heading || 0.0);
            drawHeadingChart();
            drawPwmChart();
            drawTickRateChart();
        }

        let currentDoaDeg = 0.0, currentDoaConf = 0.0, currentRadarPres = false, currentRadarMm = 0, currentVoiceState = "IDLE_LISTEN";

        function drawCompass(yawRad, magRad) {
            const w = compassCanvas.width = compassCanvas.offsetWidth;
            const h = compassCanvas.height = compassCanvas.offsetHeight;
            compassCtx.clearRect(0, 0, w, h);

            const cx = w / 2;
            const cy = h / 2;
            const r = Math.min(cx, cy) - 12;

            // Outer dial
            compassCtx.beginPath();
            compassCtx.arc(cx, cy, r, 0, Math.PI * 2);
            compassCtx.strokeStyle = '#334155';
            compassCtx.lineWidth = 2;
            compassCtx.stroke();

            // Dial markers (N, S, E, W)
            compassCtx.fillStyle = '#94a3b8';
            compassCtx.font = '10px sans-serif';
            compassCtx.textAlign = 'center';
            compassCtx.textBaseline = 'middle';
            compassCtx.fillText('N', cx, cy - r + 8);
            compassCtx.fillText('S', cx, cy + r - 8);
            compassCtx.fillText('E', cx + r - 8, cy);
            compassCtx.fillText('W', cx - r + 8, cy);

            // 1. Draw Radar ±60° Forward Field of View Cone on Compass
            compassCtx.save();
            compassCtx.translate(cx, cy);
            compassCtx.rotate(yawRad);
            compassCtx.beginPath();
            compassCtx.moveTo(0, 0);
            compassCtx.arc(0, 0, r * 0.82, -Math.PI / 2 - Math.PI / 3, -Math.PI / 2 + Math.PI / 3);
            compassCtx.closePath();
            compassCtx.fillStyle = currentRadarPres ? 'rgba(239, 68, 68, 0.25)' : 'rgba(245, 158, 11, 0.12)';
            compassCtx.fill();
            compassCtx.strokeStyle = currentRadarPres ? 'rgba(239, 68, 68, 0.7)' : 'rgba(245, 158, 11, 0.4)';
            compassCtx.lineWidth = 1;
            compassCtx.stroke();

            // Radar detected target marker
            if (currentRadarPres) {
                const targetDistRatio = Math.min(1.0, Math.max(0.15, (currentRadarMm || 1000) / 4000.0));
                const pipY = -r * 0.82 * targetDistRatio;
                compassCtx.beginPath();
                compassCtx.arc(0, pipY, 4.5, 0, Math.PI * 2);
                compassCtx.fillStyle = '#ef4444';
                compassCtx.fill();
                compassCtx.strokeStyle = '#ffffff';
                compassCtx.lineWidth = 1.5;
                compassCtx.stroke();
            }

            // Voice DOA Acoustic Bearing Vector (Cyan ray)
            if (currentDoaConf > 0.15) {
                compassCtx.save();
                const doaRad = -currentDoaDeg * Math.PI / 180.0;
                compassCtx.rotate(doaRad);
                compassCtx.beginPath();
                compassCtx.moveTo(0, 0);
                compassCtx.lineTo(0, -r + 6);
                compassCtx.strokeStyle = '#00e5ff';
                compassCtx.lineWidth = 2.5;
                compassCtx.stroke();

                compassCtx.beginPath();
                compassCtx.moveTo(0, -r + 4);
                compassCtx.lineTo(-4, -r + 13);
                compassCtx.lineTo(4, -r + 13);
                compassCtx.fillStyle = '#00e5ff';
                compassCtx.fill();
                compassCtx.restore();
            }
            compassCtx.restore();

            // 2. Draw Magnetometer Needle (Amber dashed)
            compassCtx.save();
            compassCtx.translate(cx, cy);
            compassCtx.rotate(magRad);
            compassCtx.beginPath();
            compassCtx.moveTo(0, 0);
            compassCtx.lineTo(0, -r + 14);
            compassCtx.strokeStyle = '#f59e0b';
            compassCtx.lineWidth = 2;
            compassCtx.setLineDash([4, 3]);
            compassCtx.stroke();
            compassCtx.restore();

            // 3. Draw Fused Heading Needle (Red pointer)
            compassCtx.save();
            compassCtx.translate(cx, cy);
            compassCtx.rotate(yawRad);
            compassCtx.beginPath();
            compassCtx.moveTo(0, -r + 10);
            compassCtx.lineTo(6, 0);
            compassCtx.lineTo(-6, 0);
            compassCtx.fillStyle = '#ef4444';
            compassCtx.fill();

            compassCtx.beginPath();
            compassCtx.moveTo(0, r - 10);
            compassCtx.lineTo(5, 0);
            compassCtx.lineTo(-5, 0);
            compassCtx.fillStyle = '#475569';
            compassCtx.fill();
            compassCtx.restore();
        }

        function drawHeadingChart() {
            const w = chartHeadingCanvas.width = chartHeadingCanvas.offsetWidth;
            const h = chartHeadingCanvas.height = chartHeadingCanvas.offsetHeight;
            chartHeadingCtx.clearRect(0, 0, w, h);

            // Zero line
            chartHeadingCtx.strokeStyle = '#1e293b';
            chartHeadingCtx.lineWidth = 1;
            chartHeadingCtx.beginPath();
            chartHeadingCtx.moveTo(0, h / 2);
            chartHeadingCtx.lineTo(w, h / 2);
            chartHeadingCtx.stroke();

            if (histYaw.length < 2) return;
            const step = w / MAX_POINTS;

            // Trace 1: Mag Heading (Amber)
            chartHeadingCtx.strokeStyle = '#f59e0b';
            chartHeadingCtx.lineWidth = 1.5;
            chartHeadingCtx.beginPath();
            for (let i = 0; i < histMag.length; i++) {
                const y = (h / 2) - (histMag[i] / 180.0) * (h / 2.2);
                if (i === 0) chartHeadingCtx.moveTo(i * step, y);
                else chartHeadingCtx.lineTo(i * step, y);
            }
            chartHeadingCtx.stroke();

            // Trace 2: Fused Yaw (Cyan)
            chartHeadingCtx.strokeStyle = '#38bdf8';
            chartHeadingCtx.lineWidth = 2;
            chartHeadingCtx.beginPath();
            for (let i = 0; i < histYaw.length; i++) {
                const y = (h / 2) - (histYaw[i] / 180.0) * (h / 2.2);
                if (i === 0) chartHeadingCtx.moveTo(i * step, y);
                else chartHeadingCtx.lineTo(i * step, y);
            }
            chartHeadingCtx.stroke();
        }

        function drawPwmChart() {
            const w = chartPwmCanvas.width = chartPwmCanvas.offsetWidth;
            const h = chartPwmCanvas.height = chartPwmCanvas.offsetHeight;
            chartPwmCtx.clearRect(0, 0, w, h);

            // Midline (0 PWM)
            chartPwmCtx.strokeStyle = '#1e293b';
            chartPwmCtx.lineWidth = 1;
            chartPwmCtx.beginPath();
            chartPwmCtx.moveTo(0, h / 2);
            chartPwmCtx.lineTo(w, h / 2);
            chartPwmCtx.stroke();

            if (histFL.length < 2) return;
            const step = w / MAX_POINTS;

            const drawTrace = (arr, color) => {
                chartPwmCtx.strokeStyle = color;
                chartPwmCtx.lineWidth = 1.5;
                chartPwmCtx.beginPath();
                for (let i = 0; i < arr.length; i++) {
                    const y = (h / 2) - (arr[i] / 255.0) * (h / 2.2);
                    if (i === 0) chartPwmCtx.moveTo(i * step, y);
                    else chartPwmCtx.lineTo(i * step, y);
                }
                chartPwmCtx.stroke();
            };

            drawTrace(histFL, '#10b981'); // FL
            drawTrace(histFR, '#3b82f6'); // FR
            drawTrace(histRL, '#f59e0b'); // RL
            drawTrace(histRR, '#ef4444'); // RR
        }

        function drawTickRateChart() {
            const w = chartTickRateCanvas.width = chartTickRateCanvas.offsetWidth;
            const h = chartTickRateCanvas.height = chartTickRateCanvas.offsetHeight;
            chartTickRateCtx.clearRect(0, 0, w, h);

            if (histTickRate.length < 2) return;
            const step = w / MAX_POINTS;
            const maxVal = Math.max(50, ...histTickRate);

            // Grid lines
            chartTickRateCtx.strokeStyle = '#1e293b';
            chartTickRateCtx.lineWidth = 1;
            chartTickRateCtx.beginPath();
            chartTickRateCtx.moveTo(0, h - 5);
            chartTickRateCtx.lineTo(w, h - 5);
            chartTickRateCtx.stroke();

            chartTickRateCtx.strokeStyle = '#a855f7';
            chartTickRateCtx.lineWidth = 2;
            chartTickRateCtx.beginPath();
            for (let i = 0; i < histTickRate.length; i++) {
                const y = h - (histTickRate[i] / maxVal) * (h - 10) - 5;
                if (i === 0) chartTickRateCtx.moveTo(i * step, y);
                else chartTickRateCtx.lineTo(i * step, y);
            }
            chartTickRateCtx.stroke();
        }

        // Heartbeat send interval
        setInterval(sendControl, 50);

        
        // --- Precision & Finer Controls State ---
        let speedCeiling = 0.50;
        let trimVx = 0, trimVy = 0, trimVz = 0;

        function updateSpeedLimit(val) {
            speedCeiling = parseInt(val) / 100.0;
            document.getElementById('speed-limit-val').innerText = val + '%';
            sendControl();
        }

        function updateTrim(axis, val) {
            const v = parseInt(val) / 100.0;
            if (axis === 'vx') { trimVx = v; document.getElementById('trim-vx-val').innerText = (val > 0 ? '+' : '') + val + '%'; }
            if (axis === 'vy') { trimVy = v; document.getElementById('trim-vy-val').innerText = (val > 0 ? '+' : '') + val + '%'; }
            if (axis === 'vz') { trimVz = v; document.getElementById('trim-vz-val').innerText = (val > 0 ? '+' : '') + val + '%'; }
            
            const hasTrim = (trimVx !== 0 || trimVy !== 0 || trimVz !== 0);
            const statusEl = document.getElementById('trim-status');
            if (statusEl) {
                statusEl.innerText = hasTrim ? 'ACTIVE TRIMS' : 'TRIM BALANCED';
                statusEl.style.color = hasTrim ? 'var(--accent-amber)' : 'var(--accent-green)';
            }
            sendControl();
        }

        function resetTrims() {
            trimVx = 0; trimVy = 0; trimVz = 0;
            document.getElementById('trim-vx').value = 0;
            document.getElementById('trim-vy').value = 0;
            document.getElementById('trim-vz').value = 0;
            document.getElementById('trim-vx-val').innerText = '0%';
            document.getElementById('trim-vy-val').innerText = '0%';
            document.getElementById('trim-vz-val').innerText = '0%';
            const statusEl = document.getElementById('trim-status');
            if (statusEl) { statusEl.innerText = 'TRIM BALANCED'; statusEl.style.color = 'var(--accent-green)'; }
            sendControl();
        }

        function microStep(dx, dy, dz) {
            if (!ws || ws.readyState !== WebSocket.OPEN) return;
            const payload = {
                type: "control",
                vx: dx * speedCeiling,
                vy: dy * speedCeiling,
                vz: dz * speedCeiling,
                pan: pan,
                tilt: tilt
            };
            ws.send(JSON.stringify(payload));
            setTimeout(() => {
                if (vx === 0 && vy === 0 && vz === 0) {
                    ws.send(JSON.stringify({ type: "control", vx: 0, vy: 0, vz: 0, pan: pan, tilt: tilt }));
                }
            }, 60);
        }

        function triggerEStop() {
            vx = 0; vy = 0; vz = 0;
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({ type: "control", vx: 0, vy: 0, vz: 0, pan: pan, tilt: tilt }));
            }
            if (typeof resetKnobs === 'function') resetKnobs();
            const badge = document.getElementById('status-badge');
            if (badge) {
                badge.innerText = "E-STOP ENGAGED";
                badge.className = "badge offline";
                setTimeout(() => {
                    badge.innerText = "ONLINE (20Hz)";
                    badge.className = "badge online";
                }, 1000);
            }
        }

        // Global Keyboard Teleop (WASD + Arrow Keys + Q/E + Space + Escape)
        window.addEventListener('keydown', (e) => {
            if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
            if (e.code === 'Space') { triggerEStop(); e.preventDefault(); return; }
            if (window.FLEET_CONFIG && !window.FLEET_CONFIG.shouldControlMecanumKeys()) return;
            if (e.code === 'Escape') {
                const modal = document.getElementById('fpv-modal');
                if (modal && modal.style.display === 'flex') {
                    togglePiCamFullscreen(e);
                    e.preventDefault();
                    return;
                }
            }
            let updated = false;
            if (e.code === 'KeyW' || e.code === 'ArrowUp') { vx = speedCeiling; updated = true; }
            else if (e.code === 'KeyS' || e.code === 'ArrowDown') { vx = -speedCeiling; updated = true; }
            if (e.code === 'KeyA' || e.code === 'ArrowLeft') { vy = speedCeiling; updated = true; }
            else if (e.code === 'KeyD' || e.code === 'ArrowRight') { vy = -speedCeiling; updated = true; }
            if (e.code === 'KeyQ') { vz = speedCeiling; updated = true; }
            else if (e.code === 'KeyE') { vz = -speedCeiling; updated = true; }
            if (e.code === 'Space') { triggerEStop(); e.preventDefault(); return; }
            if (updated) {
                sendControl();
                e.preventDefault();
            }
        });

        window.addEventListener('keyup', (e) => {
            if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
            let updated = false;
            if (e.code === 'KeyW' || e.code === 'KeyS' || e.code === 'ArrowUp' || e.code === 'ArrowDown') { vx = 0; updated = true; }
            if (e.code === 'KeyA' || e.code === 'KeyD' || e.code === 'ArrowLeft' || e.code === 'ArrowRight') { vy = 0; updated = true; }
            if (e.code === 'KeyQ' || e.code === 'KeyE') { vz = 0; updated = true; }
            if (updated) {
                sendControl();
                e.preventDefault();
            }
        });

        // Auto-connect
        window.triggerMecanumEstop = () => triggerEStop();
        if (document.readyState === 'loading') window.addEventListener('DOMContentLoaded', connectWS); else connectWS();
    
        // --- 3D Digital Twin & Arena Simulator Engine ---
        const hudPosEl = document.getElementById('hud-pos');
        const valPosEl = document.getElementById('val-pos');
        const valRangeEl = document.getElementById('val-range');
        const statusBadgeEl = document.getElementById('status-badge');
        let hudYawEl = document.getElementById('hud-yaw');

        // Server Sensory Fusion Objects (Breadcrumb Trail & Obstacle Dot Cloud)
        const MAX_SERVER_PATH = 128;
        const serverPathPos = new Float32Array(MAX_SERVER_PATH * 3);
        let serverPathGeo = null;
        const MAX_SERVER_DOTS = 128;
        const serverDotPos = new Float32Array(MAX_SERVER_DOTS * 3);
        let serverDotGeo = null;

        const container3D = document.getElementById('rover-3d-container');
        let roverMesh = null;
        let pivotGroup = null;
        let statusEl = document.getElementById('model-status');
        let btnCamMode = document.getElementById('btn-cam-mode');
        let btnCenterRover = document.getElementById('btn-center-rover');
        let btnClearTrail = document.getElementById('btn-clear-trail');

        let isChaseCam = false;
        let liveWheelSpeeds = [0, 0, 0, 0];

        // Trajectory trail buffer
        const MAX_TRAIL_PTS = 600;
        const trailPositions = new Float32Array(MAX_TRAIL_PTS * 3);
        let trailCount = 0;
        let trailLine = null;
        let lastTrailX = 9999, lastTrailZ = 9999;

        // Obstacle visualization meshes (5x ToF + 2x Ultrasonic)
        let usLeftCone = null, usLeftDisc = null;
        let usRightCone = null, usRightDisc = null;
        let tofFLRay = null, tofFRRay = null;
        let tofRLRay = null, tofRRRay = null;
        let tofPTRay = null;
        let usCone = null, usDisc = null;
        let tofLRay = null, tofRRay = null;
        let radarConeMesh = null, radarTargetMesh = null;
        let doaArrow = null;

        if (container3D && typeof THREE !== 'undefined') {
            const scene = new THREE.Scene();
            scene.background = new THREE.Color(0x060913);
            scene.fog = new THREE.FogExp2(0x060913, 0.045);

            const camera = new THREE.PerspectiveCamera(42, container3D.clientWidth / container3D.clientHeight, 0.08, 120);
            camera.position.set(1.15, 0.85, 1.35);

            const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' });
            renderer.setSize(container3D.clientWidth, container3D.clientHeight);
            renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
            renderer.shadowMap.enabled = true;
            renderer.shadowMap.type = THREE.PCFSoftShadowMap;
            if (THREE.sRGBEncoding) renderer.outputEncoding = THREE.sRGBEncoding;
            container3D.appendChild(renderer.domElement);

            const controls = new THREE.OrbitControls(camera, renderer.domElement);
            controls.target.set(0, 0.12, 0);
            controls.enableDamping = true;
            controls.dampingFactor = 0.06;
            controls.maxPolarAngle = Math.PI / 2 - 0.02; // Keep camera above ground arena
            controls.minDistance = 0.25;
            controls.maxDistance = 15.0;

            // --- Studio Lighting Rig for PBR Textures ---
            const ambientLight = new THREE.AmbientLight(0xffffff, 1.4);
            scene.add(ambientLight);

            const sunLight = new THREE.DirectionalLight(0xffffff, 2.6);
            sunLight.position.set(4.0, 7.0, 3.5);
            sunLight.castShadow = true;
            sunLight.shadow.mapSize.width = 1024;
            sunLight.shadow.mapSize.height = 1024;
            sunLight.shadow.camera.near = 0.5;
            sunLight.shadow.camera.far = 25;
            sunLight.shadow.camera.left = -3;
            sunLight.shadow.camera.right = 3;
            sunLight.shadow.camera.top = 3;
            sunLight.shadow.camera.bottom = -3;
            sunLight.shadow.bias = -0.0005;
            scene.add(sunLight);

            const skyFillLight = new THREE.DirectionalLight(0x38bdf8, 1.1);
            skyFillLight.position.set(-4.0, 3.0, -3.0);
            scene.add(skyFillLight);

            const rimLight = new THREE.DirectionalLight(0x10b981, 0.8);
            rimLight.position.set(0, -2.0, -4.0);
            scene.add(rimLight);

            // --- Arena Ground & Coordinate Grid ---
            const gridHelper = new THREE.GridHelper(16, 80, 0x0284c7, 0x1e293b);
            gridHelper.position.y = 0.0;
            scene.add(gridHelper);

            // Arena Origin Target Ring (0,0)
            const originRingGeo = new THREE.RingGeometry(0.18, 0.22, 32);
            originRingGeo.rotateX(-Math.PI / 2);
            const originRingMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, side: THREE.DoubleSide, transparent: true, opacity: 0.6 });
            const originRing = new THREE.Mesh(originRingGeo, originRingMat);
            originRing.position.y = 0.002;
            scene.add(originRing);

            // Ground Floor Plane (Shadow Receiver)
            const floorGeo = new THREE.PlaneGeometry(24, 24);
            const floorMat = new THREE.MeshStandardMaterial({
                color: 0x060913,
                roughness: 0.9,
                metalness: 0.1,
                depthWrite: true
            });
            const floorMesh = new THREE.Mesh(floorGeo, floorMat);
            floorMesh.rotateX(-Math.PI / 2);
            floorMesh.position.y = -0.002;
            floorMesh.receiveShadow = true;
            scene.add(floorMesh);

            // --- Arena Metric Obstacles (Pillars for Sensor Detection) ---
            const arenaObstacles = [];
            const obsMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.4, metalness: 0.7 });
            const obsGeo = new THREE.BoxGeometry(0.35, 0.45, 0.35);
            const obsPositions = [
                { x: 0.0, z: -1.75 },
                { x: 1.5, z: -0.6 },
                { x: -1.5, z: -0.6 },
                { x: 1.1, z: 1.3 },
                { x: -1.1, z: 1.3 }
            ];
            obsPositions.forEach(p => {
                const obs = new THREE.Mesh(obsGeo, obsMat);
                obs.position.set(p.x, 0.225, p.z);
                obs.castShadow = true;
                obs.receiveShadow = true;
                scene.add(obs);
                const wire = new THREE.LineSegments(
                    new THREE.EdgesGeometry(obsGeo),
                    new THREE.LineBasicMaterial({ color: 0x38bdf8, opacity: 0.5, transparent: true })
                );
                obs.add(wire);
                arenaObstacles.push({ x: p.x, z: p.z, r: 0.28 });
            });

            // --- Trajectory Motion Trail ---
            const trailGeo = new THREE.BufferGeometry();
            trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
            trailGeo.setDrawRange(0, 0);
            const trailMat = new THREE.LineBasicMaterial({
                color: 0x38bdf8,
                linewidth: 2,
                transparent: true,
                opacity: 0.85
            });
            trailLine = new THREE.Line(trailGeo, trailMat);
            scene.add(trailLine);

            // ROS2 Sensory Fusion Breadcrumb Path Trail
            serverPathGeo = new THREE.BufferGeometry();
            serverPathGeo.setAttribute('position', new THREE.BufferAttribute(serverPathPos, 3));
            serverPathGeo.setDrawRange(0, 0);
            const serverPathMat = new THREE.LineBasicMaterial({
                color: 0x10b981,
                linewidth: 2,
                transparent: true,
                opacity: 0.75
            });
            const serverPathLine = new THREE.Line(serverPathGeo, serverPathMat);
            scene.add(serverPathLine);

            // ROS2 Sensory Fusion Obstacle Dots Cloud
            serverDotGeo = new THREE.BufferGeometry();
            serverDotGeo.setAttribute('position', new THREE.BufferAttribute(serverDotPos, 3));
            serverDotGeo.setDrawRange(0, 0);
            const serverDotMat = new THREE.PointsMaterial({
                color: 0xef4444,
                size: 0.045,
                transparent: true,
                opacity: 0.95
            });
            const serverDotCloud = new THREE.Points(serverDotGeo, serverDotMat);
            scene.add(serverDotCloud);

            // --- 3D Environment Occupancy Grid & Wall Reconstruction Engine ---
            const MAP_RES = 0.06; // 6cm spatial cell resolution
            const MAX_WALL_INSTANCES = 1600;
            const occupancyGrid = new Map(); // key -> { gx, gz, x, z, logOdds, hits, lastSeen, confirmed }

            // 1. 3D Holographic Wall Blocks (InstancedMesh)
            const wallBoxGeo = new THREE.BoxGeometry(MAP_RES * 0.94, 0.32, MAP_RES * 0.94);
            wallBoxGeo.translate(0, 0.16, 0); // resting on floor Y=0..0.32m
            const wallMat = new THREE.MeshStandardMaterial({
                color: 0x0284c7,
                roughness: 0.25,
                metalness: 0.75,
                transparent: true,
                opacity: 0.88,
                emissive: 0x0369a1,
                emissiveIntensity: 0.35
            });
            const wallInstancedMesh = new THREE.InstancedMesh(wallBoxGeo, wallMat, MAX_WALL_INSTANCES);
            wallInstancedMesh.count = 0;
            wallInstancedMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
            wallInstancedMesh.castShadow = true;
            wallInstancedMesh.receiveShadow = true;
            scene.add(wallInstancedMesh);

            // 2. Glowing Wall Top Contours (Connecting neighboring wall blocks)
            const MAX_WALL_LINES = 1600;
            const wallLinePositions = new Float32Array(MAX_WALL_LINES * 2 * 3);
            const wallLineGeo = new THREE.BufferGeometry();
            wallLineGeo.setAttribute('position', new THREE.BufferAttribute(wallLinePositions, 3));
            wallLineGeo.setDrawRange(0, 0);
            const wallLineMat = new THREE.LineBasicMaterial({
                color: 0x38bdf8,
                linewidth: 2,
                transparent: true,
                opacity: 0.95
            });
            const wallLineSegments = new THREE.LineSegments(wallLineGeo, wallLineMat);
            scene.add(wallLineSegments);

            // 3. Persistent Wall Hit Point Cloud (Emerald/Cyan for confirmed, Amber for candidate)
            const MAX_MAP_DOTS = 1000;
            const mapDotPositions = new Float32Array(MAX_MAP_DOTS * 3);
            const mapDotColors = new Float32Array(MAX_MAP_DOTS * 3);
            const mapDotGeo = new THREE.BufferGeometry();
            mapDotGeo.setAttribute('position', new THREE.BufferAttribute(mapDotPositions, 3));
            mapDotGeo.setAttribute('color', new THREE.BufferAttribute(mapDotColors, 3));
            mapDotGeo.setDrawRange(0, 0);
            const mapDotMat = new THREE.PointsMaterial({
                size: 0.045,
                vertexColors: true,
                transparent: true,
                opacity: 0.95
            });
            const mapDotCloud = new THREE.Points(mapDotGeo, mapDotMat);
            scene.add(mapDotCloud);

            // Rolling sensor filters for outlier rejection (5x ToF + 2x Ultrasonic)
            const tofFLHistory = [], tofFRHistory = [], tofRLHistory = [], tofRRHistory = [], tofPTHistory = [];
            const usLHistory = [], usRHistory = [];
            const HIST_SIZE = 5;

            function filterSensorDist(history, rawDistMm, minMm = 30, maxMm = 1800) {
                if (!rawDistMm || rawDistMm < minMm || rawDistMm > maxMm) return null;
                history.push(rawDistMm);
                if (history.length > HIST_SIZE) history.shift();
                if (history.length < 2) return rawDistMm / 1000.0;
                const sorted = [...history].sort((a, b) => a - b);
                const median = sorted[Math.floor(sorted.length / 2)];
                if (Math.abs(rawDistMm - median) > 250) {
                    return median / 1000.0;
                }
                return rawDistMm / 1000.0;
            }

            const dummyMatrix = new THREE.Matrix4();
            let confirmedWallCount = 0;

            function update3DMapFromSensors(rPosX, rPosZ, rYaw, rawTofL, rawTofR, rawUltra, extraSensors) {
                const now = performance.now();
                const fwdX = -Math.sin(rYaw), fwdZ = -Math.cos(rYaw);
                const rightX = Math.cos(rYaw), rightZ = -Math.sin(rYaw);

                let rawFL = rawTofL, rawFR = rawTofL, rawRL = rawTofR, rawRR = rawTofR, rawPT = 0;
                let rawUsL = rawUltra, rawUsR = rawUltra;
                let ptPanRad = 0.0;

                if (extraSensors && typeof extraSensors === 'object') {
                    if (extraSensors.fl !== undefined) rawFL = extraSensors.fl;
                    if (extraSensors.fr !== undefined) rawFR = extraSensors.fr;
                    if (extraSensors.rl !== undefined) rawRL = extraSensors.rl;
                    if (extraSensors.rr !== undefined) rawRR = extraSensors.rr;
                    if (extraSensors.pt !== undefined) rawPT = extraSensors.pt;
                    if (extraSensors.usL !== undefined) rawUsL = extraSensors.usL;
                    if (extraSensors.usR !== undefined) rawUsR = extraSensors.usR;
                    if (extraSensors.panRad !== undefined) ptPanRad = extraSensors.panRad;
                }

                const dFL = filterSensorDist(tofFLHistory, rawFL, 30, 1500);
                const dFR = filterSensorDist(tofFRHistory, rawFR, 30, 1500);
                const dRL = filterSensorDist(tofRLHistory, rawRL, 30, 1500);
                const dRR = filterSensorDist(tofRRHistory, rawRR, 30, 1500);
                const dPT = filterSensorDist(tofPTHistory, rawPT, 30, 1500);
                const dUsL = filterSensorDist(usLHistory, rawUsL, 40, 2500);
                const dUsR = filterSensorDist(usRHistory, rawUsR, 40, 2500);

                const sensorConfigs = [
                    { d: dFL, bx: -0.0696, bz: 0.0800, angRad: 0.0 },              // FL ToF: 0 deg
                    { d: dFR, bx: +0.0696, bz: 0.0800, angRad: 0.0 },              // FR ToF: 0 deg
                    { d: dRL, bx: -0.0696, bz: -0.0800, angRad: 3 * Math.PI / 4 }, // RL ToF: +135 deg
                    { d: dRR, bx: +0.0696, bz: -0.0800, angRad: -3 * Math.PI / 4 },// RR ToF: -135 deg
                    { d: dPT, bx: 0.0, bz: 0.0800, angRad: ptPanRad },              // PT ToF: 0 + pan
                    { d: dUsL, bx: -0.0515, bz: 0.0, angRad: Math.PI / 2 },        // US Left: +90 deg
                    { d: dUsR, bx: +0.0515, bz: 0.0, angRad: -Math.PI / 2 }        // US Right: -90 deg
                ];

                const hitsToProcess = [];
                for (const cfg of sensorConfigs) {
                    if (cfg.d !== null && cfg.d >= 0.03) {
                        const mX = rPosX + cfg.bx * rightX + cfg.bz * fwdX;
                        const mZ = rPosZ + cfg.bx * rightZ + cfg.bz * fwdZ;
                        const dirX = fwdX * Math.cos(cfg.angRad) - rightX * Math.sin(cfg.angRad);
                        const dirZ = fwdZ * Math.cos(cfg.angRad) - rightZ * Math.sin(cfg.angRad);
                        hitsToProcess.push({
                            mX, mZ,
                            hX: mX + dirX * cfg.d,
                            hZ: mZ + dirZ * cfg.d,
                            dist: cfg.d
                        });
                    }
                }

                for (const hit of hitsToProcess) {
                    // Free-space clearing along ray
                    const steps = Math.floor(hit.dist / MAP_RES);
                    const dx = (hit.hX - hit.mX) / (steps || 1);
                    const dz = (hit.hZ - hit.mZ) / (steps || 1);
                    for (let s = 1; s < steps - 1; s++) {
                        const rx = hit.mX + dx * s;
                        const rz = hit.mZ + dz * s;
                        const gx = Math.round(rx / MAP_RES);
                        const gz = Math.round(rz / MAP_RES);
                        const key = `${gx}_${gz}`;
                        const cell = occupancyGrid.get(key);
                        if (cell) {
                            cell.logOdds = Math.max(-4.0, cell.logOdds - 0.35);
                            if (cell.logOdds < 0.5) cell.confirmed = false;
                        }
                    }

                    // Occupied hit cell update with log-odds
                    const gx = Math.round(hit.hX / MAP_RES);
                    const gz = Math.round(hit.hZ / MAP_RES);
                    const key = `${gx}_${gz}`;
                    let cell = occupancyGrid.get(key);
                    if (!cell) {
                        cell = { gx, gz, x: gx * MAP_RES, z: gz * MAP_RES, logOdds: 0.0, hits: 0, lastSeen: now, confirmed: false };
                        occupancyGrid.set(key, cell);
                    }
                    cell.hits += 1;
                    cell.logOdds = Math.min(10.0, cell.logOdds + 2.2);
                    cell.lastSeen = now;

                    // Temporal confirmation gate: >= 3 observations and log-odds >= 2.4
                    if (cell.hits >= 3 && cell.logOdds >= 2.4) {
                        cell.confirmed = true;
                    }
                }
            }

            let lastMeshUpdate = 0;
            function render3DMapMesh() {
                const now = performance.now();
                if (now - lastMeshUpdate < 75) return;
                lastMeshUpdate = now;

                let instCount = 0;
                let dotCount = 0;
                let lineVertCount = 0;
                confirmedWallCount = 0;

                const confirmedCells = [];

                for (const [key, cell] of occupancyGrid) {
                    const elapsed = now - cell.lastSeen;
                    if (elapsed > 15000) {
                        cell.logOdds -= 0.02 * (elapsed / 1000);
                        if (cell.logOdds < 1.0) cell.confirmed = false;
                    }
                    if (elapsed > 90000 || cell.logOdds <= -3.0) {
                        occupancyGrid.delete(key);
                        continue;
                    }

                    if (cell.confirmed) {
                        confirmedWallCount++;
                        confirmedCells.push(cell);

                        if (instCount < MAX_WALL_INSTANCES) {
                            dummyMatrix.setPosition(cell.x, 0, cell.z);
                            wallInstancedMesh.setMatrixAt(instCount, dummyMatrix);
                            instCount++;
                        }

                        if (dotCount < MAX_MAP_DOTS) {
                            mapDotPositions[dotCount * 3 + 0] = cell.x;
                            mapDotPositions[dotCount * 3 + 1] = 0.33;
                            mapDotPositions[dotCount * 3 + 2] = cell.z;

                            mapDotColors[dotCount * 3 + 0] = 0.0;
                            mapDotColors[dotCount * 3 + 1] = 0.95;
                            mapDotColors[dotCount * 3 + 2] = 0.85;
                            dotCount++;
                        }
                    } else if (cell.hits >= 1 && dotCount < MAX_MAP_DOTS) {
                        mapDotPositions[dotCount * 3 + 0] = cell.x;
                        mapDotPositions[dotCount * 3 + 1] = 0.04;
                        mapDotPositions[dotCount * 3 + 2] = cell.z;

                        mapDotColors[dotCount * 3 + 0] = 0.95;
                        mapDotColors[dotCount * 3 + 1] = 0.60;
                        mapDotColors[dotCount * 3 + 2] = 0.10;
                        dotCount++;
                    }
                }

                const neighborDistSq = (MAP_RES * 1.55) * (MAP_RES * 1.55);
                for (let i = 0; i < confirmedCells.length && lineVertCount < MAX_WALL_LINES * 2; i++) {
                    const c1 = confirmedCells[i];
                    for (let j = i + 1; j < confirmedCells.length && lineVertCount < MAX_WALL_LINES * 2; j++) {
                        const c2 = confirmedCells[j];
                        const dx = c1.x - c2.x, dz = c1.z - c2.z;
                        if (dx * dx + dz * dz <= neighborDistSq) {
                            wallLinePositions[lineVertCount * 3 + 0] = c1.x;
                            wallLinePositions[lineVertCount * 3 + 1] = 0.32;
                            wallLinePositions[lineVertCount * 3 + 2] = c1.z;
                            lineVertCount++;

                            wallLinePositions[lineVertCount * 3 + 0] = c2.x;
                            wallLinePositions[lineVertCount * 3 + 1] = 0.32;
                            wallLinePositions[lineVertCount * 3 + 2] = c2.z;
                            lineVertCount++;
                        }
                    }
                }

                wallInstancedMesh.count = instCount;
                wallInstancedMesh.instanceMatrix.needsUpdate = true;

                mapDotGeo.attributes.position.needsUpdate = true;
                mapDotGeo.attributes.color.needsUpdate = true;
                mapDotGeo.setDrawRange(0, dotCount);

                wallLineGeo.attributes.position.needsUpdate = true;
                wallLineGeo.setDrawRange(0, lineVertCount);

                const hudMap = document.getElementById('hud-map-stats');
                if (hudMap) {
                    hudMap.innerText = `MAP: ${confirmedWallCount} walls (${(confirmedWallCount * MAP_RES).toFixed(1)}m)`;
                }
            }

            function addTrailPoint(x, z) {
                if (Math.hypot(x - lastTrailX, z - lastTrailZ) < 0.03) return; // 3cm threshold
                lastTrailX = x;
                lastTrailZ = z;

                if (trailCount < MAX_TRAIL_PTS) {
                    trailPositions[trailCount * 3 + 0] = x;
                    trailPositions[trailCount * 3 + 1] = 0.015;
                    trailPositions[trailCount * 3 + 2] = z;
                    trailCount++;
                } else {
                    // Shift buffer left
                    trailPositions.copyWithin(0, 3, MAX_TRAIL_PTS * 3);
                    trailPositions[(MAX_TRAIL_PTS - 1) * 3 + 0] = x;
                    trailPositions[(MAX_TRAIL_PTS - 1) * 3 + 1] = 0.015;
                    trailPositions[(MAX_TRAIL_PTS - 1) * 3 + 2] = z;
                }
                trailGeo.attributes.position.needsUpdate = true;
                trailGeo.setDrawRange(0, trailCount);
            }

            // --- Rover World Entity Rig ---
            pivotGroup = new THREE.Group();
            scene.add(pivotGroup);

            // Heading & Rotation Rig inside Pivot Group
            roverMesh = new THREE.Group();
            pivotGroup.add(roverMesh);

            // Ground Heading Projection Indicator
            const dirArrowGeo = new THREE.ConeGeometry(0.08, 0.22, 16);
            dirArrowGeo.rotateX(Math.PI / 2);
            const dirArrowMat = new THREE.MeshBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.75 });
            const dirArrow = new THREE.Mesh(dirArrowGeo, dirArrowMat);
            dirArrow.position.set(0, 0.01, -0.28); // points towards -Z (North)
            roverMesh.add(dirArrow);

            // Compass Dial Ring under Rover
            const compassRingGeo = new THREE.RingGeometry(0.32, 0.35, 32);
            compassRingGeo.rotateX(-Math.PI / 2);
            const compassRingMat = new THREE.MeshBasicMaterial({ color: 0x0284c7, transparent: true, opacity: 0.35, side: THREE.DoubleSide });
            const compassRing = new THREE.Mesh(compassRingGeo, compassRingMat);
            compassRing.position.y = 0.008;
            roverMesh.add(compassRing);

            // High-precision procedural 3D Mecanum Rover (200mm x 155mm x 11mm clearance)
            const proceduralRoverGroup = new THREE.Group();
            proceduralRoverGroup.name = 'proceduralRoverModel';

            // 1. Chassis Body (200mm L x 155mm W x 25mm H)
            const chassisGeo = new THREE.BoxGeometry(0.155, 0.025, 0.200);
            const chassisMat = new THREE.MeshStandardMaterial({
                color: 0x1e293b,
                metalness: 0.8,
                roughness: 0.25
            });
            const chassisMesh = new THREE.Mesh(chassisGeo, chassisMat);
            chassisMesh.position.set(0, 0.011 + 0.0125, 0);
            chassisMesh.castShadow = true;
            chassisMesh.receiveShadow = true;
            proceduralRoverGroup.add(chassisMesh);

            // 2. Chassis Top Plate with Glowing Neon Accents
            const topPlateGeo = new THREE.BoxGeometry(0.135, 0.004, 0.180);
            const topPlateMat = new THREE.MeshStandardMaterial({
                color: 0x0f172a,
                metalness: 0.9,
                roughness: 0.2
            });
            const topPlateMesh = new THREE.Mesh(topPlateGeo, topPlateMat);
            topPlateMesh.position.set(0, 0.011 + 0.025 + 0.002, 0);
            proceduralRoverGroup.add(topPlateMesh);

            // 3. Four Mecanum Wheels (Diameter 67mm, Width 35.3mm, Wheelbase 170mm, Track 138mm)
            const wheelRadius = 0.0335;
            const wheelWidth = 0.0353;
            const wheelGeo = new THREE.CylinderGeometry(wheelRadius, wheelRadius, wheelWidth, 24);
            wheelGeo.rotateZ(Math.PI / 2); // Axis along X
            const wheelMat = new THREE.MeshStandardMaterial({
                color: 0x0284c7,
                metalness: 0.7,
                roughness: 0.3
            });
            const treadMat = new THREE.MeshStandardMaterial({
                color: 0x38bdf8,
                wireframe: true
            });

            const wheelOffsets = [
                { name: 'FL', x: -0.069, z: -0.085 },
                { name: 'FR', x:  0.069, z: -0.085 },
                { name: 'RL', x: -0.069, z:  0.085 },
                { name: 'RR', x:  0.069, z:  0.085 }
            ];

            wheelOffsets.forEach(pos => {
                const wHub = new THREE.Mesh(wheelGeo, wheelMat);
                wHub.position.set(pos.x, wheelRadius, pos.z);
                wHub.castShadow = true;
                const wTread = new THREE.Mesh(wheelGeo, treadMat);
                wHub.add(wTread);
                proceduralRoverGroup.add(wHub);
            });

            // 4. Pan-Tilt Arducam IMX519 Mast
            const mastGeo = new THREE.CylinderGeometry(0.008, 0.008, 0.045, 12);
            const mastMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.6, roughness: 0.4 });
            const mastMesh = new THREE.Mesh(mastGeo, mastMat);
            mastMesh.position.set(0, 0.011 + 0.025 + 0.0225, -0.040);
            proceduralRoverGroup.add(mastMesh);

            const camHeadGeo = new THREE.BoxGeometry(0.028, 0.028, 0.022);
            const camHeadMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, metalness: 0.5, roughness: 0.3 });
            const camHeadMesh = new THREE.Mesh(camHeadGeo, camHeadMat);
            camHeadMesh.position.set(0, 0.011 + 0.025 + 0.045 + 0.014, -0.040);
            
            const lensGeo = new THREE.CylinderGeometry(0.007, 0.007, 0.010, 16);
            lensGeo.rotateX(Math.PI / 2);
            const lensMat = new THREE.MeshStandardMaterial({ color: 0x10b981, roughness: 0.1 });
            const lensMesh = new THREE.Mesh(lensGeo, lensMat);
            lensMesh.position.set(0, 0, -0.012);
            camHeadMesh.add(lensMesh);
            proceduralRoverGroup.add(camHeadMesh);

            roverMesh.add(proceduralRoverGroup);


            // --- Obstacle Visualization Sensors (5x ToF + 2x Ultrasonic) ---
            // 1. Dual Lateral Ultrasonic Sensor Cones (Left +90° & Right -90°, height 94mm)
            const makeUsConeMesh = (xPos, rotY) => {
                const group = new THREE.Group();
                const coneGeo = new THREE.ConeGeometry(0.16, 0.5, 16, 1, true);
                coneGeo.rotateX(-Math.PI / 2);
                coneGeo.translate(0, 0, -0.25);
                const coneMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.22, wireframe: true });
                const cone = new THREE.Mesh(coneGeo, coneMat);

                const discGeo = new THREE.RingGeometry(0.02, 0.10, 16);
                const discMat = new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.65, side: THREE.DoubleSide });
                const disc = new THREE.Mesh(discGeo, discMat);
                disc.position.z = -0.5;

                group.add(cone);
                group.add(disc);
                group.position.set(xPos, 0.094, 0.0);
                group.rotation.y = rotY;
                return { group, cone, disc };
            };

            const usLObj = makeUsConeMesh(-0.0515, Math.PI / 2);  // Left lateral (+90 deg)
            usLeftCone = usLObj.cone;
            usLeftDisc = usLObj.disc;
            roverMesh.add(usLObj.group);

            const usRObj = makeUsConeMesh(+0.0515, -Math.PI / 2); // Right lateral (-90 deg)
            usRightCone = usRObj.cone;
            usRightDisc = usRObj.disc;
            roverMesh.add(usRObj.group);

            usCone = usLeftCone;
            usDisc = usLeftDisc;

            // 2. 5x VL53L0X ToF Beams (FL, FR, RL, RR, Pan-Tilt)
            const tofGeo = new THREE.CylinderGeometry(0.0035, 0.0035, 0.5, 8);
            tofGeo.rotateX(-Math.PI / 2);
            tofGeo.translate(0, 0, -0.25);

            const createTofRay = (x, y, z, rotY) => {
                const mat = new THREE.MeshBasicMaterial({ color: 0x10b981, transparent: true, opacity: 0.65 });
                const mesh = new THREE.Mesh(tofGeo.clone(), mat);
                mesh.position.set(x, y, z);
                mesh.rotation.y = rotY;
                roverMesh.add(mesh);
                return mesh;
            };

            tofFLRay = createTofRay(-0.0696, 0.094, -0.080, 0.0);                 // FL ToF: 0 deg
            tofFRRay = createTofRay(+0.0696, 0.094, -0.080, 0.0);                 // FR ToF: 0 deg
            tofRLRay = createTofRay(-0.0696, 0.094, +0.080, 3 * Math.PI / 4);     // RL ToF: +135 deg
            tofRRRay = createTofRay(+0.0696, 0.094, +0.080, -3 * Math.PI / 4);    // RR ToF: -135 deg
            tofPTRay = createTofRay(0.0, 0.125, -0.080, 0.0);                     // Pan-Tilt ToF
            tofPTRay.rotation.order = 'YXZ';

            tofLRay = tofFLRay;
            tofRRay = tofRLRay;

            // 3. HLK-LD2402 24GHz Radar ±60° Field of View Cone & Target Indicator
            const radarConeGeo = new THREE.RingGeometry(0.08, 2.0, 32, 1, Math.PI / 2 - Math.PI / 3, 2 * Math.PI / 3);
            radarConeGeo.rotateX(-Math.PI / 2);
            const radarConeMat = new THREE.MeshBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.14, side: THREE.DoubleSide });
            radarConeMesh = new THREE.Mesh(radarConeGeo, radarConeMat);
            radarConeMesh.position.set(0, 0.06, -0.11);
            roverMesh.add(radarConeMesh);

            const radarTargetGeo = new THREE.SphereGeometry(0.045, 16, 16);
            const radarTargetMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
            radarTargetMesh = new THREE.Mesh(radarTargetGeo, radarTargetMat);
            radarTargetMesh.position.set(0, 0.06, -0.6);
            radarTargetMesh.visible = false;
            roverMesh.add(radarTargetMesh);

            // 4. 3D Acoustic Bearing Indicator (Voice DOA Arrow at mast height z=0.16m)
            doaArrow = new THREE.ArrowHelper(
                new THREE.Vector3(0, 0, -1),
                new THREE.Vector3(0, 0.16, 0),
                0.65,
                0x00e5ff,
                0.14,
                0.09
            );
            doaArrow.visible = false;
            roverMesh.add(doaArrow);

            // --- Physical 3D Sensor Hardware Meshes (Mounted on Rover) ---
            const physicalSensorsGroup = new THREE.Group();
            physicalSensorsGroup.name = 'physicalSensorsHardware';

            // Helper: Create a detailed VL53L0X ToF module (Purple GY-530 PCB + black IC + laser lens)
            const createTofModuleMesh = () => {
                const modGroup = new THREE.Group();
                const pcbGeo = new THREE.BoxGeometry(0.013, 0.002, 0.018);
                const pcbMat = new THREE.MeshStandardMaterial({ color: 0x7c3aed, roughness: 0.35, metalness: 0.2 });
                const pcb = new THREE.Mesh(pcbGeo, pcbMat);
                modGroup.add(pcb);

                const icGeo = new THREE.BoxGeometry(0.005, 0.0016, 0.005);
                const icMat = new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.2, metalness: 0.8 });
                const ic = new THREE.Mesh(icGeo, icMat);
                ic.position.y = 0.0012;
                modGroup.add(ic);

                const lensGeo = new THREE.BoxGeometry(0.002, 0.0018, 0.002);
                const lensMat = new THREE.MeshStandardMaterial({ color: 0x10b981, emissive: 0x10b981, emissiveIntensity: 0.8 });
                const lens = new THREE.Mesh(lensGeo, lensMat);
                lens.position.set(0, 0.0013, -0.001);
                modGroup.add(lens);

                const pinsGeo = new THREE.BoxGeometry(0.010, 0.004, 0.0025);
                const pinsMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, metalness: 0.9, roughness: 0.2 });
                const pins = new THREE.Mesh(pinsGeo, pinsMat);
                pins.position.set(0, -0.002, 0.007);
                modGroup.add(pins);
                return modGroup;
            };

            // 1. Mount 4x VL53L0X ToF Modules at corners
            const tofFLMesh = createTofModuleMesh();
            tofFLMesh.position.set(-0.0696, 0.045, -0.080);
            tofFLMesh.rotation.y = 0.0;
            physicalSensorsGroup.add(tofFLMesh);

            const tofFRMesh = createTofModuleMesh();
            tofFRMesh.position.set(+0.0696, 0.045, -0.080);
            tofFRMesh.rotation.y = 0.0;
            physicalSensorsGroup.add(tofFRMesh);

            const tofRLMesh = createTofModuleMesh();
            tofRLMesh.position.set(-0.0696, 0.045, +0.080);
            tofRLMesh.rotation.y = 3 * Math.PI / 4;
            physicalSensorsGroup.add(tofRLMesh);

            const tofRRMesh = createTofModuleMesh();
            tofRRMesh.position.set(+0.0696, 0.045, +0.080);
            tofRRMesh.rotation.y = -3 * Math.PI / 4;
            physicalSensorsGroup.add(tofRRMesh);

            // Helper: Create an HC-SR04 Ultrasonic Sonar Module (Blue PCB + dual silver eye transducers)
            const createUltrasonicModuleMesh = () => {
                const usGroup = new THREE.Group();
                const pcbGeo = new THREE.BoxGeometry(0.045, 0.020, 0.002);
                const pcbMat = new THREE.MeshStandardMaterial({ color: 0x1d4ed8, roughness: 0.4, metalness: 0.1 });
                const pcb = new THREE.Mesh(pcbGeo, pcbMat);
                usGroup.add(pcb);

                const transGeo = new THREE.CylinderGeometry(0.0075, 0.0075, 0.012, 16);
                transGeo.rotateX(Math.PI / 2);
                const transMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, metalness: 0.85, roughness: 0.25 });

                const grillGeo = new THREE.CircleGeometry(0.0062, 16);
                const grillMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.8 });

                const trans1 = new THREE.Mesh(transGeo, transMat);
                trans1.position.set(-0.013, 0.0, 0.006);
                const grill1 = new THREE.Mesh(grillGeo, grillMat);
                grill1.position.set(-0.013, 0.0, 0.0121);
                usGroup.add(trans1);
                usGroup.add(grill1);

                const trans2 = new THREE.Mesh(transGeo, transMat);
                trans2.position.set(0.013, 0.0, 0.006);
                const grill2 = new THREE.Mesh(grillGeo, grillMat);
                grill2.position.set(0.013, 0.0, 0.0121);
                usGroup.add(trans2);
                usGroup.add(grill2);

                const oscGeo = new THREE.BoxGeometry(0.008, 0.003, 0.003);
                const oscMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.9, roughness: 0.1 });
                const osc = new THREE.Mesh(oscGeo, oscMat);
                osc.position.set(0.0, 0.0, 0.0025);
                usGroup.add(osc);
                return usGroup;
            };

            // 2. Mount 2x HC-SR04 Ultrasonic Sonars on Left and Right flanks
            const usLeftMesh = createUltrasonicModuleMesh();
            usLeftMesh.position.set(-0.078, 0.050, 0.0);
            usLeftMesh.rotation.y = -Math.PI / 2;
            physicalSensorsGroup.add(usLeftMesh);

            const usRightMesh = createUltrasonicModuleMesh();
            usRightMesh.position.set(+0.078, 0.050, 0.0);
            usRightMesh.rotation.y = Math.PI / 2;
            physicalSensorsGroup.add(usRightMesh);

            // 3. Pan-Tilt Gimbal Turret (Front Center Deck)
            const gimbalGroup = new THREE.Group();
            gimbalGroup.position.set(0.0, 0.042, -0.065);

            const servoGeo = new THREE.BoxGeometry(0.023, 0.012, 0.022);
            const servoMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.5, metalness: 0.5 });
            const panServo = new THREE.Mesh(servoGeo, servoMat);
            panServo.position.y = 0.006;
            gimbalGroup.add(panServo);

            const hornGeo = new THREE.CylinderGeometry(0.004, 0.004, 0.004, 12);
            const hornMat = new THREE.MeshStandardMaterial({ color: 0xd97706, metalness: 0.9, roughness: 0.2 });
            const horn = new THREE.Mesh(hornGeo, hornMat);
            horn.position.y = 0.014;
            gimbalGroup.add(horn);

            const uFrameGeo = new THREE.BoxGeometry(0.026, 0.024, 0.004);
            const uFrameMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.4 });
            const uFrame = new THREE.Mesh(uFrameGeo, uFrameMat);
            uFrame.position.set(0, 0.026, 0);
            gimbalGroup.add(uFrame);

            const headGeo = new THREE.BoxGeometry(0.025, 0.022, 0.020);
            const headMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.3, metalness: 0.4 });
            const head = new THREE.Mesh(headGeo, headMat);
            head.position.set(0, 0.038, -0.002);

            const camLensGeo = new THREE.CylinderGeometry(0.006, 0.007, 0.008, 16);
            camLensGeo.rotateX(Math.PI / 2);
            const camLensMat = new THREE.MeshStandardMaterial({ color: 0x10b981, roughness: 0.1, metalness: 0.3 });
            const camLens = new THREE.Mesh(camLensGeo, camLensMat);
            camLens.position.set(0, 0, -0.011);
            head.add(camLens);
            gimbalGroup.add(head);

            physicalSensorsGroup.add(gimbalGroup);

            // 4. Onboard Electronics Stack (7SEMI Mux, MPU6050, RP2040, C3, XL4015)
            const muxPcbGeo = new THREE.BoxGeometry(0.032, 0.002, 0.018);
            const muxPcbMat = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.4 });
            const muxPcb = new THREE.Mesh(muxPcbGeo, muxPcbMat);
            muxPcb.position.set(-0.028, 0.040, 0.005);
            const muxChipGeo = new THREE.BoxGeometry(0.010, 0.0018, 0.007);
            const muxChipMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.2 });
            const muxChip = new THREE.Mesh(muxChipGeo, muxChipMat);
            muxChip.position.set(0, 0.0014, 0);
            muxPcb.add(muxChip);
            physicalSensorsGroup.add(muxPcb);

            const imuGeo = new THREE.BoxGeometry(0.018, 0.002, 0.018);
            const imuMat = new THREE.MeshStandardMaterial({ color: 0x0891b2, roughness: 0.3 });
            const imuMesh = new THREE.Mesh(imuGeo, imuMat);
            imuMesh.position.set(0.0, 0.040, 0.005);
            const imuChipGeo = new THREE.BoxGeometry(0.005, 0.0018, 0.005);
            const imuChip = new THREE.Mesh(imuChipGeo, muxChipMat);
            imuChip.position.set(0, 0.0014, 0);
            imuMesh.add(imuChip);
            physicalSensorsGroup.add(imuMesh);

            const rpGeo = new THREE.BoxGeometry(0.024, 0.002, 0.018);
            const rpMat = new THREE.MeshStandardMaterial({ color: 0x18181b, roughness: 0.5 });
            const rpMesh = new THREE.Mesh(rpGeo, rpMat);
            rpMesh.position.set(0.030, 0.040, 0.005);
            const usbGeo = new THREE.BoxGeometry(0.007, 0.003, 0.006);
            const usbMat = new THREE.MeshStandardMaterial({ color: 0xd4d4d8, metalness: 0.9, roughness: 0.2 });
            const usbMesh = new THREE.Mesh(usbGeo, usbMat);
            usbMesh.position.set(0, 0.002, -0.009);
            rpMesh.add(usbMesh);
            physicalSensorsGroup.add(rpMesh);

            const c3Geo = new THREE.BoxGeometry(0.022, 0.002, 0.018);
            const c3Mesh = new THREE.Mesh(c3Geo, rpMat);
            c3Mesh.position.set(0.030, 0.040, 0.035);
            const antGeo = new THREE.BoxGeometry(0.005, 0.0025, 0.003);
            const antMat = new THREE.MeshStandardMaterial({ color: 0xfafafa, roughness: 0.9 });
            const antMesh = new THREE.Mesh(antGeo, antMat);
            antMesh.position.set(0, 0.002, 0.008);
            c3Mesh.add(antMesh);
            physicalSensorsGroup.add(c3Mesh);

            const buckGeo = new THREE.BoxGeometry(0.035, 0.002, 0.020);
            const buckMat = new THREE.MeshStandardMaterial({ color: 0x1e40af, roughness: 0.4 });
            const buckMesh = new THREE.Mesh(buckGeo, buckMat);
            buckMesh.position.set(-0.028, 0.040, 0.035);
            const coilGeo = new THREE.CylinderGeometry(0.005, 0.005, 0.006, 16);
            const coilMat = new THREE.MeshStandardMaterial({ color: 0xb45309, metalness: 0.8, roughness: 0.3 });
            const coilMesh = new THREE.Mesh(coilGeo, coilMat);
            coilMesh.position.set(-0.008, 0.004, 0);
            buckMesh.add(coilMesh);
            const potGeo = new THREE.BoxGeometry(0.006, 0.006, 0.006);
            const potMat = new THREE.MeshStandardMaterial({ color: 0x0284c7 });
            const potMesh = new THREE.Mesh(potGeo, potMat);
            potMesh.position.set(0.008, 0.004, 0);
            buckMesh.add(potMesh);
            physicalSensorsGroup.add(buckMesh);

            roverMesh.add(physicalSensorsGroup);

            // --- Load User's Authentic PBR 3D Rover Model ---
            const loader = new THREE.GLTFLoader();
            statusEl.textContent = 'Loading 3D Rover Twin...';
            let authenticRoverModel = null;

            async function loadRoverModel() {
                if (typeof MeshoptDecoder !== 'undefined' && MeshoptDecoder.ready) {
                    try {
                        await MeshoptDecoder.ready;
                        loader.setMeshoptDecoder(MeshoptDecoder);
                    } catch (e) {
                        console.warn('MeshoptDecoder init fallback:', e);
                    }
                }

                loader.load('/static/rover_model.glb', (gltf) => {
                    authenticRoverModel = gltf.scene;

                    // Align orientation: car length along X -> rotate around Y so front points to North (-Z)
                    authenticRoverModel.rotation.y = -Math.PI / 2;

                    const modelWrapper = new THREE.Group();
                    modelWrapper.add(authenticRoverModel);
                    modelWrapper.updateMatrixWorld(true);

                    // Center bounding box accurately from the rotated model
                    const box = new THREE.Box3().setFromObject(modelWrapper);
                    const center = box.getCenter(new THREE.Vector3());

                    // Adjust position inside wrapper: center on X/Z and place wheel bottoms flush with Y = 0 ground
                    authenticRoverModel.position.x -= center.x;
                    authenticRoverModel.position.z -= center.z;
                    authenticRoverModel.position.y -= box.min.y;

                    authenticRoverModel.traverse((child) => {
                        if (child.isMesh) {
                            child.castShadow = true;
                            child.receiveShadow = true;
                            if (child.material) {
                                child.material.roughness = Math.max(child.material.roughness || 0.45, 0.35);
                                child.material.metalness = Math.min(child.material.metalness || 0.35, 0.7);
                            }
                        }
                    });

                    const proc = roverMesh.getObjectByName('proceduralRoverModel');
                    if (proc) {
                        proc.visible = false;
                    }
                    roverMesh.add(modelWrapper);
                    statusEl.textContent = '3D Digital Twin Active (Real PBR Rover)';
                    statusEl.style.color = '#10b981';
                }, (xhr) => {
                    if (xhr.lengthComputable) {
                        const pct = Math.round((xhr.loaded / xhr.total) * 100);
                        statusEl.textContent = `Loading ${pct}%`;
                    }
                }, (err) => {
                    console.error('GLTF loading error:', err);
                    statusEl.textContent = 'Model Fallback Active';
                    statusEl.style.color = '#f59e0b';
                });
            }
            loadRoverModel();

            // Interactive Simulator State
            let simMode = true; // Interactive 3D Arena Simulator enabled by default
            let simPosX = 0.0, simPosZ = 0.0, simYaw = 0.0, targetSimYaw = 0.0, currentPitchRad = 0.0, currentRollRad = 0.0;
            let lastTelemTime = 0;
            let isAutoDemo = false, autoDemoTime = 0;

            const btnSimMode = document.getElementById('btn-sim-mode');
            if (btnSimMode) {
                btnSimMode.addEventListener('click', () => {
                    simMode = !simMode;
                    btnSimMode.textContent = simMode ? '🎮 Simulator: ACTIVE' : '🎮 Simulator: STANDBY';
                    btnSimMode.style.color = simMode ? '#10b981' : '#94a3b8';
                    btnSimMode.style.borderColor = simMode ? '#10b981' : '#334155';
                    btnSimMode.style.background = simMode ? 'rgba(16, 185, 129, 0.2)' : '#1e293b';
                });
            }

            const btnDemoPatrol = document.getElementById('btn-demo-patrol');
            if (btnDemoPatrol) {
                btnDemoPatrol.addEventListener('click', () => {
                    isAutoDemo = !isAutoDemo;
                    autoDemoTime = 0;
                    btnDemoPatrol.textContent = isAutoDemo ? '⏹ Stop Demo' : '✨ Auto-Demo';
                    btnDemoPatrol.style.color = isAutoDemo ? '#ef4444' : '#a855f7';
                    btnDemoPatrol.style.borderColor = isAutoDemo ? '#ef4444' : '#6b21a8';
                    if (isAutoDemo) simMode = true;
                });
            }

            // Camera Mode Button Toggle
            if (btnCamMode) {
                btnCamMode.addEventListener('click', () => {
                    isChaseCam = !isChaseCam;
                    btnCamMode.textContent = isChaseCam ? '🎥 Chase Cam: ON' : '🎥 Chase Cam: OFF';
                    btnCamMode.style.color = isChaseCam ? '#10b981' : '#38bdf8';
                    btnCamMode.style.borderColor = isChaseCam ? '#10b981' : '#334155';
                });
            }

            if (btnCenterRover) {
                btnCenterRover.addEventListener('click', () => {
                    controls.target.set(pivotGroup.position.x, pivotGroup.position.y + 0.12, pivotGroup.position.z);
                    camera.position.set(pivotGroup.position.x + 1.15, pivotGroup.position.y + 0.85, pivotGroup.position.z + 1.35);
                });
            }

            if (btnClearTrail) {
                btnClearTrail.addEventListener('click', () => {
                    trailCount = 0;
                    trailGeo.setDrawRange(0, 0);
                    trailGeo.attributes.position.needsUpdate = true;
                });
            }

            const btnClearMap = document.getElementById('btn-clear-map');
            if (btnClearMap) {
                btnClearMap.addEventListener('click', () => {
                    occupancyGrid.clear();
                    wallInstancedMesh.count = 0;
                    wallInstancedMesh.instanceMatrix.needsUpdate = true;
                    mapDotGeo.setDrawRange(0, 0);
                    mapDotGeo.attributes.position.needsUpdate = true;
                    mapDotGeo.attributes.color.needsUpdate = true;
                    wallLineGeo.setDrawRange(0, 0);
                    wallLineGeo.attributes.position.needsUpdate = true;
                    const hudMap = document.getElementById('hud-map-stats');
                    if (hudMap) hudMap.innerText = 'MAP: 0 walls';
                });
            }

            // Disengage Chase Cam if user manually interacts with orbit controls
            controls.addEventListener('start', () => {
                if (isChaseCam) {
                    isChaseCam = false;
                    if (btnCamMode) {
                        btnCamMode.textContent = '🎥 Chase Cam: OFF';
                        btnCamMode.style.color = '#38bdf8';
                        btnCamMode.style.borderColor = '#334155';
                    }
                }
            });

            // Render & Simulation Animation Loop
            let lastAnimTime = performance.now();
            function animate3D() {
                requestAnimationFrame(animate3D);
                const now = performance.now();
                const dt = Math.min((now - lastAnimTime) / 1000.0, 0.1);
                lastAnimTime = now;

                // Real-Time Simulator Kinematics Engine
                const timeSinceTelem = now - lastTelemTime;
                if (simMode && timeSinceTelem > 1200) {
                    // Calculate simulated obstacle proximity for 5x ToF + 2x Ultrasonic sensors
                    let simTofFL = 2.0, simTofFR = 2.0, simTofRL = 2.0, simTofRR = 2.0, simTofPT = 2.0;
                    let simUsL = 2.5, simUsR = 2.5;

                    if (typeof arenaObstacles !== 'undefined') {
                        const frontX = -Math.sin(simYaw), frontZ = -Math.cos(simYaw);
                        const rightX = Math.cos(simYaw), rightZ = -Math.sin(simYaw);
                        const rearX = Math.sin(simYaw), rearZ = Math.cos(simYaw);

                        // Ray directions in arena world frame
                        const dirFL = { x: frontX, z: frontZ };
                        const dirFR = { x: frontX, z: frontZ };
                        const dirPT = { x: frontX, z: frontZ };
                        // RL (+135 deg from fwd)
                        const angRL = simYaw + 3 * Math.PI / 4;
                        const dirRL = { x: -Math.sin(angRL), z: -Math.cos(angRL) };
                        // RR (-135 deg from fwd)
                        const angRR = simYaw - 3 * Math.PI / 4;
                        const dirRR = { x: -Math.sin(angRR), z: -Math.cos(angRR) };
                        // Left US (+90 deg)
                        const dirUsL = { x: -rightX, z: -rightZ };
                        // Right US (-90 deg)
                        const dirUsR = { x: rightX, z: rightZ };

                        const checkRay = (origBx, origBz, dir, maxDist, threshold = 0.85) => {
                            let minD = maxDist;
                            const origWorldX = simPosX + origBx * rightX + origBz * frontX;
                            const origWorldZ = simPosZ + origBx * rightZ + origBz * frontZ;
                            for (const obs of arenaObstacles) {
                                const ox = obs.x - origWorldX, oz = obs.z - origWorldZ;
                                const distToCenter = Math.hypot(ox, oz);
                                const surfaceDist = Math.max(0.04, distToCenter - obs.r);
                                const dot = (ox * dir.x + oz * dir.z) / (distToCenter || 1);
                                if (dot > threshold && surfaceDist < minD) {
                                    minD = surfaceDist;
                                }
                            }
                            return minD;
                        };

                        simTofFL = checkRay(-0.0696, 0.080, dirFL, 2.0, 0.88);
                        simTofFR = checkRay(+0.0696, 0.080, dirFR, 2.0, 0.88);
                        simTofPT = checkRay(0.0, 0.080, dirPT, 2.0, 0.88);
                        simTofRL = checkRay(-0.0696, -0.080, dirRL, 2.0, 0.88);
                        simTofRR = checkRay(+0.0696, -0.080, dirRR, 2.0, 0.88);
                        simUsL = checkRay(-0.0515, 0.0, dirUsL, 2.5, 0.78);
                        simUsR = checkRay(+0.0515, 0.0, dirUsR, 2.5, 0.78);
                    }

                    let cmdVx = vx; // forward/back [-1..+1]
                    let cmdVy = vy; // strafe left/right [-1..+1]
                    let cmdVz = vz; // yaw rate [-2..+2]

                    if (activeMode === 7 && Math.abs(vx) < 0.08 && Math.abs(vy) < 0.08 && Math.abs(vz) < 0.08) {
                        // Idle with zero input must give zero motor output
                        cmdVx = 0.0;
                        cmdVy = 0.0;
                        cmdVz = 0.0;
                        statusEl.textContent = 'Semi-Auto (Tank): Idle (Zero Motor Output)';
                    } else if (isAutoDemo) {
                        autoDemoTime += dt;
                        const phase = autoDemoTime % 16.0;
                        if (phase < 3.5) {
                            cmdVx = 0.0; cmdVy = 0.7; cmdVz = 0.0;
                            statusEl.textContent = 'Auto-Demo: Pure Holonomic Strafe Right';
                        } else if (phase < 7.0) {
                            cmdVx = 0.0; cmdVy = -0.7; cmdVz = 0.0;
                            statusEl.textContent = 'Auto-Demo: Pure Holonomic Strafe Left';
                        } else if (phase < 11.0) {
                            cmdVx = 0.6; cmdVy = 0.5; cmdVz = 1.0;
                            statusEl.textContent = 'Auto-Demo: Diagonal Glide + 360 Spin';
                        } else {
                            cmdVx = -0.5; cmdVy = -0.3; cmdVz = -0.6;
                            statusEl.textContent = 'Auto-Demo: Holonomic Return Glide';
                        }
                    }

                    // Universal Multi-Sensor Crash Protection across all modes
                    if (crashProtOn) {
                        if (cmdVx > 0) {
                            const minFwd = Math.min(simTofFL, simTofFR, simTofPT);
                            if (minFwd < 0.18) cmdVx = 0.0;
                            else if (minFwd < 0.45) cmdVx *= (minFwd - 0.18) / (0.45 - 0.18);
                        } else if (cmdVx < 0) {
                            const minRear = Math.min(simTofRL, simTofRR);
                            if (minRear < 0.18) cmdVx = 0.0;
                            else if (minRear < 0.45) cmdVx *= (minRear - 0.18) / (0.45 - 0.18);
                        }
                        if (cmdVy < 0 && simUsL < 0.35) { // Strafe left
                            if (simUsL <= 0.14) cmdVy = 0.0;
                            else cmdVy *= (simUsL - 0.14) / (0.35 - 0.14);
                        } else if (cmdVy > 0 && simUsR < 0.35) { // Strafe right
                            if (simUsR <= 0.14) cmdVy = 0.0;
                            else cmdVy *= (simUsR - 0.14) / (0.35 - 0.14);
                        }
                    }

                    const spdScale = (activeMode === 7 ? 0.35 : (speedCeiling || 0.6)) * 1.5;
                    const cosY = Math.cos(simYaw);
                    const sinY = Math.sin(simYaw);
                    const fwdMps = cmdVx * spdScale;
                    const strafeMps = (activeMode === 3 || activeMode === 7 ? 0 : cmdVy) * spdScale;

                    // Forward is -Z in arena, Strafe right is +X
                    simPosX += (-fwdMps * sinY + strafeMps * cosY) * dt;
                    simPosZ += (-fwdMps * cosY - strafeMps * sinY) * dt;
                    simYaw += cmdVz * 1.6 * dt;

                    // Keep inside arena boundary
                    simPosX = Math.max(-6.5, Math.min(6.5, simPosX));
                    simPosZ = Math.max(-6.5, Math.min(6.5, simPosZ));

                    if (pivotGroup) {
                        pivotGroup.position.set(simPosX, 0, simPosZ);
                        addTrailPoint(simPosX, simPosZ);
                    }
                    if (roverMesh) {
                        roverMesh.rotation.order = 'YXZ';
                        roverMesh.rotation.y = simYaw;
                    }

                    // Update sensor visual cones & beams in Simulator Mode
                    if (typeof updateUsCone === 'function') {
                        updateUsCone(usLeftCone, usLeftDisc, simUsL * 1000);
                        updateUsCone(usRightCone, usRightDisc, simUsR * 1000);
                    }
                    if (typeof updateTofBeam === 'function') {
                        updateTofBeam(tofFLRay, simTofFL * 1000);
                        updateTofBeam(tofFRRay, simTofFR * 1000);
                        updateTofBeam(tofRLRay, simTofRL * 1000);
                        updateTofBeam(tofRRRay, simTofRR * 1000);
                        updateTofBeam(tofPTRay, simTofPT * 1000);
                    }

                    // Update HUD indicators
                    const hdDeg = (((-simYaw * 180 / Math.PI) % 360) + 360) % 360;
                    if (valPosEl) valPosEl.innerText = `X:${simPosX.toFixed(2)} Y:${(-simPosZ).toFixed(2)}m`;
                    if (hudPosEl) hudPosEl.innerText = `X: ${simPosX.toFixed(2)}m Y: ${(-simPosZ).toFixed(2)}m`;
                    if (hudYawEl) hudYawEl.textContent = `Y:${hdDeg.toFixed(1)}° P:0.0° R:0.0°`;
                    if (valRangeEl) valRangeEl.innerText = `FL:${Math.round(simTofFL * 100)} FR:${Math.round(simTofFR * 100)} RL:${Math.round(simTofRL * 100)} RR:${Math.round(simTofRR * 100)} | L:${Math.round(simUsL * 100)} R:${Math.round(simUsR * 100)}cm [SIM]`;
                    const elYaw = document.getElementById('val-yaw');
                    if (elYaw) elYaw.innerText = hdDeg.toFixed(1) + '°';

                    // Update Compass dial needle
                    if (typeof drawCompass === 'function') {
                        drawCompass(hdDeg * Math.PI / 180.0, hdDeg * Math.PI / 180.0);
                    }

                    // Dynamically map walls in simulator mode with all 7 sensors
                    update3DMapFromSensors(simPosX, simPosZ, simYaw, simTofFL * 1000, simTofRL * 1000, simUsL * 1000, {
                        fl: simTofFL * 1000, fr: simTofFR * 1000,
                        rl: simTofRL * 1000, rr: simTofRR * 1000,
                        pt: simTofPT * 1000,
                        usL: simUsL * 1000, usR: simUsR * 1000,
                        panRad: 0.0
                    });
                } else if (timeSinceTelem <= 1200) {
                    // Live Telemetry Heading Tracking with Smooth Shortest-Angle Interpolation
                    let diff = (targetSimYaw - simYaw) % (Math.PI * 2);
                    if (diff < -Math.PI) diff += Math.PI * 2;
                    if (diff > Math.PI) diff -= Math.PI * 2;
                    if (Math.abs(diff) > 2.8) simYaw = targetSimYaw;
                    else simYaw += diff * Math.min(1.0, dt * 18.0);

                    if (roverMesh) {
                        roverMesh.rotation.order = 'YXZ';
                        roverMesh.rotation.y = simYaw;
                        roverMesh.rotation.x = currentPitchRad;
                        roverMesh.rotation.z = currentRollRad;
                    }

                    const hdDeg = (((-simYaw * 180 / Math.PI) % 360) + 360) % 360;
                    const elYaw = document.getElementById('val-yaw');
                    if (elYaw) elYaw.innerText = hdDeg.toFixed(1) + '°';
                    if (hudYawEl) {
                        const pDeg = currentPitchRad * 180.0 / Math.PI;
                        const rDeg = -currentRollRad * 180.0 / Math.PI;
                        hudYawEl.textContent = `Y:${hdDeg.toFixed(1)}° P:${pDeg >= 0 ? '+' : ''}${pDeg.toFixed(1)}° R:${rDeg >= 0 ? '+' : ''}${rDeg.toFixed(1)}°`;
                    }
                    if (typeof drawCompass === 'function') {
                        drawCompass(hdDeg * Math.PI / 180.0, hdDeg * Math.PI / 180.0);
                    }
                }

                // Chase Camera Follow Logic
                if (isChaseCam && pivotGroup && roverMesh) {
                    const roverPos = pivotGroup.position;
                    const yawAngle = roverMesh.rotation.y;
                    const chaseDist = 1.15;
                    const chaseHeight = 0.52;

                    const desiredCamPos = new THREE.Vector3(
                        roverPos.x + Math.sin(yawAngle) * chaseDist,
                        roverPos.y + chaseHeight,
                        roverPos.z + Math.cos(yawAngle) * chaseDist
                    );

                    camera.position.lerp(desiredCamPos, 0.08);
                    controls.target.lerp(new THREE.Vector3(roverPos.x, roverPos.y + 0.12, roverPos.z), 0.12);
                }

                controls.update();
                render3DMapMesh();
                renderer.render(scene, camera);
            }
            animate3D();

            window.addEventListener('resize', () => {
                if (!container3D || !renderer || !camera) return;
                if (container3D.clientWidth > 10 && container3D.clientHeight > 10) {
                camera.aspect = container3D.clientWidth / container3D.clientHeight;
            }
                camera.updateProjectionMatrix();
                renderer.setSize(container3D.clientWidth, container3D.clientHeight);
            });
        }

        // --- Hook Telemetry Update into 3D Rover Digital Twin & Arena Simulator ---
        const origUpdateTelemetryUI = updateTelemetryUI;

        updateTelemetryUI = function(data) {
            origUpdateTelemetryUI(data);

            const posX = Number(data.pos_x !== undefined ? data.pos_x : (data.pos_x_cm ? data.pos_x_cm / 100.0 : 0.0));
            const posY = Number(data.pos_y !== undefined ? data.pos_y : (data.pos_y_cm ? data.pos_y_cm / 100.0 : 0.0));

            // Update DOM telemetry indicators
            if (valPosEl) valPosEl.innerText = `X:${posX.toFixed(2)} Y:${posY.toFixed(2)}m`;
            if (hudPosEl) hudPosEl.innerText = `X: ${posX.toFixed(2)}m Y: ${posY.toFixed(2)}m`;

            // Sync Active Mode
            if (data.mode !== undefined && data.mode !== activeMode) {
                activeMode = Number(data.mode);
                document.querySelectorAll('.btn-mode').forEach((btn) => {
                    const m = parseInt(btn.getAttribute('data-mode') || btn.getAttribute('onclick')?.match(/\d+/)?.[0]);
                    btn.classList.toggle('active', m === activeMode);
                });
                const lbl = document.getElementById('active-mode-label');
                if (lbl) lbl.innerText = modeNames[activeMode] || ("Mode " + activeMode);
            }

            // Update online link badge
            if (data.link_type && statusBadgeEl) {
                statusBadgeEl.className = "badge online";
                statusBadgeEl.innerText = `ONLINE (${data.link_type})`;
            }

            // Update range sensors in header with 5x ToF + 2x Ultrasonic
            const tofFL = Number(data.tof_fl_mm !== undefined ? data.tof_fl_mm : (data.tof ? data.tof[0] : (data.tof_l_mm || 0)));
            const tofFR = Number(data.tof_fr_mm !== undefined ? data.tof_fr_mm : (data.tof ? data.tof[1] : (data.tof_l_mm || 0)));
            const tofRL = Number(data.tof_rl_mm !== undefined ? data.tof_rl_mm : (data.tof ? data.tof[2] : (data.tof_r_mm || 0)));
            const tofRR = Number(data.tof_rr_mm !== undefined ? data.tof_rr_mm : (data.tof ? data.tof[3] : (data.tof_r_mm || 0)));
            const tofPT = Number(data.tof_pt_mm !== undefined ? data.tof_pt_mm : (data.tof ? data.tof[4] : 0));

            const usL = Number(data.us_l_mm !== undefined ? data.us_l_mm : (data.us ? data.us[0] : (data.ultra_mm || 0)));
            const usR = Number(data.us_r_mm !== undefined ? data.us_r_mm : (data.us ? data.us[1] : 0));

            if (valRangeEl) {
                valRangeEl.innerText = `FL:${Math.round(tofFL / 10)} FR:${Math.round(tofFR / 10)} RL:${Math.round(tofRL / 10)} RR:${Math.round(tofRR / 10)} | L:${Math.round(usL / 10)} R:${Math.round(usR / 10)}cm`;
            }

            // Update Autonomous Navigation Engine State Badge (Dashboard + FPV HUD)
            const autoBadgeEl = document.getElementById('autonav-state-badge');
            const autoDescEl = document.getElementById('autonav-state-desc');
            const autoHeadingEl = document.getElementById('autonav-target-heading');
            const fpvAutoBadge = document.getElementById('fpv-autonav-badge');
            const fpvAutoDesc = document.getElementById('fpv-autonav-desc');
            const fpvSensors = document.getElementById('fpv-sensors');
            const fpvHd = document.getElementById('fpv-hd');

            if (data.auto_state_name) {
                const sName = data.auto_state_name;
                const sDesc = data.auto_state_desc || "";
                const sColor = data.auto_state_color || "#00ff88";
                const sHeading = (data.auto_target_heading !== undefined) ? Number(data.auto_target_heading).toFixed(1) : "--";

                if (autoBadgeEl) {
                    autoBadgeEl.innerText = sName;
                    autoBadgeEl.style.color = sColor;
                    autoBadgeEl.style.borderColor = sColor;
                    autoBadgeEl.style.background = sColor + "22";
                }
                if (autoDescEl) autoDescEl.innerText = sDesc;
                if (autoHeadingEl) autoHeadingEl.innerText = `Target Heading: ${sHeading}°`;

                if (fpvAutoBadge) {
                    fpvAutoBadge.innerText = sName;
                    fpvAutoBadge.style.color = sColor;
                    fpvAutoBadge.style.borderColor = sColor;
                    fpvAutoBadge.style.background = sColor + "33";
                }
                if (fpvAutoDesc) fpvAutoDesc.innerText = sDesc;
            }

            if (fpvSensors) {
                fpvSensors.innerText = `FL:${Math.round(tofFL / 10)} FR:${Math.round(tofFR / 10)} RL:${Math.round(tofRL / 10)} RR:${Math.round(tofRR / 10)} | US L:${Math.round(usL / 10)} R:${Math.round(usR / 10)}cm`;
            }
            if (fpvHd) {
                const yDeg = data.yaw_deg !== undefined ? Number(data.yaw_deg).toFixed(1) : (data.hd !== undefined ? Number(data.hd).toFixed(1) : "--");
                fpvHd.innerText = `HD: ${yDeg}°`;
            }

            // Render ROS2 Server Sensory Fusion Path Trail
            if (data.path_trail && Array.isArray(data.path_trail) && serverPathGeo) {
                const count = Math.min(data.path_trail.length, MAX_SERVER_PATH);
                for (let i = 0; i < count; i++) {
                    const pt = data.path_trail[i];
                    const px = Number(pt[0] !== undefined ? pt[0] : pt.x); // North (m)
                    const py = Number(pt[1] !== undefined ? pt[1] : pt.y); // East (m)
                    serverPathPos[i * 3 + 0] = py;  // Three.js East (+X)
                    serverPathPos[i * 3 + 1] = 0.012;
                    serverPathPos[i * 3 + 2] = -px; // Three.js North (-Z)
                }
                serverPathGeo.attributes.position.needsUpdate = true;
                serverPathGeo.setDrawRange(0, count);
            }

            // Render ROS2 Server Sensory Fusion Obstacle Dot Cloud
            if (data.obstacle_dots && Array.isArray(data.obstacle_dots) && serverDotGeo) {
                const count = Math.min(data.obstacle_dots.length, MAX_SERVER_DOTS);
                for (let i = 0; i < count; i++) {
                    const pt = data.obstacle_dots[i];
                    const px = Number(pt[0] !== undefined ? pt[0] : pt.x); // North (m)
                    const py = Number(pt[1] !== undefined ? pt[1] : pt.y); // East (m)
                    serverDotPos[i * 3 + 0] = py;  // Three.js East (+X)
                    serverDotPos[i * 3 + 1] = 0.02;
                    serverDotPos[i * 3 + 2] = -px; // Three.js North (-Z)
                }
                serverDotGeo.attributes.position.needsUpdate = true;
                serverDotGeo.setDrawRange(0, count);
            }

            // 1. Live 3D World Position Translation (Odometry)
            lastTelemTime = performance.now();
            simPosX = posY;  // In Three.js: +X is East (posY)
            simPosZ = -posX; // In Three.js: -Z is North (posX)
            if (pivotGroup) {
                pivotGroup.position.x = simPosX;
                pivotGroup.position.z = simPosZ;

                // Record dynamic trajectory trail
                addTrailPoint(simPosX, simPosZ);
            }

            // 2. Live 3D Orientation & Attitude Rotation
            if (roverMesh) {
                let yDeg = 0.0, pDeg = 0.0, rDeg = 0.0;
                if (data.pitch_deg !== undefined) pDeg = Number(data.pitch_deg);
                else if (data.p !== undefined) pDeg = Number(data.p);

                if (data.roll_deg !== undefined) rDeg = Number(data.roll_deg);
                else if (data.r !== undefined) rDeg = Number(data.r);

                if (data.yaw_deg !== undefined) yDeg = Number(data.yaw_deg);
                else if (data.hd !== undefined) yDeg = Number(data.hd);
                else if (data.yaw !== undefined) yDeg = Number(data.yaw) * 180 / Math.PI;

                targetSimYaw = -yDeg * Math.PI / 180.0;
                currentPitchRad = pDeg * Math.PI / 180.0;
                currentRollRad = -rDeg * Math.PI / 180.0;

                roverMesh.rotation.order = 'YXZ';
                roverMesh.rotation.y = simYaw;
                roverMesh.rotation.x = currentPitchRad;
                roverMesh.rotation.z = currentRollRad;

                // Continuously accumulate real-world 5x ToF + 2x Ultrasonic hits into persistent 3D map
                const panRad = ((pan - 1500) / 500.0) * (Math.PI / 4);
                update3DMapFromSensors(simPosX, simPosZ, targetSimYaw, tofFL, tofRL, usL, {
                    fl: tofFL, fr: tofFR, rl: tofRL, rr: tofRR, pt: tofPT,
                    usL: usL, usR: usR,
                    panRad: panRad
                });

                // Project Live Rover IMU Coordinates onto HUD
                if (hudYawEl) {
                    const dispPitch = -pDeg;
                    let hudStr = `Y:${yDeg.toFixed(1)}° P:${dispPitch >= 0 ? '+' : ''}${dispPitch.toFixed(1)}° R:${rDeg >= 0 ? '+' : ''}${rDeg.toFixed(1)}°`;
                    const a = data.a || data.accel;
                    const g = data.g || data.gyro;
                    if (a && a.length >= 3) {
                        hudStr += ` | A:[${Number(a[0]).toFixed(1)},${Number(a[1]).toFixed(1)},${Number(a[2]).toFixed(1)}]`;
                    }
                    if (g && g.length >= 3) {
                        hudStr += ` | G:[${Number(g[0]).toFixed(2)},${Number(g[1]).toFixed(2)},${Number(g[2]).toFixed(2)}]`;
                    }
                    hudYawEl.textContent = hudStr;
                }
            }

            // 3. Dynamic Obstacle Sensor Visualizations (2x Ultrasonic Cones + 5x ToF Beams)
            const updateUsCone = (cone, disc, distMm) => {
                if (!cone) return;
                const distM = Math.max(0.06, Math.min(2.5, (distMm > 0 ? distMm : 2000) / 1000.0));
                cone.scale.set(distM, distM, distM);
                if (disc) disc.position.z = -distM * 0.5;
                const isWarn = (distMm > 0 && distMm < 350);
                const isCrit = (distMm > 0 && distMm < 180);
                const col = isCrit ? 0xef4444 : (isWarn ? 0xf59e0b : 0x38bdf8);
                cone.material.color.setHex(col);
                if (disc) disc.material.color.setHex(col);
            };
            updateUsCone(usLeftCone, usLeftDisc, usL);
            updateUsCone(usRightCone, usRightDisc, usR);

            const updateTofBeam = (mesh, distMm) => {
                if (!mesh) return;
                const distM = Math.max(0.05, Math.min(1.5, (distMm > 0 ? distMm : 1200) / 1000.0));
                mesh.scale.set(1, 1, distM / 0.5);
                const isWarn = (distMm > 0 && distMm < 250);
                mesh.material.color.setHex(isWarn ? 0xef4444 : 0x10b981);
            };
            updateTofBeam(tofFLRay, tofFL);
            updateTofBeam(tofFRRay, tofFR);
            updateTofBeam(tofRLRay, tofRL);
            updateTofBeam(tofRRRay, tofRR);
            updateTofBeam(tofPTRay, tofPT);

            if (tofPTRay) {
                const panAngleRad = ((pan - 1500) / 500.0) * (Math.PI / 4);
                const tiltAngleRad = -((tilt - 1500) / 500.0) * (Math.PI / 6);
                tofPTRay.rotation.y = panAngleRad;
                tofPTRay.rotation.x = tiltAngleRad;
            }

            // 4. Dynamic Voice DOA & HLK-LD2402 Radar Visualizations
            if (data.doa_deg !== undefined) currentDoaDeg = Number(data.doa_deg);
            if (data.doa_conf !== undefined) currentDoaConf = Number(data.doa_conf);
            if (data.radar_pres !== undefined) currentRadarPres = Boolean(data.radar_pres);
            if (data.radar_mm !== undefined) currentRadarMm = Number(data.radar_mm);
            if (data.voice_state !== undefined) currentVoiceState = String(data.voice_state);

            const valVoice = document.getElementById('val-voice');
            if (valVoice) {
                valVoice.innerText = `${currentDoaDeg >= 0 ? '+' : ''}${currentDoaDeg.toFixed(1)}° (${Math.round(currentDoaConf * 100)}%)`;
                valVoice.style.color = currentDoaConf > 0.35 ? '#00e5ff' : '#94a3b8';
            }
            const valRadar = document.getElementById('val-radar');
            if (valRadar) {
                if (currentRadarPres) {
                    valRadar.innerText = `HUMAN (${(currentRadarMm / 1000).toFixed(2)}m)`;
                    valRadar.style.color = '#ef4444';
                } else {
                    valRadar.innerText = 'CLEAR';
                    valRadar.style.color = '#10b981';
                }
            }

            if (radarTargetMesh && radarConeMesh) {
                if (currentRadarPres) {
                    radarTargetMesh.visible = true;
                    const dM = Math.max(0.15, Math.min(6.0, (currentRadarMm > 0 ? currentRadarMm : 1000) / 1000.0));
                    radarTargetMesh.position.set(0, 0.06, -0.11 - dM);
                    radarConeMesh.material.color.setHex(0xef4444);
                    radarConeMesh.material.opacity = 0.28;
                } else {
                    radarTargetMesh.visible = false;
                    radarConeMesh.material.color.setHex(0xf59e0b);
                    radarConeMesh.material.opacity = 0.12;
                }
            }

            if (doaArrow) {
                if (currentDoaConf > 0.15) {
                    doaArrow.visible = true;
                    const rad = currentDoaDeg * Math.PI / 180.0;
                    doaArrow.setDirection(new THREE.Vector3(-Math.sin(rad), 0, -Math.cos(rad)).normalize());
                    doaArrow.setLength(0.45 + currentDoaConf * 0.45, 0.12, 0.08);
                } else {
                    doaArrow.visible = false;
                }
            }

            // Bind Pi 3B+ 5MP Camera & UART Telemetry
            if (data.pi_cam) {
                updatePiCamTelemetry(data.pi_cam);
            }
        };

        
        let currentCamRes = '1280x720';
        function changeCamResolution(newRes) {
            currentCamRes = newRes;
            console.log('[CAM] Changing resolution to:', newRes);
            const img = document.getElementById('picam-stream-img');
            if (img) {
                img.src = 'http://192.168.0.103:8081/stream?res=' + newRes + '&t=' + Date.now();
            }
            fetch((window.FLEET_CONFIG ? window.FLEET_CONFIG.getMecanumHttpBase() : '') + '/api/pi_cam/resolution?res=' + encodeURIComponent(newRes)).catch(e => console.warn('Res notify error:', e));
        }

        function togglePiCamCard() {
            const body = document.getElementById('picam-body');
            const btn = document.getElementById('picam-collapse-btn');
            if (body) {
                const isHidden = body.style.display === 'none';
                body.style.display = isHidden ? 'flex' : 'none';
                if (btn) btn.innerText = isHidden ? '▼' : '▲';
            }
        }

        // Pi 3B+ Camera Watchdog & Auto-Reconnect
        let piCamLastSeen = 0;
        let piCamLastUartTx = -1;
        let piCamLastFrameSeq = -1;
        let piCamLastAdvanceTime = 0;
        let piCamWasOffline = true;
        let piCamLastReload = 0;
        let piCamReconnectInterval = null;

        function reloadPiCamStreams() {
            const now = Date.now();
            if (now - piCamLastReload < 1900) return;
            piCamLastReload = now;

            const cacheBustUrl = (window.piCamStreamUrl ? window.piCamStreamUrl + '?t=' : 'http://192.168.0.108:8081/stream?t=') + now;
            const img = document.getElementById('picam-stream-img');
            const placeholder = document.getElementById('picam-placeholder');
            if (img) {
                img.style.display = 'block';
                img.src = cacheBustUrl;
            }
            if (placeholder && img && img.naturalWidth > 0) {
                placeholder.style.display = 'none';
            }
            const modal = document.getElementById('fpv-modal');
            if (modal && modal.style.display === 'flex') {
                const fpvImg = document.getElementById('fpv-stream-img');
                if (fpvImg) {
                    fpvImg.style.display = 'block';
                    fpvImg.src = cacheBustUrl;
                }
            }
        }

        let piCamPollBusy = false;
        let piCamPollFails = 0;
        let piCamPrevBlobUrl = null;
        async function piCamPollOnce() {
            if (piCamPollBusy) return;
            piCamPollBusy = true;
            const ctrl = new AbortController();
            const timer = setTimeout(() => ctrl.abort(), 1500);
            try {
                const resp = await fetch((window.FLEET_CONFIG ? window.FLEET_CONFIG.getMecanumHttpBase() : '') + '/api/pi_cam/snapshot?t=' + Date.now(), { signal: ctrl.signal, cache: 'no-store' });
                const blob = await resp.blob();
                if (!resp.ok || blob.size < 500) throw new Error('empty');
                const url = URL.createObjectURL(blob);
                const targets = [document.getElementById('picam-stream-img')];
                const modal = document.getElementById('fpv-modal');
                if (modal && modal.style.display === 'flex') targets.push(document.getElementById('fpv-stream-img'));
                targets.forEach(t => { if (t) { t.style.display = 'block'; t.src = url; } });
                const ph = document.getElementById('picam-placeholder');
                if (ph) ph.style.display = 'none';
                if (piCamPrevBlobUrl) setTimeout(u => URL.revokeObjectURL(u), 500, piCamPrevBlobUrl);
                piCamPrevBlobUrl = url;
                piCamPollFails = 0;
            } catch (e) {
                piCamPollFails++;
                if (piCamPollFails >= 5) {
                    const img = document.getElementById('picam-stream-img');
                    const ph = document.getElementById('picam-placeholder');
                    if (img) img.style.display = 'none';
                    if (ph) ph.style.display = 'flex';
                }
            } finally {
                clearTimeout(timer);
                piCamPollBusy = false;
            }
        }
        setInterval(piCamPollOnce, 80);
        piCamPollOnce();

        function startPiCamAutoReconnect() {
            const img = document.getElementById('picam-stream-img');
            if (img && img.naturalWidth > 0 && !piCamWasOffline) return;

            reloadPiCamStreams();
            if (piCamReconnectInterval) return;
            piCamReconnectInterval = setInterval(() => {
                const img = document.getElementById('picam-stream-img');
                const isLive = img && img.naturalWidth > 0 && img.style.display !== 'none';

                if (isLive && !piCamWasOffline) {
                    clearInterval(piCamReconnectInterval);
                    piCamReconnectInterval = null;
                    const placeholder = document.getElementById('picam-placeholder');
                    if (placeholder) placeholder.style.display = 'none';
                    return;
                }

                if (img && img.naturalWidth > 0 && !piCamWasOffline) return;
                reloadPiCamStreams();
            }, 2000);
        }

        function handlePiCamError(img) {
            if (img && img.naturalWidth > 0 && !piCamWasOffline) return;
            const placeholder = document.getElementById('picam-placeholder');
            if (placeholder && (!img || img.naturalWidth === 0)) placeholder.style.display = 'flex';
            if (img && img.naturalWidth === 0) img.style.display = 'none';
            piCamWasOffline = true;
            startPiCamAutoReconnect();
        }

        function togglePiCamFullscreen(e) {
            if (e) e.stopPropagation();
            const modal = document.getElementById('fpv-modal');
            if (!modal) return;
            const isVisible = modal.style.display === 'flex';
            modal.style.display = isVisible ? 'none' : 'flex';
            const fpvImg = document.getElementById('fpv-stream-img');
            if (!isVisible) {
                if (document.activeElement && document.activeElement.blur) document.activeElement.blur();
                document.body.focus();
                if (fpvImg) {
                    fpvImg.style.display = 'block';
                    piCamPollOnce();
                }
            } else {
                if (fpvImg) fpvImg.removeAttribute('src');
            }
        }

        // Setup image onload handlers
        window.addEventListener('DOMContentLoaded', () => {
            const imgs = [
                document.getElementById('picam-stream-img'),
                document.getElementById('fpv-stream-img')
            ].filter(Boolean);

            imgs.forEach(img => {
                img.onload = () => {
                    if (img.naturalWidth > 0) {
                        img.style.display = 'block';
                        const placeholder = document.getElementById('picam-placeholder');
                        if (placeholder) placeholder.style.display = 'none';
                        if (piCamReconnectInterval && !piCamWasOffline) {
                            clearInterval(piCamReconnectInterval);
                            piCamReconnectInterval = null;
                        }
                    }
                };
            });
        });

        // Background Liveness Watchdog (every 2s)
        setInterval(() => {
            const now = Date.now();
            const img = document.getElementById('picam-stream-img');
            const placeholder = document.getElementById('picam-placeholder');

            // Fallback status check if telemetry was quiet for > 2s
            if (now - piCamLastSeen > 2000) {
                fetch((window.FLEET_CONFIG ? window.FLEET_CONFIG.getMecanumHttpBase() : '') + '/api/pi_cam/status')
                    .then(r => r.ok ? r.json() : null)
                    .then(data => {
                        if (data && Object.keys(data).length > 0) {
                            updatePiCamTelemetry(data);
                        }
                    })
                    .catch(() => {});
            }

            // Confirm feed liveness if decoding frames
            if (img && img.naturalWidth > 0 && img.style.display !== 'none') {
                if (placeholder && !piCamWasOffline) placeholder.style.display = 'none';
            }

            // If supposed to be online but stream has naturalWidth === 0 or failed silently
            if (!piCamWasOffline && img && (img.naturalWidth === 0 || img.style.display === 'none')) {
                startPiCamAutoReconnect();
            }
        }, 2000);

        function updatePiCamTelemetry(cam) {
            if (!cam) return;
            const now = Date.now();
            const gap = piCamLastSeen > 0 ? (now - piCamLastSeen) : 0;
            const isOnline = !!cam.cam_online || (cam.last_seen && (now / 1000 - cam.last_seen < 4.0));

            // Track uart_tx and frame counter progression to detect stalls / recoveries
            let activityAdvanced = false;
            if (cam.uart_tx !== undefined && cam.uart_tx !== null) {
                if (cam.uart_tx !== piCamLastUartTx) {
                    piCamLastUartTx = cam.uart_tx;
                    activityAdvanced = true;
                }
            }
            const frameSeq = cam.frame_seq !== undefined ? cam.frame_seq : (cam.frames !== undefined ? cam.frames : -1);
            if (frameSeq >= 0) {
                if (frameSeq !== piCamLastFrameSeq) {
                    piCamLastFrameSeq = frameSeq;
                    activityAdvanced = true;
                }
            }

            // Check for activity stall recovery (stall > 3s followed by new frames/UART TX)
            const stallGap = piCamLastAdvanceTime > 0 ? (now - piCamLastAdvanceTime) : 0;
            const recoveredAfterStall = (activityAdvanced && stallGap > 3000 && isOnline);
            if (activityAdvanced) {
                piCamLastAdvanceTime = now;
            }

            // Detect recovery after a >3s gap or stall
            const recoveredAfterGap = (gap > 3000 && isOnline);
            const recoveredFromOffline = (piCamWasOffline && isOnline);

            piCamLastSeen = now;
            if (cam.stream_url) {
                window.piCamStreamUrl = cam.stream_url;
            }

            const badge = document.getElementById('picam-badge');
            const dot = document.getElementById('picam-status-dot');
            const placeholder = document.getElementById('picam-placeholder');
            const img = document.getElementById('picam-stream-img');

            if (badge) {
                badge.className = isOnline ? "badge online" : "badge offline";
                badge.innerText = isOnline ? "ONLINE" : "OFFLINE";
            }
            if (dot) {
                dot.style.background = isOnline ? "#10b981" : "#ef4444";
                dot.style.boxShadow = isOnline ? "0 0 8px #10b981" : "0 0 8px #ef4444";
            }

            if (isOnline) {
                if ((recoveredAfterGap || recoveredFromOffline || recoveredAfterStall) && (!img || img.naturalWidth === 0)) {
                    if (img) img.style.display = 'block';
                    if (placeholder) placeholder.style.display = 'none';
                    startPiCamAutoReconnect();
                } else if (img && img.naturalWidth > 0) {
                    img.style.display = 'block';
                    if (placeholder) placeholder.style.display = 'none';
                    if (piCamReconnectInterval) {
                        clearInterval(piCamReconnectInterval);
                        piCamReconnectInterval = null;
                    }
                }
                piCamWasOffline = false;
            } else {
                piCamWasOffline = true;
                if (!img || img.naturalWidth === 0) {
                    if (placeholder) placeholder.style.display = 'flex';
                    if (img) img.style.display = 'none';
                    startPiCamAutoReconnect();
                }
            }

            const elFps = document.getElementById('picam-fps-badge');
            if (elFps && cam.fps !== undefined) elFps.innerText = Number(cam.fps).toFixed(1) + " FPS";

            const elTemp = document.getElementById('picam-temp-badge');
            if (elTemp && cam.cpu_temp_c !== undefined) elTemp.innerText = Number(cam.cpu_temp_c).toFixed(1) + " °C";

            const elHead = document.getElementById('picam-heading-sugg');
            if (elHead && cam.clear_heading_deg !== undefined) elHead.innerText = "Clear: " + Number(cam.clear_heading_deg).toFixed(1) + "°";

            const elCpu = document.getElementById('picam-hw-cpu');
            if (elCpu && cam.cpu_usage !== undefined) elCpu.innerText = Number(cam.cpu_usage).toFixed(1) + "%";

            const elRam = document.getElementById('picam-hw-ram');
            if (elRam && cam.mem_avail_mb !== undefined) elRam.innerText = Math.round(cam.mem_avail_mb) + " MB";

            const elTx = document.getElementById('picam-hw-tx');
            if (elTx && cam.uart_tx !== undefined) elTx.innerText = cam.uart_tx;

            const elRx = document.getElementById('picam-hw-rx');
            if (elRx && cam.uart_rx !== undefined) elRx.innerText = cam.uart_rx;

            function updateSectorBar(barId, valId, distMm) {
                const bar = document.getElementById(barId);
                const val = document.getElementById(valId);
                const d = Math.max(0, Math.min(2000, Number(distMm !== undefined ? distMm : 2000)));
                const pct = Math.round((d / 2000) * 100);
                if (val) val.innerText = d + "mm";
                if (bar) {
                    bar.style.width = pct + "%";
                    if (d < 350) bar.style.backgroundColor = "#ef4444";
                    else if (d < 700) bar.style.backgroundColor = "#f59e0b";
                    else bar.style.backgroundColor = "#10b981";
                }
            }

            updateSectorBar('picam-bar-l', 'picam-bar-l-val', cam.vis_l_mm);
            updateSectorBar('picam-bar-f', 'picam-bar-f-val', cam.vis_f_mm);
            updateSectorBar('picam-bar-r', 'picam-bar-r-val', cam.vis_r_mm);
        }
window.resizeMecanum3d = () => { window.dispatchEvent(new Event('resize')); };
