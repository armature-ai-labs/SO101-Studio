import { Robot3DViewer } from './robot_3d.js';
import { BrowserWebSerial } from './web_serial.js';

const JOINTS = [
  { id: 1, name: "Shoulder Pan (Base)", minDeg: -110, maxDeg: 110, defaultDeg: 0, defaultTicks: 2048 },
  { id: 2, name: "Shoulder Lift (Pitch)", minDeg: -110, maxDeg: 90, defaultDeg: -108, defaultTicks: 820 },
  { id: 3, name: "Elbow Flex (Pitch)", minDeg: -20, maxDeg: 160, defaultDeg: 95, defaultTicks: 3130 },
  { id: 4, name: "Wrist Flex (Pitch)", minDeg: -95, maxDeg: 95, defaultDeg: 70, defaultTicks: 2840 },
  { id: 5, name: "Wrist Roll", minDeg: -160, maxDeg: 160, defaultDeg: 0, defaultTicks: 2048 },
  { id: 6, name: "Gripper Pinch", minDeg: 0, maxDeg: 100, defaultDeg: 0, defaultTicks: 1650 },
];

const DEG_PER_TICK = 360.0 / 4096.0;

function degToTicks(deg) {
  return Math.max(0, Math.min(4095, Math.round(deg / DEG_PER_TICK + 2048)));
}

function ticksToDeg(ticks) {
  return ((ticks - 2048) * DEG_PER_TICK).toFixed(1);
}

class AppState {
  constructor() {
    this.ws = null;
    this.viewer = null;
    this.activeTab = 'tab-calib';
    this.leaderSerial = new BrowserWebSerial('leader');
    this.followerSerial = new BrowserWebSerial('follower');
    
    this.isMirroring = false;
    this.isRecording = false;
    this.actionSteps = [];
    this.selectedActionStep = -1;
    this.isPlayingAction = false;
    this.ikStepSize = 0.005;

    this.followerAngles = [0, -20, 45, 15, 0, 0];
    this.leaderAngles = [0, -20, 45, 15, 0, 0];
    this.calibTargetArm = 'follower';

    // Tuning cache
    this.tuningState = {
      1: { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 },
      2: { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 },
      3: { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 },
      4: { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 },
      5: { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 },
      6: { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 },
    };
  }

  init() {
    const canvas = document.getElementById('canvas3d');
    this.viewer = new Robot3DViewer(canvas);
    window.robotViewer = this.viewer;

    this.setupTabs();
    this.setupCalibrationControls();
    this.setupServoCards();
    this.setupWebsocket();
    this.setupPortScanning();
    this.setupTeleopControls();
    this.setupActionGroup();
    this.setupIKControls();
    this.setupMujocoControls();
    this.setupTuningControls();
    this.setupGlobalControls();
  }

  setupTabs() {
    const tabBtns = document.querySelectorAll('.tab-btn');
    tabBtns.forEach(btn => {
      btn.addEventListener('click', () => {
        const targetTab = btn.getAttribute('data-tab');
        tabBtns.forEach(b => b.classList.remove('active'));
        btn.classList.add('active');

        document.querySelectorAll('.tab-pane').forEach(p => p.classList.remove('active'));
        const pane = document.getElementById(targetTab);
        if (pane) pane.classList.add('active');
        this.activeTab = targetTab;
      });
    });
  }

  setupCalibrationControls() {
    const container = document.getElementById('calib-joints-container');
    if (!container) return;
    container.innerHTML = '';

    JOINTS.forEach(j => {
      const card = document.createElement('div');
      card.className = 'servo-card';
      card.id = `calib-card-${j.id}`;
      card.innerHTML = `
        <div class="servo-card-header">
          <div style="display:flex; align-items:center; gap:8px;">
            <span class="servo-id-badge">ID: ${j.id}</span>
            <span class="servo-name">${j.name}</span>
          </div>
          <div class="servo-metrics">
            <div class="metric-item"><span>Current:</span> <strong id="calib-pos-${j.id}">2048</strong></div>
            <div class="metric-item"><span>Offset:</span> <strong id="calib-off-${j.id}" style="color:var(--accent-amber)">0</strong></div>
          </div>
        </div>
        <div style="margin: 8px 0; font-size:11px; display:flex; justify-content:space-between;">
          <span>Min Limit: <strong id="calib-min-${j.id}" style="color:var(--accent-blue)">--</strong></span>
          <span>Max Limit: <strong id="calib-max-${j.id}" style="color:var(--accent-blue)">--</strong></span>
          <span>Span: <strong id="calib-span-${j.id}">-- ticks</strong></span>
        </div>
        <div style="background:var(--bg-panel); height:8px; border-radius:4px; overflow:hidden; border:1px solid var(--border-color);">
          <div id="calib-bar-${j.id}" style="background:linear-gradient(90deg, var(--accent-blue), var(--accent-green)); width:50%; height:100%; transition:width 0.1s;"></div>
        </div>
      `;
      container.appendChild(card);
    });

    // Zero Calibration Homing
    const btnZero = document.getElementById('btn-zero-calib');
    if (btnZero) {
      btnZero.addEventListener('click', async () => {
        btnZero.disabled = true;
        btnZero.innerText = '🎯 Homing Zero Pose (2048)...';
        try {
          const res = await fetch('/api/calibration/zero', { method: 'POST' });
          const d = await res.json();
          alert(d.message || 'Zero calibration offsets burned to EEPROM successfully!');
        } catch (e) {
          alert('Zero calibration error: ' + e.message);
        } finally {
          btnZero.disabled = false;
          btnZero.innerText = '🎯 Set Mechanical Zero (2048 Ticks)';
        }
      });
    }

    // Range Sweep Start & Stop
    const btnStart = document.getElementById('btn-start-range-sweep');
    const btnStop = document.getElementById('btn-stop-range-sweep');
    if (btnStart && btnStop) {
      btnStart.addEventListener('click', async () => {
        btnStart.disabled = true;
        btnStart.innerText = '🔄 Sweeping (Rotate Joints)...';
        btnStop.disabled = false;
        try {
          await fetch('/api/calibration/range_sweep', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ action: 'start' }),
          });
        } catch (e) {
          console.error(e);
        }
      });

      btnStop.addEventListener('click', async () => {
        btnStop.disabled = true;
        btnStart.disabled = false;
        btnStart.innerText = '🔄 Start Range Sweep';
        try {
          const res = await fetch('/api/calibration/range_sweep', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ action: 'stop' }),
          });
          const d = await res.json();
          alert('Joint limits committed: ' + JSON.stringify(d.ranges));
        } catch (e) {
          console.error(e);
        }
      });
    }

    // Active Arm Selector for Calibration Display
    const btnFollower = document.getElementById('btn-calib-arm-follower');
    const btnLeader = document.getElementById('btn-calib-arm-leader');
    if (btnFollower && btnLeader) {
      btnFollower.addEventListener('click', () => {
        this.calibTargetArm = 'follower';
        btnFollower.className = 'btn-small btn-blue';
        btnLeader.className = 'btn-small btn-outline';
      });
      btnLeader.addEventListener('click', () => {
        this.calibTargetArm = 'leader';
        btnLeader.className = 'btn-small btn-amber';
        btnFollower.className = 'btn-small btn-outline';
      });
    }

    // Save All Calibration
    const btnSave = document.getElementById('btn-save-calib');
    if (btnSave) {
      btnSave.addEventListener('click', async () => {
        btnSave.disabled = true;
        btnSave.innerText = '💾 Committing to EEPROM...';
        try {
          const res = await fetch('/api/calibration/save', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({}),
          });
          const d = await res.json();
          alert(d.message || 'All joint calibrations saved successfully!');
        } catch (e) {
          alert('Save error: ' + e.message);
        } finally {
          btnSave.disabled = false;
          btnSave.innerText = '💾 Save & Commit All Calibration to EEPROM';
        }
      });
    }
  }

  setupServoCards() {
    const container = document.getElementById('servo-container');
    container.innerHTML = '';

    JOINTS.forEach(j => {
      const card = document.createElement('div');
      card.className = 'servo-card';
      card.id = `servo-card-${j.id}`;

      card.innerHTML = `
        <div class="servo-card-header">
          <div style="display:flex; align-items:center; gap:8px;">
            <span class="servo-id-badge">ID: ${j.id}</span>
            <span class="servo-name">${j.name}</span>
          </div>
          <div class="servo-metrics">
            <div class="metric-item"><span>Pos:</span> <strong id="servo-pos-${j.id}">2048</strong></div>
            <div class="metric-item"><span>Ang:</span> <strong id="servo-ang-${j.id}">+0.0°</strong></div>
            <div class="metric-item"><span>Spd:</span> <strong>0</strong></div>
            <div class="metric-item"><span>Acc:</span> <strong>0</strong></div>
          </div>
        </div>
        <div class="servo-slider-row">
          <button class="nudge-btn" data-id="${j.id}" data-delta="-5">-5</button>
          <button class="nudge-btn" data-id="${j.id}" data-delta="-1">-1</button>
          <input type="range" class="servo-slider" id="servo-slider-${j.id}" 
                 min="${j.minDeg}" max="${j.maxDeg}" value="${j.defaultDeg}" step="0.5">
          <button class="nudge-btn" data-id="${j.id}" data-delta="1">+1</button>
          <button class="nudge-btn" data-id="${j.id}" data-delta="5">+5</button>
        </div>
        <div class="servo-footer">
          <span>Range: [${j.minDeg}°, ${j.maxDeg}°]</span>
          <button class="btn-small btn-outline torque-btn" id="torque-btn-${j.id}" data-id="${j.id}">Torque: ON</button>
        </div>
      `;
      container.appendChild(card);

      const slider = card.querySelector(`#servo-slider-${j.id}`);
      slider.addEventListener('input', (e) => {
        const deg = parseFloat(e.target.value);
        this.onUserJointChange(j.id, deg);
      });

      card.querySelectorAll('.nudge-btn').forEach(btn => {
        btn.addEventListener('click', () => {
          const delta = parseFloat(btn.getAttribute('data-delta'));
          const currentDeg = parseFloat(slider.value);
          const nextDeg = Math.max(j.minDeg, Math.min(j.maxDeg, currentDeg + delta));
          slider.value = nextDeg;
          this.onUserJointChange(j.id, nextDeg);
        });
      });

      const torqueBtn = card.querySelector(`#torque-btn-${j.id}`);
      torqueBtn.addEventListener('click', () => {
        const isCurrentOn = torqueBtn.innerText.includes('ON');
        const nextState = !isCurrentOn;
        torqueBtn.innerText = nextState ? 'Torque: ON' : 'Torque: FREE';
        torqueBtn.style.color = nextState ? 'var(--text-main)' : 'var(--accent-amber)';
        this.sendTorqueCommand(j.id, nextState);
      });
    });
  }

  onUserJointChange(jointId, deg) {
    const ticks = degToTicks(deg);
    const posLabel = document.getElementById(`servo-pos-${jointId}`);
    const angLabel = document.getElementById(`servo-ang-${jointId}`);
    if (posLabel) posLabel.innerText = ticks;
    if (angLabel) angLabel.innerText = `${deg >= 0 ? '+' : ''}${deg.toFixed(1)}°`;

    this.followerAngles[jointId - 1] = deg;
    this.viewer.updateArmAngles('follower', this.followerAngles);

    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify({
        action: 'set_joint',
        target: 'follower',
        id: jointId,
        ticks: ticks,
      }));
    }
  }

  sendTorqueCommand(jointId, enable) {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify({
        action: 'set_torque',
        arm: 'follower',
        id: jointId,
        enable: enable,
      }));
    }
  }

  setupWebsocket() {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const wsUrl = `${protocol}//${window.location.host}/ws/telemetry`;
    const statusEl = document.getElementById('ws-status');

    const connect = () => {
      this.ws = new WebSocket(wsUrl);

      this.ws.onopen = () => {
        if (statusEl) {
          statusEl.innerText = 'WebSocket: Connected';
          statusEl.style.color = 'var(--accent-green)';
        }
      };

      this.ws.onmessage = (event) => {
        try {
          const data = JSON.parse(event.data);
          if (data.type === 'telemetry') {
            this.handleTelemetry(data);
          }
        } catch (e) {}
      };

      this.ws.onclose = () => {
        if (statusEl) {
          statusEl.innerText = 'WebSocket: Reconnecting...';
          statusEl.style.color = 'var(--accent-red)';
        }
        setTimeout(connect, 2000);
      };
    };
    connect();
  }

  handleTelemetry(data) {
    this.isMirroring = data.mirroring;
    const latBadge = document.getElementById('latency-badge');
    if (latBadge) latBadge.innerText = `Latency: ${data.latency_ms} ms`;
    const teleopLatVal = document.getElementById('teleop-latency-val');
    if (teleopLatVal) teleopLatVal.innerText = `${data.latency_ms} ms`;

    // Update Connection Status Pills and Toggle Buttons from Telemetry
    const lStatus = document.getElementById('leader-status');
    const lBtn = document.getElementById('btn-connect-leader');
    if (data.leader) {
      if (data.leader.connected) {
        if (lStatus) {
          lStatus.className = 'status-pill status-connected';
          lStatus.innerHTML = `<span class="status-dot"></span><span class="status-text">Leader: Connected</span>`;
        }
        if (lBtn && lBtn.innerText !== 'Connecting...') {
          lBtn.innerText = 'Disconnect';
          lBtn.className = 'btn-small btn-red';
        }
      } else {
        if (lStatus) {
          lStatus.className = 'status-pill status-disconnected';
          lStatus.innerHTML = `<span class="status-dot"></span><span class="status-text">Leader: Disconnected</span>`;
        }
        if (lBtn && lBtn.innerText !== 'Disconnecting...') {
          lBtn.innerText = 'Connect';
          lBtn.className = 'btn-small btn-amber';
        }
      }
    }

    const fStatus = document.getElementById('follower-status');
    const fBtn = document.getElementById('btn-connect-follower');
    if (data.follower) {
      if (data.follower.connected) {
        if (fStatus) {
          fStatus.className = 'status-pill status-connected';
          fStatus.innerHTML = `<span class="status-dot"></span><span class="status-text">Follower: Connected</span>`;
        }
        if (fBtn && fBtn.innerText !== 'Connecting...') {
          fBtn.innerText = 'Disconnect';
          fBtn.className = 'btn-small btn-red';
        }
      } else {
        if (fStatus) {
          fStatus.className = 'status-pill status-disconnected';
          fStatus.innerHTML = `<span class="status-dot"></span><span class="status-text">Follower: Disconnected</span>`;
        }
        if (fBtn && fBtn.innerText !== 'Disconnecting...') {
          fBtn.innerText = 'Connect';
          fBtn.className = 'btn-small btn-blue';
        }
      }
    }

    // Calibration Live Updates
    if (data.calibration) {
      const cal = data.calibration;
      const activeArmPos = (this.calibTargetArm === 'leader')
        ? ((data.leader && data.leader.positions) || {})
        : ((data.follower && data.follower.positions) || {});

      for (let sid = 1; sid <= 6; sid++) {
        let curTicks = activeArmPos[sid];
        if (curTicks === undefined) {
          curTicks = (data.follower && data.follower.positions && data.follower.positions[sid]) ||
                     (data.leader && data.leader.positions && data.leader.positions[sid]) || 2048;
        }

        const curEl = document.getElementById(`calib-pos-${sid}`);
        const offEl = document.getElementById(`calib-off-${sid}`);
        const minEl = document.getElementById(`calib-min-${sid}`);
        const maxEl = document.getElementById(`calib-max-${sid}`);
        const spanEl = document.getElementById(`calib-span-${sid}`);
        const barEl = document.getElementById(`calib-bar-${sid}`);

        if (curEl) curEl.innerText = curTicks;
        if (offEl && cal.zero_offsets) {
          const off = cal.zero_offsets[sid] || 0;
          offEl.innerText = `${off >= 0 ? '+' : ''}${off}`;
        }
        
        const rData = cal.is_sweeping && cal.sweep_data ? cal.sweep_data[sid] : (cal.ranges ? cal.ranges[sid] : null);
        if (rData) {
          const minVal = rData.min !== undefined ? rData.min : curTicks;
          const maxVal = rData.max !== undefined ? rData.max : curTicks;
          if (minEl) minEl.innerText = minVal;
          if (maxEl) maxEl.innerText = maxVal;
          const span = Math.max(0, maxVal - minVal);
          if (spanEl) spanEl.innerText = `${span} ticks`;
          if (barEl) {
            const denom = Math.max(1, span);
            const pct = Math.max(0, Math.min(100, Math.round(((curTicks - minVal) / denom) * 100)));
            barEl.style.width = `${pct}%`;
          }
        }
      }
    }

    // Leader Arm (Amber/Gold Twin)
    if (data.leader && data.leader.positions) {
      const leaderDeg = [];
      for (let sid = 1; sid <= 6; sid++) {
        const ticks = data.leader.positions[sid] || 2048;
        leaderDeg.push(parseFloat(ticksToDeg(ticks)));
      }
      this.leaderAngles = leaderDeg;
      if (data.leader.body_transforms) {
        this.viewer.updateLeaderTransforms(data.leader.body_transforms);
      }
    }

    // Follower Arm (Blue/Cyan Twin)
    if (data.follower && data.follower.positions) {
      const followerDeg = [];
      for (let sid = 1; sid <= 6; sid++) {
        const ticks = data.follower.positions[sid] || 2048;
        const deg = parseFloat(ticksToDeg(ticks));
        followerDeg.push(deg);

        const slider = document.getElementById(`servo-slider-${sid}`);
        const posEl = document.getElementById(`servo-pos-${sid}`);
        const angEl = document.getElementById(`servo-ang-${sid}`);

        if (slider && document.activeElement !== slider) {
          slider.value = deg;
        }
        if (posEl) posEl.innerText = ticks;
        if (angEl) angEl.innerText = `${deg >= 0 ? '+' : ''}${deg.toFixed(1)}°`;
      }
      this.followerAngles = followerDeg;
    }

    // MuJoCo Ground-Truth Physics & Assembly Station
    if (data.mujoco) {
      if (data.mujoco.body_transforms) {
        this.viewer.updateFollowerTransforms(data.mujoco.body_transforms);
      }

      this.viewer.updateAssemblyObjects(
        data.mujoco.cube_pos,
        data.mujoco.target_pos_3d,
        data.mujoco.bin_positions_3d
      );

      const ee = data.mujoco.ee_pos || [0, 0, 0];
      const target = data.mujoco.target_pos || [0, 0, 0];
      
      const eeX = document.getElementById('ee-x');
      const eeY = document.getElementById('ee-y');
      const eeZ = document.getElementById('ee-z');
      if (eeX) eeX.innerText = (ee[0] >= 0 ? '+' : '') + ee[0].toFixed(3);
      if (eeY) eeY.innerText = (ee[1] >= 0 ? '+' : '') + ee[1].toFixed(3);
      if (eeZ) eeZ.innerText = (ee[2] >= 0 ? '+' : '') + ee[2].toFixed(3);

      const hudDist = document.getElementById('hud-dist');
      if (hudDist) hudDist.innerText = data.mujoco.target_distance.toFixed(3);

      this.viewer.setTargetPosition(target[0], target[1], target[2]);

      // RL Multi-task telemetry
      if (data.mujoco.metrics) {
        const m = data.mujoco.metrics;
        const epEl = document.getElementById('m-episode');
        const srEl = document.getElementById('m-success-rate');
        const mseEl = document.getElementById('m-mse');
        const rwdEl = document.getElementById('m-reward');
        const badge = document.getElementById('training-badge');
        const hudTask = document.getElementById('hud-task-name');
        const hudMse = document.getElementById('hud-tracking-mse');

        if (epEl) epEl.innerText = m.episode;
        if (srEl) srEl.innerText = `${m.success_rate} %`;
        if (mseEl) mseEl.innerText = `${m.tracking_mse.toFixed(2)} deg²`;
        if (rwdEl) rwdEl.innerText = m.episode_reward.toFixed(1);
        if (hudTask) hudTask.innerText = m.task.replace('_', ' ').toUpperCase();
        if (hudMse) hudMse.innerText = m.tracking_mse.toFixed(3);

        if (badge) {
          badge.innerText = `Status: ${m.status}`;
          badge.className = `status-pill ${m.status === 'TRAINING' ? 'status-teleop' : ''}`;
        }
      }

      if (data.mujoco.history) {
        this.renderRewardChart(data.mujoco.history);
      }
    }

    const recCount = document.getElementById('teleop-recorded-count');
    if (recCount) recCount.innerText = data.recorded_count || 0;
  }

  renderRewardChart(history) {
    const canvas = document.getElementById('reward-canvas');
    if (!canvas || !history || history.length === 0) return;
    const ctx = canvas.getContext('2d');
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    canvas.width = w;
    canvas.height = h;

    ctx.clearRect(0, 0, w, h);

    const rewards = history.map(h => h.reward);
    const minR = Math.min(...rewards, -30);
    const maxR = Math.max(...rewards, 50);

    ctx.strokeStyle = '#243049';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, h / 2);
    ctx.lineTo(w, h / 2);
    ctx.stroke();

    ctx.strokeStyle = '#f59e0b';
    ctx.lineWidth = 2;
    ctx.beginPath();
    history.forEach((pt, idx) => {
      const x = (idx / (history.length - 1 || 1)) * (w - 20) + 10;
      const normalizedY = (pt.reward - minR) / (maxR - minR || 1);
      const y = h - (normalizedY * (h - 20) + 10);
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  setupPortScanning() {
    const refreshBtn = document.getElementById('btn-refresh-ports');
    const leaderSelect = document.getElementById('leader-port-select');
    const followerSelect = document.getElementById('follower-port-select');

    const scan = async () => {
      try {
        const res = await fetch('/api/ports');
        const data = await res.json();
        if (data.ports) {
          [leaderSelect, followerSelect].forEach((sel, idx) => {
            const current = sel.value;
            sel.innerHTML = '';
            if (data.ports.length === 0) {
              sel.innerHTML = '<option value="">No physical USB ports detected</option>';
            } else {
              data.ports.forEach(p => {
                const opt = document.createElement('option');
                opt.value = p.device;
                opt.innerText = `${p.device} (${p.description || 'USB Serial'})`;
                sel.appendChild(opt);
              });
              if (!current && data.ports[idx]) {
                sel.value = data.ports[idx].device;
              } else if (current) {
                sel.value = current;
              }
            }
          });
        }
      } catch (e) {}
    };

    if (refreshBtn) refreshBtn.addEventListener('click', scan);
    scan();

    const toggleArmConnection = async (armType, selectEl, statusElId, buttonEl) => {
      const armKey = armType.toLowerCase();
      const isCurrentlyConnected = buttonEl.innerText.trim() === 'Disconnect';
      const status = document.getElementById(statusElId);

      if (isCurrentlyConnected) {
        // Disconnect
        buttonEl.disabled = true;
        buttonEl.innerText = 'Disconnecting...';
        try {
          const res = await fetch('/api/disconnect', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ arm: armKey }),
          });
          const d = await res.json();
          if (status) {
            status.innerHTML = `<span class="status-dot"></span><span class="status-text">${armType}: Disconnected</span>`;
            status.className = 'status-pill status-disconnected';
          }
          buttonEl.innerText = 'Connect';
          buttonEl.className = armKey === 'leader' ? 'btn-small btn-amber' : 'btn-small btn-blue';
        } catch (e) {
          console.error(e);
        } finally {
          buttonEl.disabled = false;
        }
      } else {
        // Connect
        const port = selectEl.value;
        if (!port) {
          alert(`Please select a physical USB port for ${armType}!`);
          return;
        }
        buttonEl.disabled = true;
        buttonEl.innerText = 'Connecting...';
        if (status) {
          status.innerHTML = `<span class="status-dot"></span><span class="status-text">${armType}: Connecting...</span>`;
        }
        try {
          const res = await fetch('/api/connect', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ arm: armKey, port: port, baudrate: 1000000 }),
          });
          const d = await res.json();
          if (status) {
            if (d.success) {
              status.innerHTML = `<span class="status-dot"></span><span class="status-text">${armType}: Connected</span>`;
              status.className = 'status-pill status-connected';
              buttonEl.innerText = 'Disconnect';
              buttonEl.className = 'btn-small btn-red';
            } else {
              status.innerHTML = `<span class="status-dot"></span><span class="status-text">${armType}: Failed</span>`;
              status.className = 'status-pill status-disconnected';
              buttonEl.innerText = 'Connect';
              buttonEl.className = armKey === 'leader' ? 'btn-small btn-amber' : 'btn-small btn-blue';
              alert(d.message || `Failed to connect ${armType}`);
            }
          }
        } catch (e) {
          if (status) {
            status.innerHTML = `<span class="status-dot"></span><span class="status-text">${armType}: Error</span>`;
            status.className = 'status-pill status-disconnected';
          }
          buttonEl.innerText = 'Connect';
          buttonEl.className = armKey === 'leader' ? 'btn-small btn-amber' : 'btn-small btn-blue';
        } finally {
          buttonEl.disabled = false;
        }
      }
    };

    const leaderBtn = document.getElementById('btn-connect-leader');
    const followerBtn = document.getElementById('btn-connect-follower');

    leaderBtn.addEventListener('click', () => {
      toggleArmConnection('Leader', leaderSelect, 'leader-status', leaderBtn);
    });

    followerBtn.addEventListener('click', () => {
      toggleArmConnection('Follower', followerSelect, 'follower-status', followerBtn);
    });

    // Auto-Detect Wizard
    const autoDetectBtn = document.getElementById('btn-auto-detect');
    if (autoDetectBtn) {
      autoDetectBtn.addEventListener('click', async () => {
        autoDetectBtn.innerText = 'Wiggle Leader Arm (3s)...';
        autoDetectBtn.style.background = 'var(--accent-red)';
        try {
          const res = await fetch('/api/hardware/auto_identify', { method: 'POST' });
          const d = await res.json();
          alert(d.message || 'Auto-detection complete!');
          scan();
        } catch (e) {
          alert('Auto-detection error: ' + e.message);
        } finally {
          autoDetectBtn.innerText = '🔍 Auto-Detect Arms';
          autoDetectBtn.style.background = 'var(--accent-amber)';
        }
      });
    }
  }

  setupTeleopControls() {
    const toggleMirror = async () => {
      const res = await fetch('/api/teleoperation/toggle', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({}),
      });
      const data = await res.json();
      this.isMirroring = data.mirroring;
      this.updateMirrorButtons();
    };

    const mirrorBtn1 = document.getElementById('btn-toggle-mirror');
    const mirrorBtn2 = document.getElementById('btn-big-mirror');
    if (mirrorBtn1) mirrorBtn1.addEventListener('click', toggleMirror);
    if (mirrorBtn2) mirrorBtn2.addEventListener('click', toggleMirror);

    const recBtn = document.getElementById('btn-record-trajectory');
    if (recBtn) {
      recBtn.addEventListener('click', async () => {
        this.isRecording = !this.isRecording;
        await fetch('/api/trajectory/record', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ action: this.isRecording ? 'start' : 'stop' }),
        });
        recBtn.innerText = this.isRecording ? '⏹ Stop Recording' : '⏺ Record Demonstration';
        recBtn.className = this.isRecording ? 'btn-small btn-red' : 'btn-small btn-outline';
      });
    }

    const exportBtn = document.getElementById('btn-export-lerobot');
    if (exportBtn) {
      exportBtn.addEventListener('click', async () => {
        const res = await fetch('/api/trajectory/data');
        const data = await res.json();
        const blob = new Blob([JSON.stringify(data.trajectory, null, 2)], { type: 'application/json' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = `lerobot_so101_trajectory_${Date.now()}.json`;
        a.click();
      });
    }
  }

  updateMirrorButtons() {
    const b1 = document.getElementById('btn-toggle-mirror');
    const b2 = document.getElementById('btn-big-mirror');
    if (this.isMirroring) {
      if (b1) {
        b1.innerText = '⏹ Disable Mirror Mode';
        b1.className = 'btn-small btn-amber';
      }
      if (b2) {
        b2.innerText = '⏹ Stop Teleoperation';
        b2.className = 'btn-small btn-amber';
      }
    } else {
      if (b1) {
        b1.innerText = '⚡ Enable Mirror (Leader ➔ Follower)';
        b1.className = 'btn-small btn-outline';
      }
      if (b2) {
        b2.innerText = '▶ Start Live Teleoperation';
        b2.className = 'btn-small btn-amber';
      }
    }
  }

  setupIKControls() {
    // Send coordinate button
    document.getElementById('btn-send-ik-coord').addEventListener('click', async () => {
      const x = parseFloat(document.getElementById('ik-in-x').value);
      const y = parseFloat(document.getElementById('ik-in-y').value);
      const z = parseFloat(document.getElementById('ik-in-z').value);

      const res = await fetch('/api/ik/solve', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ x, y, z }),
      });
      const data = await res.json();
      if (data.angles) {
        data.angles.forEach((deg, idx) => {
          this.onUserJointChange(idx + 1, deg);
        });
      }
    });

    // Cartesian jogging
    document.querySelectorAll('.ik-jog-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        const axis = btn.getAttribute('data-axis');
        const dir = parseFloat(btn.getAttribute('data-dir'));
        const delta = dir * this.ikStepSize;

        if (axis === 'x') {
          this.followerAngles[0] += delta * 150.0;
        } else if (axis === 'y') {
          this.followerAngles[1] += delta * 120.0;
          this.followerAngles[2] += delta * 140.0;
        } else if (axis === 'z') {
          this.followerAngles[1] -= delta * 160.0;
          this.followerAngles[2] += delta * 100.0;
          this.followerAngles[3] -= delta * 60.0;
        }

        JOINTS.forEach((j, i) => {
          this.followerAngles[i] = Math.max(j.minDeg, Math.min(j.maxDeg, this.followerAngles[i]));
          const slider = document.getElementById(`servo-slider-${j.id}`);
          if (slider) slider.value = this.followerAngles[i];
          this.onUserJointChange(j.id, this.followerAngles[i]);
        });
      });
    });

    document.querySelectorAll('.step-size-btn').forEach(btn => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.step-size-btn').forEach(b => b.classList.remove('active'));
        btn.classList.add('active');
        this.ikStepSize = parseFloat(btn.getAttribute('data-step'));
      });
    });

    const gripSlider = document.getElementById('ik-gripper-slider');
    const gripVal = document.getElementById('ik-gripper-val');
    if (gripSlider) {
      gripSlider.addEventListener('input', (e) => {
        const val = parseFloat(e.target.value);
        if (gripVal) gripVal.innerText = `${val}°`;
        this.onUserJointChange(6, val);
      });
    }
  }

  setupActionGroup() {
    const addBtn = document.getElementById('btn-add-action-step');
    if (addBtn) {
      addBtn.addEventListener('click', () => {
        const step = {
          step: this.actionSteps.length + 1,
          angles: [...this.followerAngles],
          timeMs: 1000,
        };
        this.actionSteps.push(step);
        this.renderActionTable();
      });
    }

    document.getElementById('btn-clear-action-group').addEventListener('click', () => {
      this.actionSteps = [];
      this.renderActionTable();
    });

    document.getElementById('btn-play-action-group').addEventListener('click', () => {
      this.runActionSequence();
    });

    document.getElementById('btn-save-action-group').addEventListener('click', () => {
      const blob = new Blob([JSON.stringify(this.actionSteps, null, 2)], { type: 'application/json' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = `so101_action_group_${Date.now()}.json`;
      a.click();
    });

    const loadInput = document.getElementById('input-load-action');
    if (loadInput) {
      loadInput.addEventListener('change', (e) => {
        const file = e.target.files[0];
        if (!file) return;
        const reader = new FileReader();
        reader.onload = (evt) => {
          try {
            this.actionSteps = JSON.parse(evt.target.result);
            this.renderActionTable();
          } catch (err) {
            alert('Invalid Action Group JSON file');
          }
        };
        reader.readAsText(file);
      });
    }
  }

  renderActionTable() {
    const tbody = document.getElementById('action-steps-body');
    if (!tbody) return;
    tbody.innerHTML = '';

    this.actionSteps.forEach((st, idx) => {
      const tr = document.createElement('tr');
      if (this.selectedActionStep === idx) tr.classList.add('selected');

      tr.innerHTML = `
        <td><strong>${idx + 1}</strong></td>
        <td>${st.angles[0].toFixed(1)}°</td>
        <td>${st.angles[1].toFixed(1)}°</td>
        <td>${st.angles[2].toFixed(1)}°</td>
        <td>${st.angles[3].toFixed(1)}°</td>
        <td>${st.angles[4].toFixed(1)}°</td>
        <td>${st.angles[5].toFixed(1)}°</td>
        <td>${st.timeMs}ms</td>
        <td><button class="btn-small btn-outline del-step-btn" data-idx="${idx}">✕</button></td>
      `;

      tr.addEventListener('click', (e) => {
        if (e.target.classList.contains('del-step-btn')) {
          this.actionSteps.splice(idx, 1);
          this.renderActionTable();
          return;
        }
        this.selectedActionStep = idx;
        this.renderActionTable();
        st.angles.forEach((deg, jidx) => {
          this.onUserJointChange(jidx + 1, deg);
        });
      });

      tbody.appendChild(tr);
    });
  }

  async runActionSequence() {
    if (this.actionSteps.length === 0 || this.isPlayingAction) return;
    this.isPlayingAction = true;

    for (let i = 0; i < this.actionSteps.length; i++) {
      if (!this.isPlayingAction) break;
      this.selectedActionStep = i;
      this.renderActionTable();
      const step = this.actionSteps[i];

      step.angles.forEach((deg, jidx) => {
        this.onUserJointChange(jidx + 1, deg);
      });

      await new Promise(r => setTimeout(r, step.timeMs || 1000));
    }
    this.isPlayingAction = false;
  }

  setupMujocoControls() {
    // Task Selector
    const taskSelect = document.getElementById('rl-task-select');
    if (taskSelect) {
      taskSelect.addEventListener('change', async (e) => {
        await fetch('/api/rl/task', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ task: e.target.value }),
        });
      });
    }

    document.getElementById('btn-start-train').addEventListener('click', async () => {
      await fetch('/api/rl/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'start' }),
      });
    });

    document.getElementById('btn-stop-train').addEventListener('click', async () => {
      await fetch('/api/rl/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'stop' }),
      });
    });

    document.getElementById('btn-reset-train').addEventListener('click', async () => {
      await fetch('/api/rl/control', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action: 'reset' }),
      });
    });
  }

  setupTuningControls() {
    const servoSelect = document.getElementById('tuning-servo-select');
    const pSlider = document.getElementById('tune-p');
    const dSlider = document.getElementById('tune-d');
    const iSlider = document.getElementById('tune-i');
    const pVal = document.getElementById('tune-p-val');
    const dVal = document.getElementById('tune-d-val');
    const iVal = document.getElementById('tune-i-val');
    const overloadIn = document.getElementById('tune-overload-limit');
    const trigIn = document.getElementById('tune-trigger-time');
    const maxTIn = document.getElementById('tune-max-torque');
    const offsetIn = document.getElementById('tune-offset');

    const updateInputs = (sid) => {
      const t = this.tuningState[sid] || { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 };
      pSlider.value = t.p;
      dSlider.value = t.d;
      iSlider.value = t.i;
      pVal.innerText = t.p;
      dVal.innerText = t.d;
      iVal.innerText = t.i;
      overloadIn.value = t.overload_limit;
      maxTIn.value = t.max_torque;
      offsetIn.value = t.offset;
    };

    if (servoSelect) {
      servoSelect.addEventListener('change', (e) => {
        updateInputs(parseInt(e.target.value));
      });
    }

    [pSlider, dSlider, iSlider].forEach(s => {
      s.addEventListener('input', () => {
        pVal.innerText = pSlider.value;
        dVal.innerText = dSlider.value;
        iVal.innerText = iSlider.value;
      });
    });

    document.getElementById('btn-apply-tuning').addEventListener('click', async () => {
      const sid = parseInt(servoSelect.value);
      const payload = {
        id: sid,
        p: parseInt(pSlider.value),
        d: parseInt(dSlider.value),
        i: parseInt(iSlider.value),
        overload_limit: parseInt(overloadIn.value),
        trigger_time: parseInt(trigIn.value),
        max_torque: parseInt(maxTIn.value),
        offset: parseInt(offsetIn.value),
      };

      this.tuningState[sid] = payload;
      const res = await fetch('/api/tuning/update', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      const data = await res.json();
      if (data.success) {
        alert(`Servo ID ${sid} tuning synchronized to MuJoCo & Feetech EEPROM!`);
      }
    });
  }

  setupGlobalControls() {
    document.getElementById('btn-home-all').addEventListener('click', () => {
      JOINTS.forEach(j => {
        const slider = document.getElementById(`servo-slider-${j.id}`);
        if (slider) slider.value = j.defaultDeg;
        this.onUserJointChange(j.id, j.defaultDeg);
      });
      if (this.ws && this.ws.readyState === WebSocket.OPEN) {
        this.ws.send(JSON.stringify({
          cmd: "set_all_positions",
          arm: "both",
          positions: { 1: 2048, 2: 820, 3: 3130, 4: 2840, 5: 2048, 6: 1650 }
        }));
      }
    });

    document.getElementById('btn-estop').addEventListener('click', () => {
      if (this.ws && this.ws.readyState === WebSocket.OPEN) {
        this.ws.send(JSON.stringify({
          action: 'set_torque',
          arm: 'both',
          id: 'all',
          enable: false,
        }));
      }
      alert('EMERGENCY STOP: Torques released on all arms.');
    });

    document.getElementById('btn-torque-all-on').addEventListener('click', () => {
      this.sendTorqueCommand('all', true);
    });

    document.getElementById('btn-torque-all-off').addEventListener('click', () => {
      this.sendTorqueCommand('all', false);
    });
  }
}

window.addEventListener('DOMContentLoaded', () => {
  const app = new AppState();
  app.init();
});
