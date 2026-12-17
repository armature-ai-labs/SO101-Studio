import { Robot3DViewer, armKey } from './robot_3d.js';
import { BrowserWebSerial } from './web_serial.js';
import { PAIR_LABELS, PAIRS_LEFT_TO_RIGHT, pairName } from './pairs.js';
import { JOINTS, DEG_PER_TICK } from './joints.js';
import { ASSIGNMENT_CHANGED_EVENT, fetchAssignment, roleFor, roleHolding, sameBoard, shortBoard } from './assignment.js';
import { PiperStudioController } from './piper_ui.js';

function degToTicks(deg) {
  return Math.max(0, Math.min(4095, Math.round(deg / DEG_PER_TICK + 2048)));
}

function ticksToDeg(ticks) {
  return ((ticks - 2048) * DEG_PER_TICK).toFixed(1);
}

// Two leader->follower pairs. Pair A owns the page's original ids; pair B's row is a runtime clone with '-b' ids.
const PAIRS = ['A', 'B'];
const PAIR_ID_SUFFIX = { A: '', B: '-b' };
const PAIR_B_EXPANDED_KEY = 'so101.pairB.expanded';
const ESTOP_FAULT = 'E-stop pressed';
const CHECK_ICON = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M20 6 9 17l-5-5"/></svg>';
const CROSS_ICON = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M18 6 6 18M6 6l12 12"/></svg>';
const ALERT_ICON = '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="m21.73 18-8-14a2 2 0 0 0-3.48 0l-8 14A2 2 0 0 0 4 21h16a2 2 0 0 0 1.73-3"/><path d="M12 9v4"/><path d="M12 17h.01"/></svg>';
// Align guide wording per joint motion; `word` comes from Robot3DViewer.leaderTurnWord.
const TURN_PHRASES = {
  pan: (joint, word) => `turn the leader's base to its ${word}`,
  pitch: (joint, word) => `move the leader's ${joint.link} ${word}`,
  roll: (joint, word) => `twist the leader's gripper ${word} (seen from the wrist)`,
  grip: (joint, word) => `${word} the leader's gripper`,
};

function pairEl(id, pair) {
  return document.getElementById(id + PAIR_ID_SUFFIX[pair]);
}

function setShown(el, shown) {
  if (el) el.style.display = shown ? '' : 'none';
}

function defaultTuning() {
  const t = {};
  JOINTS.forEach(j => { t[j.id] = { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 }; });
  return t;
}

// Stands in for Robot3DViewer when WebGL can't start: every property and call is a harmless no-op.
function inertViewer() {
  const inert = new Proxy(function inert() {}, {
    get: (_t, key) => (key === Symbol.toPrimitive ? () => '' : key === 'then' ? undefined : inert),
    apply: () => inert,
  });
  return inert;
}

function showViewerUnavailable(canvas) {
  const note = document.createElement('p');
  note.className = 'viewer-unavailable';
  note.setAttribute('role', 'status');
  note.textContent = '3D view unavailable: this computer could not start WebGL. Every control, E-STOP included, still works.';
  canvas?.parentElement?.append(note);
}

class AppState {
  constructor() {
    this.ws = null;
    this.viewer = null;
    this.profile = 'so101';
    this.piperUi = new PiperStudioController(this);
    this.activeTab = 'tab-calib';
    this.leaderSerial = new BrowserWebSerial('leader');
    this.followerSerial = new BrowserWebSerial('follower');
    
    this.pair = 'A';   // the pair every tab acts on, except MuJoCo, which is always pair A
    this.mirroring = { A: false, B: false };
    this.recording = { A: false, B: false };
    this.pairBExpanded = localStorage.getItem(PAIR_B_EXPANDED_KEY) === 'yes';
    this.actionSteps = [];
    this.selectedActionStep = -1;
    this.isPlayingAction = false;
    this.ikStepSize = 0.005;

    this.followerAngles = [0, -20, 45, 15, 0, 0];
    this.calibTargetArm = 'follower';

    // Tuning cache per pair
    this.tuningState = { A: defaultTuning(), B: defaultTuning() };
  }

  init() {
    const canvas = document.getElementById('canvas3d');
    try {
      this.viewer = new Robot3DViewer(canvas);
    } catch (e) {
      // No WebGL (GPU driver, VM, remote desktop): lose the 3D view, never the controls. Without this the
      // throw ended init() here, so E-STOP, connect and every tab below were left with no handlers.
      console.warn('3D view unavailable, Studio runs without it:', e);
      this.viewer = inertViewer();
      showViewerUnavailable(canvas);
    }
    window.robotViewer = this.viewer;

    this.setupTabs();
    this.piperUi.ensureUI();
    this.setupPairRows();
    this.setupPairSelector();
    this.setupProfileSwitch();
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
    this.setupJointHints();
    this.setupAlignGuides();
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

  // Pair B's connection row: pair A's row cloned with every id suffixed '-b'. It starts collapsed behind
  // "Add arm pair" and stays expanded while either of its arms is connected.
  setupPairRows() {
    const rowA = document.querySelector('.connection-bar');
    if (!rowA) return;
    const rowB = rowA.cloneNode(true);
    rowB.querySelectorAll('#btn-refresh-ports, #btn-auto-detect').forEach(el => el.remove());   // one Rescan fills every row
    rowB.querySelectorAll('[id]').forEach(el => { el.id += PAIR_ID_SUFFIX.B; });
    rowB.setAttribute('aria-label', `${PAIR_LABELS.B.long} pair`);
    for (const [pair, row] of [['A', rowA], ['B', rowB]]) {
      row.querySelector('.label-leader').textContent = `${PAIR_LABELS[pair].long} leader`;
      row.querySelector('.label-follower').textContent = `${PAIR_LABELS[pair].long} follower`;
    }

    this.addPairBtn = document.createElement('button');
    this.addPairBtn.id = 'btn-add-pair-b';
    this.addPairBtn.className = 'btn-small btn-outline';
    this.addPairBtn.textContent = 'Add arm pair';
    this.addPairBtn.title = `Show the ${pairName('B')}`;
    this.addPairBtn.addEventListener('click', () => this.setPairBExpanded(true));
    rowA.append(this.addPairBtn);

    this.hidePairBtn = document.createElement('button');
    this.hidePairBtn.id = 'btn-hide-pair-b';
    this.hidePairBtn.className = 'btn-small btn-outline';
    this.hidePairBtn.textContent = 'Hide';
    this.hidePairBtn.addEventListener('click', () => this.setPairBExpanded(false));
    rowB.append(this.hidePairBtn);

    rowA.after(rowB);
    this.pairRowB = rowB;
    this.setPairBExpanded(this.pairBExpanded);
  }

  setPairBExpanded(expanded) {
    this.pairBExpanded = expanded;
    localStorage.setItem(PAIR_B_EXPANDED_KEY, expanded ? 'yes' : 'no');
    setShown(this.pairRowB, expanded);
    setShown(this.addPairBtn, !expanded);
  }

  setupPairSelector() {
    const sidebar = document.querySelector('.sidebar-panel');
    if (!sidebar) return;
    const bar = document.createElement('div');
    bar.className = 'row row-between';
    bar.innerHTML = '<span class="field-label">Tabs control</span><div class="row row-tight" role="group" aria-label="Arm pair the tabs control"></div>';
    const group = bar.querySelector('[role="group"]');
    this.pairButtons = {};
    for (const pair of PAIRS_LEFT_TO_RIGHT) {
      const btn = document.createElement('button');
      btn.id = `btn-select-pair-${pair.toLowerCase()}`;
      btn.textContent = PAIR_LABELS[pair].long;
      btn.addEventListener('click', () => this.selectPair(pair));
      group.append(btn);
      this.pairButtons[pair] = btn;
    }
    sidebar.prepend(bar);
    this.pairSelectorBar = bar;
    this.selectPair(this.pair);
  }

  setupProfileSwitch() {
    const select = document.getElementById('hardware-profile-select');
    const requestProfile = async (profile) => {
      try {
        const res = await fetch('/api/profile', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ profile }),
        });
        const data = await res.json();
        if (data.success) {
          this.applyProfile(data.profile);
          this.rescanPorts?.();
        }
      } catch (e) {
        console.warn('Profile switch failed', e);
      }
    };
    select?.addEventListener('change', () => requestProfile(select.value));
    window.addEventListener('studio:profile-requested', (e) => requestProfile(e.detail.profile));
    fetch('/api/profile')
      .then(res => res.json())
      .then(data => {
        if (data.profile) this.applyProfile(data.profile);
      })
      .catch(() => {});
  }

  applyProfile(profile) {
    const isPiper = profile === 'piper_7dof';
    this.profile = isPiper ? 'piper_7dof' : 'so101';
    const select = document.getElementById('hardware-profile-select');
    if (select && select.value !== this.profile) select.value = this.profile;

    document.querySelectorAll('.so101-only').forEach(el => { el.hidden = isPiper; });
    document.querySelectorAll('.piper-only').forEach(el => { el.hidden = !isPiper; });
    this.viewer?.setProfile?.(this.profile);

    const rowA = document.querySelector('.connection-bar');
    if (isPiper) {
      setShown(this.pairRowB, false);
      setShown(this.addPairBtn, false);
      if (this.pairSelectorBar) this.pairSelectorBar.hidden = true;
      if (rowA) {
        rowA.querySelector('.label-leader').textContent = '7-DOF';
        rowA.querySelector('.label-follower').textContent = 'Piper';
      }
      document.getElementById('leader-assign-chip')?.setAttribute('hidden', '');
      document.getElementById('follower-assign-chip')?.setAttribute('hidden', '');
    } else {
      if (this.pairSelectorBar) this.pairSelectorBar.hidden = false;
      this.setPairBExpanded(this.pairBExpanded);
      if (rowA) {
        rowA.querySelector('.label-leader').textContent = `${PAIR_LABELS.A.long} leader`;
        rowA.querySelector('.label-follower').textContent = `${PAIR_LABELS.A.long} follower`;
      }
    }
    this.rescanPorts?.();
    window.dispatchEvent(new CustomEvent('studio:profile-changed', { detail: { profile: this.profile } }));
  }

  selectPair(pair) {
    this.pair = pair;
    for (const [p, btn] of Object.entries(this.pairButtons || {})) {
      btn.className = p === pair ? 'btn-small btn-outline active' : 'btn-small btn-outline';
      btn.setAttribute('aria-pressed', String(p === pair));
    }
    this.refreshTuningInputs?.();
    this.updateMirrorButtons();
    this.updateRecordButton();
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
          const res = await fetch('/api/calibration/zero', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ pair: this.pair }),
          });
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
        if (!confirm(`Both arms of the ${pairName(this.pair)} will go limp and drop under gravity. Hold them, then press OK.`)) return;
        btnStart.disabled = true;
        btnStart.innerText = '🔄 Sweeping (Rotate Joints)...';
        btnStop.disabled = false;
        try {
          await fetch('/api/calibration/range_sweep', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ action: 'start', pair: this.pair }),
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
            body: JSON.stringify({ action: 'stop', pair: this.pair }),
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
            body: JSON.stringify({ pair: this.pair }),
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

    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      this.ws.send(JSON.stringify({
        action: 'set_joint',
        target: 'follower',
        pair: this.pair,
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
        pair: this.pair,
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
    if (data.profile && data.profile !== this.profile) {
      this.applyProfile(data.profile);
    }
    if (this.profile === 'piper_7dof' && data.piper) {
      const p = data.piper;
      this.showPairConnection('A', { leader: p.leader, follower: p.follower });
      const latBadge = pairEl('latency-badge', 'A');
      if (latBadge) latBadge.innerText = `Latency: ${p.latency_ms} ms`;
      this.showPiperReadiness(p.readiness, p.mirroring, p.follower?.can_hz ?? 0);
      const faults = [];
      if (p.fault) faults.push(['A', p.fault]);
      this.showSafetyState(data.estopped, faults);
      this.piperUi.updateTelemetry(p);
      this.viewer.updatePiperPose(p.follower, p.leader?.target_rad);
      return;
    }

    const pairsData = data.pairs || { A: data };
    const selected = pairsData[this.pair] || pairsData.A;
    for (const [pair, pd] of Object.entries(pairsData)) {
      this.mirroring[pair] = pd.mirroring;
      this.recording[pair] = pd.recording;
      this.showPairConnection(pair, pd);
      this.showMirrorReadiness(pd.readiness, pair);
      this.showAlignGuide(pair, pd);
      const latBadge = pairEl('latency-badge', pair);
      if (latBadge) latBadge.innerText = `Latency: ${pd.latency_ms} ms`;
    }
    this.updateMirrorButtons();
    this.updateRecordButton();
    this.showSafetyState(data.estopped, Object.entries(pairsData).map(([pair, pd]) => [pair, pd.fault]));

    const pairB = pairsData.B;
    if (pairB) {
      const pairBInUse = pairB.leader.connected || pairB.follower.connected;
      if (pairBInUse && !this.pairBExpanded) this.setPairBExpanded(true);
      if (this.hidePairBtn) {
        this.hidePairBtn.disabled = pairBInUse;
        this.hidePairBtn.title = pairBInUse ? `Disconnect both ${pairName('B')} arms to hide this row` : `Hide the ${pairName('B')}`;
      }
      // Pair B's arms are drawn only while connected: a disconnected arm's transforms are null.
      this.viewer.updatePairTransforms?.('B',
        pairB.leader.connected ? pairB.leader.body_transforms : null,
        pairB.follower.connected ? pairB.follower.body_transforms : null,
        { leaderConnected: pairB.leader.connected, followerConnected: pairB.follower.connected });
    }

    const teleopLatVal = document.getElementById('teleop-latency-val');
    if (teleopLatVal) teleopLatVal.innerText = `${selected.latency_ms} ms`;

    // Calibration Live Updates
    if (selected.calibration) {
      const cal = selected.calibration;
      const activeArmPos = (this.calibTargetArm === 'leader')
        ? ((selected.leader && selected.leader.positions) || {})
        : ((selected.follower && selected.follower.positions) || {});

      for (let sid = 1; sid <= 6; sid++) {
        let curTicks = activeArmPos[sid];
        if (curTicks === undefined) {
          curTicks = (selected.follower && selected.follower.positions && selected.follower.positions[sid]) ||
                     (selected.leader && selected.leader.positions && selected.leader.positions[sid]) || 2048;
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

    // Pair A's leader ghost (Amber/Gold Twin); top-level telemetry is pair A
    if (data.leader && data.leader.body_transforms) {
      this.viewer.updateLeaderTransforms(data.leader.body_transforms);
    }

    // Selected pair's follower drives the joint sliders, IK jogging and action-group poses
    if (selected.follower && selected.follower.positions) {
      const followerDeg = [];
      for (let sid = 1; sid <= 6; sid++) {
        const ticks = selected.follower.positions[sid] || 2048;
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

    // MuJoCo Ground-Truth Physics
    if (data.mujoco) {
      if (data.mujoco.body_transforms) {
        this.viewer.updateFollowerTransforms(data.mujoco.body_transforms);
      }

      const ee = data.mujoco.ee_pos || [0, 0, 0];

      const eeX = document.getElementById('ee-x');
      const eeY = document.getElementById('ee-y');
      const eeZ = document.getElementById('ee-z');
      if (eeX) eeX.innerText = (ee[0] >= 0 ? '+' : '') + ee[0].toFixed(3);
      if (eeY) eeY.innerText = (ee[1] >= 0 ? '+' : '') + ee[1].toFixed(3);
      if (eeZ) eeZ.innerText = (ee[2] >= 0 ? '+' : '') + ee[2].toFixed(3);

      const hudDist = document.getElementById('hud-dist');
      if (hudDist) hudDist.innerText = data.mujoco.target_distance.toFixed(3);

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
    if (recCount) recCount.innerText = selected.recorded_count || 0;
  }

  showPairConnection(pair, pd) {
    for (const role of ['leader', 'follower']) {
      const arm = pd[role];
      if (!arm) continue;
      const name = role === 'leader' ? 'Leader' : 'Follower';
      const status = pairEl(`${role}-status`, pair);
      const btn = pairEl(`btn-connect-${role}`, pair);
      if (arm.connected) {
        if (status) {
          status.className = 'status-pill status-connected';
          status.innerHTML = `<span class="status-dot"></span><span class="status-text">${name}: Connected</span>`;
        }
        if (btn && btn.innerText !== 'Connecting...') {
          btn.innerText = 'Disconnect';
          btn.className = 'btn-small btn-red';
        }
      } else {
        if (status) {
          status.className = 'status-pill status-disconnected';
          status.innerHTML = `<span class="status-dot"></span><span class="status-text">${name}: Disconnected</span>`;
        }
        if (btn && btn.innerText !== 'Disconnecting...') {
          btn.innerText = 'Connect';
          btn.className = role === 'leader' ? 'btn-small btn-amber' : 'btn-small btn-blue';
        }
      }
    }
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
    // Each row's select starts on the board saved for its role (Settings > Arm assignment); a chip flags a mismatch.
    const portRows = PAIRS.flatMap(pair => ['leader', 'follower'].map(arm => ({
      role: roleFor(pair, arm),
      select: pairEl(`${arm}-port-select`, pair),
      button: pairEl(`btn-connect-${arm}`, pair),
    }))).filter(row => row.select);
    let detected = [];     // [{device, description}] from /api/ports
    let canPorts = [];     // [{device, description}] from /api/ports
    let assignment = {};   // {role key: port or null}

    const showAssignmentChip = ({ role, select, chip }) => {
      if (this.profile === 'piper_7dof') {
        chip.hidden = true;
        return;
      }
      const board = assignment[role.key];
      const selected = select.value;
      const owner = selected ? roleHolding(assignment, selected) : null;
      let label = '';
      let why = '';
      if (board && !detected.some(p => sameBoard(p.device, board))) {
        label = `${shortBoard(board)} missing`;
        why = `The ${role.label} board ${shortBoard(board)} is not plugged in. Plug it in and press Rescan, or change the assignment in Settings.`;
      } else if (selected && board && !sameBoard(selected, board)) {
        label = `Not ${shortBoard(board)}`;
        why = `${shortBoard(selected)} is ${owner ? `the ${owner.label}` : 'not assigned'}; the ${role.label} is ${shortBoard(board)}.`;
      } else if (owner && owner.key !== role.key) {
        label = `${owner.label} board`;
        why = `${shortBoard(selected)} is the ${owner.label}; no board is saved for the ${role.label}.`;
      }
      chip.hidden = !label;
      chip.innerHTML = label ? `${ALERT_ICON}<span>${label}</span>` : '';
      chip.title = why;
    };

    const fillSelect = (row, preferAssigned) => {
      const { role, select, button } = row;
      const current = select.value;
      select.innerHTML = '';
      if (this.profile === 'piper_7dof' && role.pair === 'A') {
        const isLeader = role.arm === 'leader';
        const list = isLeader ? detected : canPorts;
        select.append(new Option(isLeader ? 'Pick 7-DOF port' : 'Pick Piper CAN', ''));
        list.forEach(p => {
          const opt = new Option(`${p.device} (${p.description || (isLeader ? 'Serial' : 'CAN')})`, p.device);
          opt.title = p.device;
          select.append(opt);
        });
        select.append(new Option(isLeader ? 'Sim 7-DOF' : 'Sim Piper', isLeader ? 'SIM_LEADER_7DOF' : 'SIM_PIPER'));
        if (current && [...select.options].some(o => o.value === current)) {
          select.value = current;
        } else if (list.length > 0) {
          select.value = list[0].device;
        }
        showAssignmentChip(row);
        return;
      }
      if (detected.length === 0) {
        select.innerHTML = '<option value="">No physical USB ports detected</option>';
      } else {
        select.append(new Option('Pick a board', ''));
        detected.forEach(p => {
          const holder = roleHolding(assignment, p.device);
          const opt = new Option(holder ? `${shortBoard(p.device)} · ${holder.label}` : `${shortBoard(p.device)} (${p.description || 'USB Serial'})`, p.device);
          opt.title = p.device;
          select.append(opt);
        });
        const assigned = detected.find(p => sameBoard(p.device, assignment[role.key]))?.device;
        const connected = button?.innerText.trim() === 'Disconnect';
        const keepCurrent = current && (connected || !preferAssigned);
        select.value = keepCurrent ? current : (assigned ?? '');
      }
      showAssignmentChip(row);
    };

    for (const row of portRows) {
      row.chip = document.createElement('span');
      row.chip.id = row.select.id.replace('port-select', 'assign-chip');
      row.chip.className = 'assign-chip';
      row.chip.hidden = true;
      row.select.after(row.chip);
      row.select.addEventListener('change', () => showAssignmentChip(row));
    }

    const scan = async () => {
      try {
        const [portData, saved] = await Promise.all([fetch('/api/ports').then(res => res.json()), fetchAssignment()]);
        detected = portData.ports ?? [];
        canPorts = portData.can_ports ?? [];
        assignment = saved;
        portRows.forEach(row => fillSelect(row, false));
      } catch (e) {
        console.warn('Port scan failed', e);
      }
    };
    this.rescanPorts = scan;

    window.addEventListener(ASSIGNMENT_CHANGED_EVENT, (event) => {
      assignment = event.detail.assignment;
      portRows.forEach(row => fillSelect(row, true));
    });

    if (refreshBtn) refreshBtn.addEventListener('click', scan);
    scan();

    const toggleArmConnection = async (pair, armType, selectEl, status, buttonEl) => {
      const armKey = armType.toLowerCase();
      const isCurrentlyConnected = buttonEl.innerText.trim() === 'Disconnect';

      if (isCurrentlyConnected) {
        // Disconnect
        buttonEl.disabled = true;
        buttonEl.innerText = 'Disconnecting...';
        try {
          const isPiper = this.profile === 'piper_7dof' && pair === 'A';
          const res = await fetch(isPiper ? '/api/piper/disconnect' : '/api/disconnect', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ arm: armKey, pair }),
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
          alert(`Please select a physical USB port for the ${PAIR_LABELS[pair].long.toLowerCase()} ${armKey}!`);
          return;
        }
        buttonEl.disabled = true;
        buttonEl.innerText = 'Connecting...';
        if (status) {
          status.innerHTML = `<span class="status-dot"></span><span class="status-text">${armType}: Connecting...</span>`;
        }
        try {
          const isPiper = this.profile === 'piper_7dof' && pair === 'A';
          const postConnect = (body) => fetch(isPiper ? '/api/piper/connect' : '/api/connect', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(body),
          }).then(res => res.json());
          const request = { arm: armKey, pair, port: port, baudrate: 1000000 };
          let d = await postConnect(request);
          // The board is saved as another role: connect it only after the operator says so.
          if (!isPiper && d.assignment_conflict && confirm(`${d.message}\n\nConnect it as the ${roleFor(pair, armKey).label} anyway?`)) {
            d = await postConnect({ ...request, override: true });
          }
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
              if (!d.assignment_conflict) alert(d.message || `Failed to connect ${armType}`);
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

    for (const pair of PAIRS) {
      for (const [role, armType] of [['leader', 'Leader'], ['follower', 'Follower']]) {
        const btn = pairEl(`btn-connect-${role}`, pair);
        btn?.addEventListener('click', () => {
          toggleArmConnection(pair, armType, pairEl(`${role}-port-select`, pair), pairEl(`${role}-status`, pair), btn);
        });
      }
    }

    // Auto-Detect Wizard
    const autoDetectBtn = document.getElementById('btn-auto-detect');
    if (autoDetectBtn) {
      autoDetectBtn.addEventListener('click', async () => {
        autoDetectBtn.innerText = 'Wiggle Leader Arm (3s)...';
        autoDetectBtn.style.background = 'var(--accent-red)';
        try {
          const res = await fetch('/api/hardware/auto_identify', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ pair: 'A' }),   // the wizard lives in pair A's row
          });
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

  // Live pre-flight for mirroring: the same checks the server enforces when Enable Mirror is pressed.
  showMirrorReadiness(r, pair) {
    const box = pairEl('mirror-readiness', pair);
    if (!box || !r) return;
    const DEG_PER_TICK = 360 / 4096;
    const icon = ok => ok ? CHECK_ICON : CROSS_ICON;
    const chip = (label, ok, title) =>
      `<span class="ready-chip ${ok ? 'is-ok' : 'is-bad'}" title="${title}">${icon(ok)}${label}</span>`;
    const parts = [
      chip('Ldr', r.checks.leader, r.checks.leader ? 'Leader answering on all joints' : 'Leader not answering on every joint'),
      chip('Flw', r.checks.follower, r.checks.follower ? 'Follower answering on all joints' : (Object.keys(r.follower_errors || {}).length ? `Follower servo error on joints ${Object.keys(r.follower_errors).join(', ')} (32 = overload)` : 'Follower not answering on every joint')),
    ];
    if (!r.checks.estop_clear) parts.push(chip('Stop', false, 'E-stop latched or range sweep running'));
    for (const [sid, ok] of Object.entries(r.aligned)) {
      const deg = Math.round(r.joint_offsets[sid] * DEG_PER_TICK);
      parts.push(chip(`J${sid}`, ok, ok ? `Joint ${sid} aligned (${deg}° apart)` : `Joint ${sid}: move the leader ${deg}° to match the follower`));
    }
    box.innerHTML = parts.join('');
    box.dataset.ready = r.ready ? 'yes' : 'no';
    const btn = pairEl('btn-toggle-mirror', pair);
    const mirroring = this.mirroring[pair];
    if (btn) {
      btn.disabled = !mirroring && !r.ready;
      btn.title = r.ready || mirroring ? '' : 'Not ready: every check must be green';
    }
  }

  showPiperReadiness(r, mirroring, canHz) {
    const box = pairEl('mirror-readiness', 'A');
    const btn = pairEl('btn-toggle-mirror', 'A');
    if (box && r) {
      const icon = ok => ok ? CHECK_ICON : CROSS_ICON;
      const chip = (label, ok, title) =>
        `<span class="ready-chip ${ok ? 'is-ok' : 'is-bad'}" title="${title}">${icon(ok)}${label}</span>`;
      const parts = [
        chip('Ldr', r.checks.leader, r.checks.leader ? '7-DOF leader answering on all 7 joints' : '7-DOF leader not connected or stale'),
        chip('Flw', r.checks.follower, r.checks.follower ? `Piper CAN online (${canHz} Hz)` : 'Piper CAN not receiving live frames or has fault'),
      ];
      if (!r.checks.estop_clear) parts.push(chip('Stop', false, 'E-stop latched or leader sweep active'));
      for (const [jid, ok] of Object.entries(r.aligned || {})) {
        const deg = r.joint_offsets_deg?.[jid] ?? 0;
        parts.push(chip(`J${jid}`, ok, ok ? `Joint ${jid} aligned (${deg}° apart)` : `Joint ${jid}: ${deg}° off Piper`));
      }
      this.setPanelHtml(box, parts.join(''));
      box.dataset.ready = r.ready ? 'yes' : 'no';
    }
    if (btn) {
      const txt = mirroring ? 'Disable Mirror' : 'Enable Mirror';
      const cls = mirroring ? 'btn-small btn-amber' : 'btn-small btn-outline';
      if (btn.innerText !== txt) btn.innerText = txt;
      if (btn.className !== cls) btn.className = cls;
      btn.disabled = !mirroring && !r?.ready;
    }
  }

  // Hovering a joint reference (readiness chips J1-J6, Joint Control cards) lights that joint up in the 3D view,
  // whether or not hover tips are on. A chip names both arms of its pair; a card, the selected pair's follower.
  setupJointHints() {
    let shownKey = '';
    const hintFor = (target) => {
      const node = target instanceof Element ? target.closest('.ready-chip, [id^="servo-card-"]') : null;
      if (!node) return null;
      if (!node.classList.contains('ready-chip')) {
        return { jointId: Number(node.id.match(/(\d+)$/)[1]), armKeys: [armKey(this.pair, 'follower')] };
      }
      const jointId = Number(node.textContent.trim().match(/^J(\d)$/)?.[1]);
      if (!jointId) return null;
      const pair = node.closest('#mirror-readiness-b') ? 'B' : 'A';
      return { jointId, armKeys: [armKey(pair, 'leader'), armKey(pair, 'follower')] };
    };
    const show = (hint) => {
      const key = hint ? `${hint.jointId}:${hint.armKeys}` : '';
      if (key === shownKey) return;
      shownKey = key;
      this.viewer.setJointHover(hint);
    };
    document.addEventListener('pointerover', e => show(hintFor(e.target)));
    document.addEventListener('focusin', e => show(hintFor(e.target)));
    document.documentElement.addEventListener('pointerleave', () => show(null));
  }

  // "Align" in each pair's row opens a live list of how to move the leader onto the follower's pose, worst joint
  // first, with arrows on the leader in the 3D view. It only instructs a person; nothing here moves a motor.
  setupAlignGuides() {
    this.alignPanels = {};
    for (const pair of PAIRS) {
      pairEl('btn-align-guide', pair)?.addEventListener('click', () => this.toggleAlignGuide(pair));
    }
  }

  toggleAlignGuide(pair) {
    const btn = pairEl('btn-align-guide', pair);
    const open = !this.alignPanels[pair];
    btn.setAttribute('aria-expanded', String(open));
    btn.classList.toggle('active', open);
    if (!open) {
      this.alignPanels[pair].remove();
      delete this.alignPanels[pair];
      this.viewer.setAlignHints(pair, []);
      return;
    }
    const row = btn.closest('.connection-bar');
    const panel = document.createElement('div');
    panel.className = 'align-panel';
    panel.id = `align-panel${PAIR_ID_SUFFIX[pair]}`;
    panel.setAttribute('role', 'status');
    row.append(panel);
    this.alignPanels[pair] = panel;
    this.placeAlignPanel(pair);
  }

  // Under its button, kept inside the row.
  placeAlignPanel(pair) {
    const panel = this.alignPanels[pair];
    const btn = pairEl('btn-align-guide', pair);
    const row = btn.closest('.connection-bar');
    const btnBox = btn.getBoundingClientRect();
    const rowBox = row.getBoundingClientRect();
    panel.style.top = `${btnBox.bottom - rowBox.top + 4}px`;
    panel.style.left = `${Math.max(0, Math.min(btnBox.left - rowBox.left, row.clientWidth - panel.offsetWidth))}px`;
  }

  showAlignGuide(pair, pd) {
    const panel = this.alignPanels?.[pair];
    if (!panel) return;
    const r = pd.readiness;
    const title = `<div class="align-title">${PAIR_LABELS[pair].long} pair: match the leader to the follower</div>`;
    if (!r || !pd.leader?.connected || !pd.follower?.connected) {
      this.viewer.setAlignHints(pair, []);
      this.setPanelHtml(panel, `${title}Connect both arms of the ${pairName(pair)} first.`);
      return;
    }
    const joints = JOINTS
      .map(joint => {
        const offsetTicks = pd.leader.positions[joint.id] - pd.follower.positions[joint.id];
        return { joint, offsetTicks, aligned: Math.abs(offsetTicks) <= r.tolerance };
      })
      .sort((a, b) => Math.abs(b.offsetTicks) - Math.abs(a.offsetTicks));
    const misaligned = joints.filter(j => !j.aligned);
    // The leader must move against its offset: sign +1 means its ticks must rise.
    this.viewer.setAlignHints(pair, misaligned.map(({ joint, offsetTicks }) => ({ jointId: joint.id, sign: -Math.sign(offsetTicks) })));
    let summary = `Move the leader by hand; the follower stays put. ${misaligned.length} of ${JOINTS.length} joints off.`;
    if (!misaligned.length) summary = r.ready ? 'Aligned: Enable Mirror is ready' : 'All joints aligned; another readiness check is still red.';
    const lines = joints.map(j => `<li class="${j.aligned ? 'is-ok' : 'is-bad'}">${j.aligned ? CHECK_ICON : CROSS_ICON}<span>${this.alignLine(pair, j)}</span></li>`);
    this.setPanelHtml(panel, `${title}<div class="${misaligned.length ? '' : 'align-done'}">${summary}</div><ul>${lines.join('')}</ul>`);
  }

  // e.g. "J4 wrist flex: move the leader's wrist down about 23°"; signed degrees when no direction word is reliable.
  alignLine(pair, { joint, offsetTicks, aligned }) {
    const name = `J${joint.id} ${joint.short}`;
    if (aligned) return `${name}: aligned`;
    const word = this.viewer.leaderTurnWord(pair, joint.id, -Math.sign(offsetTicks));
    const offsetDeg = Math.round(offsetTicks * DEG_PER_TICK);
    if (!word) return `${name}: move J${joint.id} until it reads 0° off (now ${offsetDeg > 0 ? '+' : ''}${offsetDeg}°)`;
    return `${name}: ${TURN_PHRASES[joint.motion](joint, word)} about ${Math.abs(offsetDeg)}°`;
  }

  // Rebuilt only on change: telemetry arrives 30 times a second.
  setPanelHtml(panel, html) {
    if (panel.dataset.html === html) return;
    panel.dataset.html = html;
    panel.innerHTML = html;
  }

  // pairFaults: [[pair, fault]]. The latch's own "E-stop pressed" fault is implied by the E-STOP prefix.
  showSafetyState(estopped, pairFaults) {
    const faults = pairFaults
      .filter(([, fault]) => fault && !(estopped && fault === ESTOP_FAULT))
      .map(([pair, fault]) => `${PAIR_LABELS[pair].long}: ${fault}`);
    let banner = document.getElementById('safety-banner');
    if (!estopped && !faults.length) {
      if (banner) banner.remove();
      return;
    }
    if (!banner) {
      banner = document.createElement('div');
      banner.id = 'safety-banner';
      banner.setAttribute('role', 'alert');
      document.body.prepend(banner);
    }
    // Rebuild only on change: recreating the Reset button every 33 ms frame swallowed clicks on it.
    const message = (estopped ? 'E-STOP latched (all pairs). ' : '') + faults.join(' · ');
    if (banner.dataset.message === message) return;
    banner.dataset.message = message;
    banner.replaceChildren(document.createTextNode(message));
    if (estopped) {
      const reset = document.createElement('button');
      reset.textContent = 'Reset E-stop';
      reset.addEventListener('click', () => fetch('/api/estop/reset', { method: 'POST' }));
      banner.append(' ', reset);
    }
  }

  setupTeleopControls() {
    const toggleMirror = async (pair) => {
      if (this.profile === 'piper_7dof' && pair === 'A') {
        await this.piperUi.toggleTeleop();
        return;
      }
      const res = await fetch('/api/teleoperation/toggle', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ pair }),
      });
      const data = await res.json();
      this.mirroring[pair] = data.mirroring;
      this.updateMirrorButtons();
      if (!data.success) alert(data.message);
    };

    // Each row's Enable Mirror drives its own pair; the teleop tab's big button drives the selected pair.
    for (const pair of PAIRS) {
      pairEl('btn-toggle-mirror', pair)?.addEventListener('click', () => toggleMirror(pair));
    }
    document.getElementById('btn-big-mirror')?.addEventListener('click', () => toggleMirror(this.pair));

    const recBtn = document.getElementById('btn-record-trajectory');
    if (recBtn) {
      recBtn.addEventListener('click', async () => {
        const pair = this.pair;
        const res = await fetch('/api/trajectory/record', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ action: this.recording[pair] ? 'stop' : 'start', pair }),
        });
        this.recording[pair] = (await res.json()).recording;
        this.updateRecordButton();
      });
    }

    const exportBtn = document.getElementById('btn-export-lerobot');
    if (exportBtn) {
      exportBtn.addEventListener('click', async () => {
        const res = await fetch(`/api/trajectory/data?pair=${this.pair}`);
        const data = await res.json();
        const blob = new Blob([JSON.stringify(data.trajectory, null, 2)], { type: 'application/json' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = `lerobot_so101_pair${this.pair}_trajectory_${Date.now()}.json`;
        a.click();
      });
    }
  }

  updateMirrorButtons() {
    const setButton = (btn, text, className) => {
      if (!btn || (btn.innerText === text && btn.className === className)) return;
      btn.innerText = text;
      btn.className = className;
    };
    for (const pair of PAIRS) {
      const on = this.mirroring[pair];
      setButton(pairEl('btn-toggle-mirror', pair), on ? 'Disable Mirror' : 'Enable Mirror', on ? 'btn-small btn-amber' : 'btn-small btn-outline');
    }
    const bigOn = this.mirroring[this.pair];
    setButton(document.getElementById('btn-big-mirror'),
      bigOn ? `Stop Teleoperation (${PAIR_LABELS[this.pair].long} pair)` : `Start Live Teleoperation (${PAIR_LABELS[this.pair].long} pair)`, 'btn-small btn-amber btn-tall');
  }

  updateRecordButton() {
    const recBtn = document.getElementById('btn-record-trajectory');
    if (!recBtn) return;
    const on = this.recording[this.pair];
    const text = on ? 'Stop Recording' : 'Record Demonstration';
    if (recBtn.innerText === text) return;
    recBtn.innerText = text;
    recBtn.className = on ? 'btn-small btn-red btn-tall' : 'btn-small btn-outline btn-tall';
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
        body: JSON.stringify({ x, y, z, pair: this.pair }),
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
      const t = this.tuningState[this.pair][sid] || { p: 32, i: 0, d: 0, overload_limit: 30, max_torque: 1000, offset: 0 };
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
      this.refreshTuningInputs = () => updateInputs(parseInt(servoSelect.value));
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
      const pair = this.pair;
      const payload = {
        pair,
        id: sid,
        p: parseInt(pSlider.value),
        d: parseInt(dSlider.value),
        i: parseInt(iSlider.value),
        overload_limit: parseInt(overloadIn.value),
        trigger_time: parseInt(trigIn.value),
        max_torque: parseInt(maxTIn.value),
        offset: parseInt(offsetIn.value),
      };

      this.tuningState[pair][sid] = payload;
      const res = await fetch('/api/tuning/update', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload),
      });
      const data = await res.json();
      if (data.success) {
        alert(pair === 'A'
          ? `Servo ID ${sid} tuning synchronized to MuJoCo & Feetech EEPROM!`
          : `${PAIR_LABELS[pair].long} pair servo ID ${sid} tuning written (MuJoCo simulates the ${pairName('A')} only).`);
      }
    });
  }

  setupGlobalControls() {
    document.getElementById('btn-home-all').addEventListener('click', () => {
      if (this.profile === 'piper_7dof') {
        for (let jid = 1; jid <= 7; jid++) this.piperUi.sendJointGoal(jid, 0);
        return;
      }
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

    document.getElementById('btn-estop').addEventListener('click', async () => {
      // REST, not the socket: it reports whether each arm actually got the release.
      try {
        const res = await fetch('/api/estop', { method: 'POST' });
        const d = await res.json();
        alert(d.success
          ? 'E-STOP latched: mirroring stopped and torque released on every connected arm in both pairs. Motion is refused until you reset it.'
          : 'E-STOP latched, but a release was not confirmed (' + JSON.stringify(d.released) + '). Pull the 12 V lead now.');
      } catch (e) {
        alert('E-STOP could not reach the server. Pull the 12 V lead now.');
      }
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
