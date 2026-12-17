import { LEADER_7DOF_JOINTS, PIPER_JOINTS } from './piper_model.js';

const escapeHtml = (s) => String(s ?? '').replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);

function setHtmlDiff(el, html) {
  if (!el || el.dataset.html === html) return;
  el.dataset.html = html;
  el.innerHTML = html;
}

export class PiperStudioController {
  constructor(app) {
    this.app = app;
    this.calibView = 'follower'; // 'follower' (Piper CAN) | 'leader' (7-DOF STS3215)
    this.latest = null;
    this.built = false;
  }

  ensureUI() {
    if (this.built) return;
    this.built = true;
    this.buildCalibPane();
    this.buildServosPane();
    this.buildTeleopPane();
  }

  buildCalibPane() {
    const pane = document.getElementById('tab-calib');
    if (!pane) return;
    const root = document.createElement('div');
    root.id = 'piper-calib-root';
    root.className = 'piper-only';
    root.hidden = true;
    root.innerHTML = `
      <div class="pane-header">
        <span class="pane-title">Piper & 7-DOF Monitor</span>
        <span id="piper-can-badge" class="status-pill status-disconnected">CAN: 0 Hz</span>
      </div>

      <div class="servo-card card-ink">
        <div class="row row-between">
          <span class="field-label">Monitor & Calibrate Target</span>
          <div class="row">
            <button id="btn-piper-view-follower" class="btn-small btn-blue">Piper Follower (CAN)</button>
            <button id="btn-piper-view-leader" class="btn-small btn-outline">7-DOF Leader (STS3215)</button>
          </div>
        </div>
        <div id="piper-status-line" class="card-text" style="margin-top:8px;">Waiting for Piper CAN & 7-DOF Leader telemetry...</div>
      </div>

      <div id="piper-follower-calib-actions" class="servo-card card-accent">
        <div class="card-title">Piper Mechanical Zero & Error Recovery</div>
        <p class="card-text">
          Place Piper in Teaching Mode and align joints to mechanical zero marks (green <= ±2°, amber <= ±10°). Zero-calibration writes permanently to motor Flash (0xAE).
        </p>
        <div class="row row-wrap">
          <button id="btn-piper-clear-err" class="btn-small btn-outline">Clear Joint Errors</button>
          <button id="btn-piper-zero-all" class="btn-small btn-amber grow">Zero Calibrate All (1–6)</button>
        </div>
        <div class="row row-wrap" style="margin-top:8px; align-items:center;">
          <span class="field-label">Single Joint:</span>
          <select id="piper-zero-joint-select" class="port-select" style="width:140px;">
            ${PIPER_JOINTS.map(j => `<option value="${j.id}">Joint ${j.id}</option>`).join('')}
          </select>
          <button id="btn-piper-zero-one" class="btn-small btn-outline">Zero Selected Joint</button>
        </div>
      </div>

      <div id="piper-leader-calib-actions" class="servo-card card-accent" hidden>
        <div class="card-title">7-DOF Feetech Leader Calibration (Software JSON)</div>
        <p class="card-text">
          1. Hold neutral pose and click Capture Neutral. 2. Start Range Sweep, move all 7 joints through full limits, Stop Sweep, then Save Calibration.
        </p>
        <div class="row row-wrap">
          <button id="btn-piper-ldr-neutral" class="btn-small btn-outline">1. Capture Neutral</button>
          <button id="btn-piper-ldr-sweep-start" class="btn-small btn-blue">2. Start Sweep</button>
          <button id="btn-piper-ldr-sweep-stop" class="btn-small btn-outline" disabled>Stop Sweep</button>
          <button id="btn-piper-ldr-save" class="btn-small btn-amber grow">3. Save JSON</button>
        </div>
      </div>

      <div id="piper-calib-cards" class="servo-grid"></div>
    `;
    pane.append(root);

    document.getElementById('btn-piper-view-follower')?.addEventListener('click', () => this.setCalibView('follower'));
    document.getElementById('btn-piper-view-leader')?.addEventListener('click', () => this.setCalibView('leader'));
    document.getElementById('btn-piper-clear-err')?.addEventListener('click', () => this.postJson('/api/piper/clear_err'));
    document.getElementById('btn-piper-zero-all')?.addEventListener('click', () => this.confirmZero([1, 2, 3, 4, 5, 6]));
    document.getElementById('btn-piper-zero-one')?.addEventListener('click', () => {
      const jid = Number(document.getElementById('piper-zero-joint-select')?.value || 1);
      this.confirmZero([jid]);
    });
    document.getElementById('btn-piper-ldr-neutral')?.addEventListener('click', () => this.leaderCalibAction('neutral'));
    document.getElementById('btn-piper-ldr-sweep-start')?.addEventListener('click', () => this.leaderCalibAction('sweep_start'));
    document.getElementById('btn-piper-ldr-sweep-stop')?.addEventListener('click', () => this.leaderCalibAction('sweep_stop'));
    document.getElementById('btn-piper-ldr-save')?.addEventListener('click', () => this.leaderCalibAction('save'));

    this.renderCalibCardsSkeleton();
  }

  buildServosPane() {
    const pane = document.getElementById('tab-servos');
    if (!pane) return;
    const root = document.createElement('div');
    root.id = 'piper-servos-root';
    root.className = 'piper-only';
    root.hidden = true;
    root.innerHTML = `
      <div class="pane-header">
        <span class="pane-title">AgileX Piper Direct Joint Control</span>
        <div class="row">
          <button id="btn-piper-enable" class="btn-small btn-amber">Enable CAN</button>
          <button id="btn-piper-disable" class="btn-small btn-outline">Disable</button>
        </div>
      </div>
      <div id="piper-servo-cards" class="servo-grid"></div>
    `;
    pane.append(root);

    document.getElementById('btn-piper-enable')?.addEventListener('click', () => {
      const speed = Number(document.getElementById('piper-teleop-speed')?.value || 30);
      this.postJson('/api/piper/mode', { action: 'enable', speed });
    });
    document.getElementById('btn-piper-disable')?.addEventListener('click', () => this.postJson('/api/piper/mode', { action: 'disable' }));

    const container = document.getElementById('piper-servo-cards');
    const items = [
      ...PIPER_JOINTS.map(j => ({ ...j, unit: '°', step: 1, val: 0 })),
      { id: 7, name: 'Parallel Gripper', minDeg: 0, maxDeg: 80, unit: ' mm', step: 1, val: 0 },
    ];
    container.innerHTML = items.map(j => `
      <div class="servo-card" id="piper-ctrl-card-${j.id}">
        <div class="servo-card-header">
          <div style="display:flex;align-items:center;gap:8px;">
            <span class="servo-id-badge">J${j.id}</span>
            <span class="servo-name">${escapeHtml(j.name)}</span>
          </div>
          <div class="servo-metrics">
            <div class="metric-item"><span>Now:</span> <strong id="piper-ctrl-now-${j.id}">0.0${j.unit}</strong></div>
          </div>
        </div>
        <div class="servo-slider-row">
          <input type="range" id="piper-ctrl-slider-${j.id}" class="servo-slider" min="${j.minDeg}" max="${j.maxDeg}" step="${j.step}" value="0">
          <span id="piper-ctrl-target-${j.id}" class="num slider-readout">0${j.unit}</span>
        </div>
        <div class="servo-footer">
          <span>Range: ${j.minDeg}..${j.maxDeg}${j.unit}</span>
          <div class="row row-tight">
            <button class="nudge-btn piper-nudge" data-jid="${j.id}" data-delta="-5">-5</button>
            <button class="nudge-btn piper-nudge" data-jid="${j.id}" data-delta="-1">-1</button>
            <button class="nudge-btn piper-nudge" data-jid="${j.id}" data-delta="1">+1</button>
            <button class="nudge-btn piper-nudge" data-jid="${j.id}" data-delta="5">+5</button>
          </div>
        </div>
      </div>
    `).join('');

    items.forEach(j => {
      const slider = document.getElementById(`piper-ctrl-slider-${j.id}`);
      const tgt = document.getElementById(`piper-ctrl-target-${j.id}`);
      slider?.addEventListener('input', () => {
        if (tgt) tgt.textContent = `${slider.value}${j.unit}`;
        this.sendJointGoal(j.id, Number(slider.value));
      });
    });
    container.querySelectorAll('.piper-nudge').forEach(btn => {
      btn.addEventListener('click', () => {
        const jid = Number(btn.dataset.jid);
        const delta = Number(btn.dataset.delta);
        const slider = document.getElementById(`piper-ctrl-slider-${jid}`);
        if (!slider) return;
        const next = Math.max(Number(slider.min), Math.min(Number(slider.max), Number(slider.value) + delta));
        slider.value = next;
        const tgt = document.getElementById(`piper-ctrl-target-${jid}`);
        if (tgt) tgt.textContent = `${next}${jid === 7 ? ' mm' : '°'}`;
        this.sendJointGoal(jid, next);
      });
    });
  }

  buildTeleopPane() {
    const pane = document.getElementById('tab-teleop');
    if (!pane) return;
    const root = document.createElement('div');
    root.id = 'piper-teleop-root';
    root.className = 'piper-only';
    root.hidden = true;
    root.innerHTML = `
      <div class="pane-header">
        <span class="pane-title">7-DOF Leader -> AgileX Piper Teleoperation</span>
      </div>
      <div class="servo-card card-accent">
        <div class="card-title">Bilateral CAN Teleoperation (Soft-Start + EMA)</div>
        <p class="card-text">
          Maps your 7-DOF Feetech STS3215 leader arm onto AgileX Piper (J1–J6 + parallel gripper) with a 2.0s soft-start ramp and EMA smoothing. Align all readiness chips green first.
        </p>
        <div class="row row-wrap">
          <button id="btn-piper-teleop-toggle" class="btn-small btn-amber btn-tall grow">Start Piper Teleoperation</button>
        </div>
      </div>

      <div class="servo-card">
        <div class="card-title">Smoothing & Speed Limit</div>
        <div class="field-list">
          <div class="row row-between">
            <span class="field-label">Speed (%)</span>
            <div class="row">
              <input type="range" id="piper-teleop-speed" min="10" max="100" value="30" class="servo-slider slider-fixed">
              <strong id="piper-teleop-speed-val" class="num slider-readout">30%</strong>
            </div>
          </div>
          <div class="row row-between">
            <span class="field-label">EMA Alpha</span>
            <div class="row">
              <input type="range" id="piper-teleop-alpha" min="0.05" max="0.60" step="0.05" value="0.15" class="servo-slider slider-fixed">
              <strong id="piper-teleop-alpha-val" class="num slider-readout">0.15</strong>
            </div>
          </div>
        </div>
      </div>

      <div class="metrics-grid">
        <div class="metric-box"><div class="label">Loop Latency</div><div id="piper-teleop-lat" class="val">0.0 ms</div></div>
        <div class="metric-box"><div class="label">CAN Feedback</div><div id="piper-teleop-hz" class="val">0 Hz</div></div>
        <div class="metric-box"><div class="label">Leader Link</div><div id="piper-teleop-ldr" class="val">Disconnected</div></div>
        <div class="metric-box"><div class="label">Piper Control</div><div id="piper-teleop-flw" class="val">Disabled</div></div>
      </div>
    `;
    pane.append(root);

    const speedIn = document.getElementById('piper-teleop-speed');
    const alphaIn = document.getElementById('piper-teleop-alpha');
    speedIn?.addEventListener('input', () => {
      document.getElementById('piper-teleop-speed-val').textContent = `${speedIn.value}%`;
    });
    alphaIn?.addEventListener('input', () => {
      document.getElementById('piper-teleop-alpha-val').textContent = Number(alphaIn.value).toFixed(2);
    });
    document.getElementById('btn-piper-teleop-toggle')?.addEventListener('click', () => this.toggleTeleop());
  }

  setCalibView(view) {
    this.calibView = view;
    const isFollower = view === 'follower';
    document.getElementById('btn-piper-view-follower').className = isFollower ? 'btn-small btn-blue' : 'btn-small btn-outline';
    document.getElementById('btn-piper-view-leader').className = isFollower ? 'btn-small btn-outline' : 'btn-small btn-amber';
    document.getElementById('piper-follower-calib-actions').hidden = !isFollower;
    document.getElementById('piper-leader-calib-actions').hidden = isFollower;
    this.renderCalibCardsSkeleton();
    if (this.latest) this.updateTelemetry(this.latest);
  }

  renderCalibCardsSkeleton() {
    const box = document.getElementById('piper-calib-cards');
    if (!box) return;
    if (this.calibView === 'follower') {
      box.innerHTML = [
        ...PIPER_JOINTS.map(j => `
          <div class="servo-card" id="piper-mon-card-${j.id}">
            <div class="servo-card-header">
              <div style="display:flex;align-items:center;gap:8px;">
                <span class="servo-id-badge">J${j.id}</span>
                <span class="servo-name">${escapeHtml(j.short)}</span>
              </div>
              <div class="servo-metrics">
                <div class="metric-item"><strong id="piper-mon-deg-${j.id}" class="num">+0.000°</strong></div>
                <div class="metric-item"><span id="piper-mon-rad-${j.id}" class="num muted">(+0.0000 rad)</span></div>
              </div>
            </div>
            <div class="piper-zero-track">
              <span class="piper-zero-mid"></span>
              <span id="piper-mon-bar-${j.id}" class="piper-zero-bar"></span>
            </div>
          </div>
        `),
        `<div class="servo-card" id="piper-mon-card-7">
          <div class="servo-card-header">
            <div style="display:flex;align-items:center;gap:8px;">
              <span class="servo-id-badge">GRIP</span>
              <span class="servo-name">Parallel Gripper</span>
            </div>
            <div class="servo-metrics">
              <div class="metric-item"><strong id="piper-mon-grip-mm" class="num">0.00 mm</strong></div>
              <div class="metric-item"><span id="piper-mon-grip-eff" class="num muted">0.000 Nm</span></div>
            </div>
          </div>
        </div>`,
      ].join('');
    } else {
      box.innerHTML = LEADER_7DOF_JOINTS.map(j => `
        <div class="servo-card" id="piper-ldr-card-${j.id}">
          <div class="servo-card-header">
            <div style="display:flex;align-items:center;gap:8px;">
              <span class="servo-id-badge">ID ${j.id}</span>
              <span class="servo-name">${escapeHtml(j.name)}</span>
            </div>
            <div class="servo-metrics">
              <div class="metric-item"><span>Tick:</span> <strong id="piper-ldr-tick-${j.id}">0</strong></div>
              <div class="metric-item"><span>Norm:</span> <strong id="piper-ldr-norm-${j.id}" style="color:var(--accent-ink)">0.0</strong></div>
            </div>
          </div>
          <div style="margin:6px 0;font-size:11px;display:flex;justify-content:space-between;">
            <span>Min: <strong id="piper-ldr-min-${j.id}">--</strong></span>
            <span>Max: <strong id="piper-ldr-max-${j.id}">--</strong></span>
            <span>Zero: <strong id="piper-ldr-zero-${j.id}">--</strong></span>
          </div>
          <div style="background:var(--code-bg);height:6px;border-radius:3px;overflow:hidden;">
            <div id="piper-ldr-bar-${j.id}" style="background:var(--accent);width:50%;height:100%;"></div>
          </div>
        </div>
      `).join('');
    }
  }

  async postJson(url, body = {}) {
    try {
      const res = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
      });
      return await res.json();
    } catch (e) {
      return { success: false, message: e.message };
    }
  }

  async sendJointGoal(id, value) {
    await this.postJson('/api/piper/joint', { id, value });
  }

  async confirmZero(joints) {
    const ok = confirm(
      `CAUTION: JointConfig(set_zero=0xAE) writes permanently to Piper motor Flash for joint(s) [${joints.join(', ')}].\n\n` +
      `Only continue if those joints are physically aligned to their mechanical zero marks (<= 5°).`
    );
    if (!ok) return;
    const d = await this.postJson('/api/piper/zero', { joints, confirm: true });
    alert(d.message || (d.success ? 'Zero calibration sent.' : 'Failed.'));
  }

  async leaderCalibAction(action) {
    const d = await this.postJson('/api/piper/leader/calibrate', { action });
    if (action === 'sweep_start' && d.success) {
      document.getElementById('btn-piper-ldr-sweep-start').disabled = true;
      document.getElementById('btn-piper-ldr-sweep-stop').disabled = false;
    } else if (action === 'sweep_stop' && d.success) {
      document.getElementById('btn-piper-ldr-sweep-start').disabled = false;
      document.getElementById('btn-piper-ldr-sweep-stop').disabled = true;
    } else if (action !== 'sweep_start' && action !== 'sweep_stop') {
      alert(d.message || 'Done');
    }
  }

  async toggleTeleop() {
    const mirroring = Boolean(this.latest?.mirroring);
    const speed = Number(document.getElementById('piper-teleop-speed')?.value || 30);
    const alpha = Number(document.getElementById('piper-teleop-alpha')?.value || 0.15);
    const d = await this.postJson('/api/piper/teleop', { enable: !mirroring, speed, alpha });
    if (!d.success) alert(d.message || 'Could not toggle Piper teleoperation.');
  }

  updateTelemetry(piper) {
    this.latest = piper;
    const f = piper.follower;
    const l = piper.leader;

    // CAN Status pill & summary line
    const badge = document.getElementById('piper-can-badge');
    if (badge) {
      badge.textContent = `CAN: ${f.can_hz} Hz | Mode ${f.ctrl_mode} | Err ${f.err_code}`;
      badge.className = `status-pill ${f.connected && f.can_hz > 0 ? 'status-connected' : 'status-disconnected'}`;
    }
    const statusLine = document.getElementById('piper-status-line');
    if (statusLine) {
      const fTxt = f.connected ? `Piper ${f.is_mock ? '(Virtual)' : f.port} · ${f.enabled ? 'ENABLED' : 'Monitoring'} · Err ${f.err_code}` : 'Piper disconnected';
      const lTxt = l.connected ? `7-DOF Leader ${l.is_mock ? '(Virtual)' : l.port}` : '7-DOF Leader disconnected';
      statusLine.textContent = `${fTxt}  |  ${lTxt}`;
    }

    if (this.calibView === 'follower') {
      for (const j of PIPER_JOINTS) {
        const deg = Number(f.joints_deg?.[j.id] ?? 0);
        const rad = Number(f.joints_rad?.[j.id] ?? 0);
        const absDeg = Math.abs(deg);
        const color = absDeg <= 2.0 ? 'var(--good)' : absDeg <= 10.0 ? 'var(--accent-ink)' : 'var(--ink-strong)';
        const degEl = document.getElementById(`piper-mon-deg-${j.id}`);
        const radEl = document.getElementById(`piper-mon-rad-${j.id}`);
        const barEl = document.getElementById(`piper-mon-bar-${j.id}`);
        if (degEl) {
          degEl.textContent = `${deg >= 0 ? '+' : ''}${deg.toFixed(3)}°`;
          degEl.style.color = color;
        }
        if (radEl) radEl.textContent = `(${rad >= 0 ? '+' : ''}${rad.toFixed(4)} rad)`;
        if (barEl) {
          const clamped = Math.max(-180, Math.min(180, deg));
          const pct = (Math.abs(clamped) / 180) * 50;
          barEl.style.left = clamped >= 0 ? '50%' : `${50 - pct}%`;
          barEl.style.width = `${Math.max(1.5, pct)}%`;
          barEl.style.background = color;
        }
      }
      const gm = document.getElementById('piper-mon-grip-mm');
      const ge = document.getElementById('piper-mon-grip-eff');
      if (gm) gm.textContent = `${Number(f.gripper_mm ?? 0).toFixed(2)} mm`;
      if (ge) ge.textContent = `${Number(f.gripper_effort ?? 0).toFixed(3)} Nm`;
    } else {
      const calJoints = l.calibration?.joints || {};
      for (const j of LEADER_7DOF_JOINTS) {
        const tick = l.positions?.[j.id] ?? 0;
        const norm = l.normalized?.[j.key] ?? 0;
        const sweep = l.is_sweeping ? l.sweep_data?.[j.id] : null;
        const entry = calJoints[j.key] || {};
        const rmin = sweep ? sweep.min : entry.range_min;
        const rmax = sweep ? sweep.max : entry.range_max;
        const tickEl = document.getElementById(`piper-ldr-tick-${j.id}`);
        const normEl = document.getElementById(`piper-ldr-norm-${j.id}`);
        const minEl = document.getElementById(`piper-ldr-min-${j.id}`);
        const maxEl = document.getElementById(`piper-ldr-max-${j.id}`);
        const zeroEl = document.getElementById(`piper-ldr-zero-${j.id}`);
        const barEl = document.getElementById(`piper-ldr-bar-${j.id}`);
        if (tickEl) tickEl.textContent = tick;
        if (normEl) normEl.textContent = `${norm >= 0 && j.norm === 'm100_100' ? '+' : ''}${Number(norm).toFixed(1)}`;
        if (minEl) minEl.textContent = rmin ?? '--';
        if (maxEl) maxEl.textContent = rmax ?? '--';
        if (zeroEl) zeroEl.textContent = entry.zero_tick ?? '--';
        if (barEl && rmin !== undefined && rmax !== undefined) {
          const span = Math.max(1, rmax - rmin);
          const pct = Math.max(0, Math.min(100, Math.round(((tick - rmin) / span) * 100)));
          barEl.style.width = `${pct}%`;
        }
      }
    }

    // Joint control live readbacks
    for (let i = 1; i <= 7; i++) {
      const nowEl = document.getElementById(`piper-ctrl-now-${i}`);
      if (nowEl) {
        nowEl.textContent = i === 7 ? `${Number(f.gripper_mm ?? 0).toFixed(1)} mm` : `${Number(f.joints_deg?.[i] ?? 0).toFixed(1)}°`;
      }
      const slider = document.getElementById(`piper-ctrl-slider-${i}`);
      if (slider && !f.enabled && document.activeElement !== slider) {
        const val = i === 7 ? Math.round(Number(f.gripper_mm ?? 0)) : Math.round(Number(f.joints_deg?.[i] ?? 0));
        slider.value = val;
        const tgt = document.getElementById(`piper-ctrl-target-${i}`);
        if (tgt) tgt.textContent = `${val}${i === 7 ? ' mm' : '°'}`;
      }
    }

    // Teleop tab metrics & buttons
    const bigBtn = document.getElementById('btn-piper-teleop-toggle');
    if (bigBtn) {
      bigBtn.textContent = piper.mirroring ? 'Stop Piper Teleoperation' : 'Start Piper Teleoperation';
      bigBtn.className = piper.mirroring ? 'btn-small btn-red btn-tall grow' : 'btn-small btn-amber btn-tall grow';
      bigBtn.disabled = !piper.mirroring && !piper.readiness?.ready;
    }
    const latEl = document.getElementById('piper-teleop-lat');
    const hzEl = document.getElementById('piper-teleop-hz');
    const ldrEl = document.getElementById('piper-teleop-ldr');
    const flwEl = document.getElementById('piper-teleop-flw');
    if (latEl) latEl.textContent = `${piper.latency_ms} ms`;
    if (hzEl) hzEl.textContent = `${f.can_hz} Hz`;
    if (ldrEl) ldrEl.textContent = l.connected ? (l.is_mock ? 'VIRTUAL' : 'ONLINE (7-DOF)') : 'Disconnected';
    if (flwEl) flwEl.textContent = f.enabled ? 'CAN ACTIVE' : (f.connected ? 'Monitoring' : 'Disconnected');

    // Align popover if open
    const alignPanel = document.getElementById('align-panel');
    if (alignPanel && piper.readiness) {
      const r = piper.readiness;
      const lines = PIPER_JOINTS.map(j => {
        const ok = r.aligned[String(j.id)];
        const off = r.joint_offsets_deg[String(j.id)] ?? 0;
        return `<li class="${ok ? 'is-ok' : 'is-bad'}"><span>${j.short}: ${ok ? 'aligned' : `leader ${off >= 0 ? '+' : ''}${off}° off Piper`}</span></li>`;
      }).join('');
      setHtmlDiff(alignPanel, `<div class="align-title">7-DOF Leader vs Piper alignment</div><ul>${lines}</ul>`);
    }
  }
}
