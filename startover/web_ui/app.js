/**
 * app.js
 * ======
 * 100% Synced Real-Time Telemetry & Ontology Visualization Client
 * Connects to ROS 2 via WebSockets on ws://localhost:8081
 */

// ── Configuration & State ──────────────────────────────────────────────────
const WS_PORT = 8081;
let socket = null;
let cy = null;

// Telemetry state buffers
let currentOdom = { x: 0.0, y: 0.0, yaw: 0.0, linear_speed: 0.0, angular_speed: 0.0 };
let currentTelemetry = {};
let pathHistory = [];

// Warehouse landmark coordinates
const LANDMARKS = {
  base_station: { x: 0.0, y: 0.0, name: "Base Station", color: "#38bdf8" },
  shelf: { x: 4.0, y: 1.5, name: "Target Shelf", color: "#38bdf8" },
  assembly_line: { x: -3.0, y: 2.0, name: "Assembly Line", color: "#a855f7" }
};

// ── DOM Element References ─────────────────────────────────────────────────
const wsDot = document.getElementById('wsDot');
const wsStatusText = document.getElementById('wsStatusText');
const poseDisplay = document.getElementById('poseDisplay');
const linSpeed = document.getElementById('linSpeed');
const angSpeed = document.getElementById('angSpeed');
const speedLimit = document.getElementById('speedLimit');
const navBadge = document.getElementById('navBadge');
const pipelineStage = document.getElementById('pipelineStage');
const activeNormName = document.getElementById('activeNormName');
const deonticStatusBadge = document.getElementById('deonticStatusBadge');
const reasonNarrative = document.getElementById('reasonNarrative');
const assertedFactsList = document.getElementById('assertedFactsList');
const pendingFactsList = document.getElementById('pendingFactsList');
const logStream = document.getElementById('logStream');
const triggerBtn = document.getElementById('triggerBtn');
const situationSelect = document.getElementById('situationSelect');
const clearLogBtn = document.getElementById('clearLogBtn');

// ── Canvas Setup ───────────────────────────────────────────────────────────
const canvas = document.getElementById('gazeboCanvas');
const ctx = canvas.getContext('2d');

function resizeCanvas() {
  canvas.width = canvas.parentElement.clientWidth;
  canvas.height = canvas.parentElement.clientHeight;
}
window.addEventListener('resize', resizeCanvas);
resizeCanvas();

// ── WebSocket Client ───────────────────────────────────────────────────────
function connectWebSocket() {
  const wsHost = window.location.hostname || 'localhost';
  socket = new WebSocket(`ws://${wsHost}:${WS_PORT}`);

  socket.onopen = () => {
    wsDot.className = 'status-dot connected';
    wsStatusText.textContent = 'Connected (ROS 2 Live)';
    appendLog('info', 'WebSocket telemetry stream connected to ROS 2 backend.');
  };

  socket.onmessage = (event) => {
    try {
      const data = JSON.parse(event.data);
      if (data.type === 'state_update') {
        updateDashboard(data);
      }
    } catch (e) {
      console.error('Error parsing WS message:', e);
    }
  };

  socket.onclose = () => {
    wsDot.className = 'status-dot disconnected';
    wsStatusText.textContent = 'Disconnected (Retrying)';
    setTimeout(connectWebSocket, 2000);
  };

  socket.onerror = (err) => {
    console.error('WebSocket Error:', err);
  };
}

// ── Main Dashboard Update Dispatcher ───────────────────────────────────────
function updateDashboard(state) {
  if (state.odom) {
    currentOdom = state.odom;
    poseDisplay.textContent = `X: ${state.odom.x.toFixed(2)} | Y: ${state.odom.y.toFixed(2)} | Yaw: ${(state.odom.yaw * 180 / Math.PI).toFixed(1)}°`;
    linSpeed.textContent = `${state.odom.linear_speed.toFixed(2)} m/s`;
    angSpeed.textContent = `${state.odom.angular_speed.toFixed(2)} rad/s`;

    // Record trail point if moved > 0.05m
    const lastP = pathHistory[pathHistory.length - 1];
    if (!lastP || Math.hypot(state.odom.x - lastP.x, state.odom.y - lastP.y) > 0.05) {
      pathHistory.push({ x: state.odom.x, y: state.odom.y });
      if (pathHistory.length > 300) pathHistory.shift();
    }
  }

  if (state.speed_limit !== undefined) {
    speedLimit.textContent = `${state.speed_limit.toFixed(2)} m/s`;
  }

  if (state.telemetry) {
    currentTelemetry = state.telemetry;

    // Nav2 Status Badge
    const isNav = state.telemetry.navigation_status?.is_navigating;
    navBadge.textContent = isNav ? 'NAVIGATING' : 'IDLE';
    navBadge.className = `badge ${isNav ? 'badge-success' : 'badge-neutral'}`;

    // Pipeline Stage Indicator
    const stage = state.telemetry.stage || 1;
    pipelineStage.textContent = `Stage ${stage} — ${state.telemetry.narrative || 'Processing ABox Traversal...'}`;

    // Deontic Norm Cards
    updateDeonticSection(state.telemetry);

    // Update Cytoscape Graph Highlights
    updateGraphHighlights(state.telemetry);
  }

  // Draw 2D Gazebo World Canvas
  render2DCanvas();
}

// ── Deontic Section & Fact Chips Updates ──────────────────────────────────
function updateDeonticSection(telemetry) {
  const chain = telemetry.traversal_chain || {};
  const normName = chain.norm || 'Norm_Verify_Identity';
  activeNormName.textContent = normName;

  const normOk = chain.norm_ok !== false;
  deonticStatusBadge.textContent = normOk ? 'PERMITTED' : 'FORBIDDEN';
  deonticStatusBadge.className = `badge ${normOk ? 'badge-success' : 'badge-danger'}`;

  reasonNarrative.textContent = telemetry.narrative || 'Awaiting reasoning cycle evaluation...';

  // Asserted Facts
  const asserted = telemetry.asserted_facts || [];
  if (asserted.length > 0) {
    assertedFactsList.innerHTML = asserted.map(f => `<span class="chip">✓ ${f}</span>`).join('');
  } else {
    assertedFactsList.innerHTML = `<span class="chip chip-empty">No facts asserted yet</span>`;
  }

  // Pending Facts
  const pending = telemetry.pending_facts || [];
  if (pending.length > 0) {
    pendingFactsList.innerHTML = pending.map(f => `<span class="chip" style="color:#f59e0b">⏳ ${f}</span>`).join('');
  } else {
    pendingFactsList.innerHTML = `<span class="chip chip-empty">No pending facts</span>`;
  }
}

// ── Cytoscape.js Ontology Graph Initialization ──────────────────────────────
function initOntologyGraph() {
  cy = cytoscape({
    container: document.getElementById('cy'),

    style: [
      {
        selector: 'node',
        style: {
          'label': 'data(label)',
          'color': '#f1f5f9',
          'font-family': 'JetBrains Mono, monospace',
          'font-size': '10px',
          'text-valign': 'bottom',
          'text-margin-y': 4,
          'background-color': '#1e293b',
          'border-width': 2,
          'border-color': '#475569',
          'width': 28,
          'height': 28
        }
      },
      {
        selector: 'node.sit', style: { 'background-color': '#3b82f6', 'border-color': '#60a5fa' }
      },
      {
        selector: 'node.act', style: { 'background-color': '#8b5cf6', 'border-color': '#a78bfa' }
      },
      {
        selector: 'node.planact', style: { 'background-color': '#ec4899', 'border-color': '#f472b6' }
      },
      {
        selector: 'node.plan', style: { 'background-color': '#10b981', 'border-color': '#34d399' }
      },
      {
        selector: 'node.norm', style: { 'background-color': '#f59e0b', 'border-color': '#fbbf24' }
      },
      {
        selector: 'node.active',
        style: {
          'width': 36,
          'height': 36,
          'border-width': 4,
          'border-color': '#38bdf8',
          'shadow-blur': 25,
          'shadow-color': '#38bdf8',
          'shadow-opacity': 0.8
        }
      },
      {
        selector: 'edge',
        style: {
          'width': 2,
          'line-color': '#334155',
          'target-arrow-color': '#334155',
          'target-arrow-shape': 'triangle',
          'curve-style': 'bezier',
          'label': 'data(label)',
          'font-size': '8px',
          'color': '#64748b'
        }
      },
      {
        selector: 'edge.active-edge',
        style: {
          'width': 3,
          'line-color': '#38bdf8',
          'target-arrow-color': '#38bdf8'
        }
      }
    ],

    elements: [
      // Situations (Stage 1)
      { data: { id: 'sit_cred', label: 'Server_Credentials_Unverified_Sit' }, classes: 'sit' },
      { data: { id: 'sit_lidar', label: 'LiDAR_and_Battery_Unverified_Sit' }, classes: 'sit' },
      { data: { id: 'sit_shelf', label: 'Shelf_Coordinates_Not_Reached_Sit' }, classes: 'sit' },
      { data: { id: 'sit_line', label: 'Line_Coordinates_Not_Reached_Sit' }, classes: 'sit' },
      { data: { id: 'sit_human', label: 'Human_Proximity_Sit' }, classes: 'sit' },

      // AgentActions (Stage 2)
      { data: { id: 'act_cred', label: 'Verify_Server_Credentials' }, classes: 'act' },
      { data: { id: 'act_lidar', label: 'Verify_LiDAR_and_Battery' }, classes: 'act' },
      { data: { id: 'act_shelf', label: 'Drive_To_Shelf_Coordinates' }, classes: 'act' },
      { data: { id: 'act_line', label: 'Drive_To_Line_Coordinates' }, classes: 'act' },
      { data: { id: 'act_speed', label: 'Set_Motor_Velocity_0.5' }, classes: 'act' },

      // PlanActions (Stage 3)
      { data: { id: 'pact_cred', label: 'Plan_Verify_Server' }, classes: 'planact' },
      { data: { id: 'pact_lidar', label: 'Plan_Verify_Sensors' }, classes: 'planact' },
      { data: { id: 'pact_shelf', label: 'Plan_Drive_Shelf' }, classes: 'planact' },
      { data: { id: 'pact_line', label: 'Plan_Drive_Line' }, classes: 'planact' },
      { data: { id: 'pact_speed', label: 'Plan_Slowdown' }, classes: 'planact' },

      // AgentPlans (Stage 4)
      { data: { id: 'plan_1', label: 'Mission_Plan_1' }, classes: 'plan' },
      { data: { id: 'plan_2', label: 'Mission_Plan_2' }, classes: 'plan' },
      { data: { id: 'plan_safe', label: 'Safety_Plan_1' }, classes: 'plan' },

      // Norms (Stage 5)
      { data: { id: 'norm_id', label: 'Norm_Verify_Identity' }, classes: 'norm' },
      { data: { id: 'norm_sen', label: 'Norm_Verify_Sensors' }, classes: 'norm' },
      { data: { id: 'norm_nav', label: 'Norm_Navigate_Warehouse' }, classes: 'norm' },
      { data: { id: 'norm_safe', label: 'Norm_Human_Safety' }, classes: 'norm' },

      // Edges (Bottom-up Traversal Links)
      { data: { source: 'sit_cred', target: 'act_cred', label: 'precondition⁻¹' } },
      { data: { source: 'sit_lidar', target: 'act_lidar', label: 'precondition⁻¹' } },
      { data: { source: 'sit_shelf', target: 'act_shelf', label: 'precondition⁻¹' } },
      { data: { source: 'sit_line', target: 'act_line', label: 'precondition⁻¹' } },
      { data: { source: 'sit_human', target: 'act_speed', label: 'precondition⁻¹' } },

      { data: { source: 'act_cred', target: 'pact_cred', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_lidar', target: 'pact_lidar', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_shelf', target: 'pact_shelf', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_line', target: 'pact_line', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_speed', target: 'pact_speed', label: 'is_implemented_by⁻¹' } },

      { data: { source: 'pact_cred', target: 'plan_1', label: 'contains⁻¹' } },
      { data: { source: 'pact_lidar', target: 'plan_1', label: 'contains⁻¹' } },
      { data: { source: 'pact_shelf', target: 'plan_2', label: 'contains⁻¹' } },
      { data: { source: 'pact_line', target: 'plan_2', label: 'contains⁻¹' } },
      { data: { source: 'pact_speed', target: 'plan_safe', label: 'contains⁻¹' } },

      { data: { source: 'plan_1', target: 'norm_id', label: 'satisfies' } },
      { data: { source: 'plan_2', target: 'norm_nav', label: 'satisfies' } },
      { data: { source: 'plan_safe', target: 'norm_safe', label: 'satisfies' } }
    ],

    layout: {
      name: 'breadthfirst',
      directed: true,
      padding: 20,
      spacingFactor: 1.3
    }
  });
}

let lastLoggedNarrative = "";

function updateGraphHighlights(telemetry) {
  if (!cy) return;
  cy.nodes().removeClass('active');
  cy.edges().removeClass('active-edge');

  const chain = telemetry.traversal_chain || {};
  const activeNodeIds = [];

  // Highlight active situation
  if (chain.situation) {
    const sitNodes = cy.nodes().filter(n => n.data('label') === chain.situation);
    sitNodes.addClass('active');
    sitNodes.forEach(n => activeNodeIds.push(n.id()));
  }

  // Highlight active action
  if (chain.agent_actions && chain.agent_actions.length > 0) {
    chain.agent_actions.forEach(actName => {
      const actNodes = cy.nodes().filter(n => n.data('label') === actName);
      actNodes.addClass('active');
      actNodes.forEach(n => activeNodeIds.push(n.id()));
    });
  }

  // Highlight plan action
  if (chain.plan_action) {
    const pactNodes = cy.nodes().filter(n => n.data('label') === chain.plan_action);
    pactNodes.addClass('active');
    pactNodes.forEach(n => activeNodeIds.push(n.id()));
  }

  // Highlight plan
  if (chain.agent_plan) {
    const planNodes = cy.nodes().filter(n => n.data('label') === chain.agent_plan);
    planNodes.addClass('active');
    planNodes.forEach(n => activeNodeIds.push(n.id()));
  }

  // Highlight norm
  if (chain.norm) {
    const normNodes = cy.nodes().filter(n => n.data('label') === chain.norm);
    normNodes.addClass('active');
    normNodes.forEach(n => activeNodeIds.push(n.id()));
  }

  // Highlight edges connecting active nodes
  cy.edges().forEach(edge => {
    if (activeNodeIds.includes(edge.source().id()) && activeNodeIds.includes(edge.target().id())) {
      edge.addClass('active-edge');
    }
  });

  // Stream telemetry reasoning log to live event stream
  if (telemetry.narrative && telemetry.narrative !== lastLoggedNarrative) {
    lastLoggedNarrative = telemetry.narrative;
    const logType = (chain.norm_ok === false) ? 'warn' : (telemetry.dispatched_action ? 'success' : 'info');
    appendLog(logType, `[Stage ${telemetry.stage || 1}] ${telemetry.narrative}`);
  }
}

// ── 2D Gazebo World Canvas Renderer ─────────────────────────────────────────
function render2DCanvas() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  const scale = 30; // 30 pixels per meter
  const centerX = canvas.width / 2;
  const centerY = canvas.height / 2;

  function toCanvas(x, y) {
    return {
      cx: centerX + x * scale,
      cy: centerY - y * scale // invert Y for canvas orientation
    };
  }

  // 1. Draw Coordinate Grid Lines
  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;

  for (let x = -10; x <= 10; x += 1) {
    const pt = toCanvas(x, 0);
    ctx.beginPath();
    ctx.moveTo(pt.cx, 0);
    ctx.lineTo(pt.cx, canvas.height);
    ctx.stroke();
  }
  for (let y = -10; y <= 10; y += 1) {
    const pt = toCanvas(0, y);
    ctx.beginPath();
    ctx.moveTo(0, pt.cy);
    ctx.lineTo(canvas.width, pt.cy);
    ctx.stroke();
  }

  // 2. Draw Landmark Zones
  Object.values(LANDMARKS).forEach(lm => {
    const pt = toCanvas(lm.x, lm.y);
    ctx.fillStyle = lm.color;
    ctx.beginPath();
    ctx.arc(pt.cx, pt.cy, 8, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = '#94a3b8';
    ctx.font = '10px JetBrains Mono';
    ctx.fillText(lm.name, pt.cx + 12, pt.cy + 4);
  });

  // 3. Draw Robot Odometry Trail History
  if (pathHistory.length > 1) {
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.4)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    pathHistory.forEach((p, idx) => {
      const pt = toCanvas(p.x, p.y);
      if (idx === 0) ctx.moveTo(pt.cx, pt.cy);
      else ctx.lineTo(pt.cx, pt.cy);
    });
    ctx.stroke();
  }

  // 4. Draw Robot Pose & Directional Vector
  const rPt = toCanvas(currentOdom.x, currentOdom.y);

  // Robot Outer Body
  ctx.fillStyle = '#38bdf8';
  ctx.beginPath();
  ctx.arc(rPt.cx, rPt.cy, 12, 0, Math.PI * 2);
  ctx.fill();

  // Heading Vector Line
  const arrowLength = 20;
  const hx = rPt.cx + Math.cos(currentOdom.yaw) * arrowLength;
  const hy = rPt.cy - Math.sin(currentOdom.yaw) * arrowLength; // inverted Y

  ctx.strokeStyle = '#ffffff';
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(rPt.cx, rPt.cy);
  ctx.lineTo(hx, hy);
  ctx.stroke();
}

// ── Manual Situation Trigger Action ─────────────────────────────────────────
triggerBtn.addEventListener('click', () => {
  const selectedSit = situationSelect.value;
  if (!selectedSit) return;

  fetch('/api/trigger_situation', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ situation: selectedSit })
  })
  .then(res => res.json())
  .then(data => {
    appendLog('warn', `Manual Situation Injected: ${selectedSit}`);
  })
  .catch(err => {
    console.error('Trigger Error:', err);
  });
});

clearLogBtn.addEventListener('click', () => {
  logStream.innerHTML = '';
});

function appendLog(type, msg) {
  const timeStr = new Date().toLocaleTimeString();
  const entry = document.createElement('div');
  entry.className = `log-entry ${type}-entry`;
  entry.innerHTML = `<span class="log-time">[${timeStr}]</span><span class="log-msg">${msg}</span>`;
  logStream.appendChild(entry);
  logStream.scrollTop = logStream.scrollHeight;
}

// ── Teleop Control Functions & Event Listeners ─────────────────────────────
const TELEOP_SPEEDS = { linear: 0.5, angular: 1.0 };

function sendTeleop(linX, angZ) {
  const payload = { type: 'teleop', linear_x: linX, angular_z: angZ };
  if (socket && socket.readyState === WebSocket.OPEN) {
    socket.send(JSON.stringify(payload));
  } else {
    fetch('/api/teleop', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ linear_x: linX, angular_z: angZ })
    }).catch(e => console.error('Teleop POST error:', e));
  }
}

// D-Pad Button Bindings
document.getElementById('btnFwd')?.addEventListener('click', () => sendTeleop(TELEOP_SPEEDS.linear, 0.0));
document.getElementById('btnBack')?.addEventListener('click', () => sendTeleop(-TELEOP_SPEEDS.linear, 0.0));
document.getElementById('btnLeft')?.addEventListener('click', () => sendTeleop(0.0, TELEOP_SPEEDS.angular));
document.getElementById('btnRight')?.addEventListener('click', () => sendTeleop(0.0, -TELEOP_SPEEDS.angular));
document.getElementById('btnStop')?.addEventListener('click', () => sendTeleop(0.0, 0.0));

// Keyboard Key Listeners (WASD & Arrow Keys)
window.addEventListener('keydown', (e) => {
  if (document.activeElement.tagName === 'INPUT' || document.activeElement.tagName === 'SELECT') return;

  const key = e.key.toLowerCase();
  if (key === 'w' || e.key === 'ArrowUp') {
    sendTeleop(TELEOP_SPEEDS.linear, 0.0);
    e.preventDefault();
  } else if (key === 'x' || e.key === 'ArrowDown') {
    sendTeleop(-TELEOP_SPEEDS.linear, 0.0);
    e.preventDefault();
  } else if (key === 'a' || e.key === 'ArrowLeft') {
    sendTeleop(0.0, TELEOP_SPEEDS.angular);
    e.preventDefault();
  } else if (key === 'd' || e.key === 'ArrowRight') {
    sendTeleop(0.0, -TELEOP_SPEEDS.angular);
    e.preventDefault();
  } else if (key === 's' || e.key === ' ' || key === 'spacebar') {
    sendTeleop(0.0, 0.0);
    e.preventDefault();
  }
});

// ── Initialize App ─────────────────────────────────────────────────────────
document.addEventListener('DOMContentLoaded', () => {
  initOntologyGraph();
  connectWebSocket();
  requestAnimationFrame(function animate() {
    render2DCanvas();
    requestAnimationFrame(animate);
  });
});
