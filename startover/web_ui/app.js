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

let currentTelemetry = {};

// ── DOM Element References ─────────────────────────────────────────────────
const wsDot = document.getElementById('wsDot');
const wsStatusText = document.getElementById('wsStatusText');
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

// Chain step DOM elements
const chainSit = document.getElementById('chainSit');
const chainAct = document.getElementById('chainAct');
const chainPAct = document.getElementById('chainPAct');
const chainPlan = document.getElementById('chainPlan');
const chainNorm = document.getElementById('chainNorm');

// Status Bar & Inspector DOM references
const vetoBadge = document.getElementById('vetoBadge');
const vetoText = document.getElementById('vetoText');
const speedLimitVal = document.getElementById('speedLimitVal');
const activeSitVal = document.getElementById('activeSitVal');

const nodeInspector = document.getElementById('nodeInspector');
const inspectorTitle = document.getElementById('inspectorTitle');
const inspectorType = document.getElementById('inspectorType');
const inspectorStage = document.getElementById('inspectorStage');
const inspectorStatus = document.getElementById('inspectorStatus');
const inspectorDesc = document.getElementById('inspectorDesc');
const inspectorEdges = document.getElementById('inspectorEdges');
const closeInspectorBtn = document.getElementById('closeInspectorBtn');
const transitionPanel = document.getElementById('transitionPanel');

// ── Navbar Tab Routing ─────────────────────────────────────────────────────
function initNavbar() {
  const tabs = document.querySelectorAll('.nav-tab');
  const pages = document.querySelectorAll('.page-view');

  tabs.forEach(tab => {
    tab.addEventListener('click', () => {
      const targetId = tab.getAttribute('data-target');

      tabs.forEach(t => t.classList.remove('active'));
      pages.forEach(p => p.classList.remove('active'));

      tab.classList.add('active');
      const targetPage = document.getElementById(targetId);
      if (targetPage) {
        targetPage.classList.add('active');
      }

      // If switching to OWL Graph page, resize and fit Cytoscape view
      if (targetId === 'page-graph' && cy) {
        setTimeout(() => {
          cy.resize();
          cy.fit();
        }, 50);
      }
    });
  });
}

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
  if (state.ontology_graph && state.ontology_graph.nodes && state.ontology_graph.nodes.length > 0) {
    if (!dynamicGraphLoaded) {
      loadDynamicOntologyGraph(state.ontology_graph);
      populateDynamicSituations(state.ontology_graph);
    }
  }

  // Live Status Bar Indicators
  if (state.ontology_veto !== undefined) {
    if (state.ontology_veto) {
      vetoBadge.textContent = 'VETO ACTIVE';
      vetoBadge.className = 'status-badge badge-veto';
      vetoText.textContent = 'Forward Motion BLOCKED';
    } else {
      vetoBadge.textContent = 'SAFETY OK';
      vetoBadge.className = 'status-badge badge-clear';
      vetoText.textContent = 'Motion Unrestricted';
    }
  }

  if (state.speed_limit !== undefined && speedLimitVal) {
    speedLimitVal.textContent = `${state.speed_limit} m/s`;
  }

  if (state.active_situation !== undefined && activeSitVal) {
    activeSitVal.textContent = state.active_situation;
  }

  if (state.telemetry) {
    currentTelemetry = state.telemetry;

    // Pipeline Stage Indicator
    const stage = state.telemetry.stage || 1;
    pipelineStage.textContent = `Stage ${stage} — ${state.telemetry.narrative || 'Processing ABox Traversal...'}`;

    // Deontic Norm Cards & Traversal Breakdown
    updateDeonticSection(state.telemetry);

    // Update Cytoscape Graph Highlights
    updateGraphHighlights(state.telemetry);

    // OWL-driven transition countdown and escalation banner
    updateTransitionPanel(state.telemetry);
  }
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

  // Traversal Chain Flow Breakdown
  if (chainSit) chainSit.textContent = chain.situation || '—';
  if (chainAct) chainAct.textContent = (chain.agent_actions && chain.agent_actions.length > 0) ? chain.agent_actions.join(', ') : '—';
  if (chainPAct) chainPAct.textContent = chain.plan_action || '—';
  if (chainPlan) chainPlan.textContent = chain.agent_plan || '—';
  if (chainNorm) chainNorm.textContent = chain.norm || '—';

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

// ── Dynamic OWL Ontology Graph Loader ─────────────────────────────────────
let dynamicGraphLoaded = false;

function loadDynamicOntologyGraph(graphData) {
  if (!cy || !graphData || !graphData.nodes || graphData.nodes.length === 0) return;

  const cyElements = [];

  graphData.nodes.forEach(n => {
    // Build extra classes from OWL metadata
    let extraClasses = n.category;
    if (n.is_one_shot) extraClasses += ' one-shot';
    if (n.maintains_speed_cap) extraClasses += ' speed-cap';
    if (n.timeout_sec != null) extraClasses += ' timed-sit';
    if (n.requires_fact) extraClasses += ' fact-sit';

    cyElements.push({
      data: {
        id: n.id, label: n.label,
        timeout_sec: n.timeout_sec || null,
        requires_fact: n.requires_fact || null,
        maintains_speed_cap: n.maintains_speed_cap || false,
        is_one_shot: n.is_one_shot || false
      },
      classes: extraClasses
    });
  });

  graphData.edges.forEach(e => {
    // Add edge_class ("transition") and trigger ("timeout"/"fact") as CSS classes
    let edgeClasses = '';
    if (e.edge_class) edgeClasses += e.edge_class;
    if (e.trigger) edgeClasses += ' ' + e.trigger;
    cyElements.push({
      data: { source: e.source, target: e.target, label: e.label },
      classes: edgeClasses.trim()
    });
  });

  cy.json({ elements: cyElements });
  cy.layout({
    name: 'breadthfirst',
    directed: true,
    padding: 25,
    spacingFactor: 1.4
  }).run();

  dynamicGraphLoaded = true;
  console.log(`[app.js] Dynamic OWL Ontology Graph Loaded: ${graphData.nodes.length} nodes, ${graphData.edges.length} edges`);
}

function populateDynamicSituations(graphData) {
  if (!graphData || !graphData.nodes) return;
  const sitNodes = graphData.nodes.filter(n => n.category === 'sit');
  if (sitNodes.length === 0) return;

  const currentVal = situationSelect.value;
  situationSelect.innerHTML = sitNodes.map(s => `<option value="${s.id}">${s.label}</option>`).join('');
  if (currentVal && sitNodes.some(s => s.id === currentVal)) {
    situationSelect.value = currentVal;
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
      { selector: 'node.sit',     style: { 'background-color': '#3b82f6', 'border-color': '#60a5fa' } },
      { selector: 'node.act',     style: { 'background-color': '#8b5cf6', 'border-color': '#a78bfa' } },
      { selector: 'node.planact', style: { 'background-color': '#ec4899', 'border-color': '#f472b6' } },
      { selector: 'node.plan',    style: { 'background-color': '#10b981', 'border-color': '#34d399' } },
      { selector: 'node.norm',    style: { 'background-color': '#f59e0b', 'border-color': '#fbbf24' } },
      // OWL-metadata badges
      { selector: 'node.timed-sit',  style: { 'border-color': '#f97316', 'border-width': 3 } },
      { selector: 'node.fact-sit',   style: { 'border-color': '#a855f7', 'border-width': 3 } },
      { selector: 'node.speed-cap',  style: { 'border-style': 'double', 'border-color': '#06b6d4' } },
      { selector: 'node.one-shot',   style: { 'border-style': 'dashed',  'border-color': '#d946ef' } },
      {
        selector: 'node.active',
        style: {
          'width': 36, 'height': 36,
          'border-width': 4, 'border-color': '#38bdf8',
          'shadow-blur': 25, 'shadow-color': '#38bdf8', 'shadow-opacity': 0.8
        }
      },
      {
        selector: 'edge',
        style: {
          'width': 2, 'line-color': '#334155',
          'target-arrow-color': '#334155', 'target-arrow-shape': 'triangle',
          'curve-style': 'bezier',
          'label': 'data(label)', 'font-size': '8px', 'color': '#64748b'
        }
      },
      {
        selector: 'edge.active-edge',
        style: { 'width': 3, 'line-color': '#38bdf8', 'target-arrow-color': '#38bdf8' }
      },
      // Transition edges (nep:succeeds) rendered as dashed arrows
      {
        selector: 'edge.transition',
        style: {
          'line-style': 'dashed', 'line-dash-pattern': [8, 4],
          'width': 2.5, 'curve-style': 'unbundled-bezier',
          'control-point-distances': [60], 'control-point-weights': [0.5],
          'target-arrow-shape': 'triangle', 'font-size': '8px'
        }
      },
      // Timeout transitions — orange
      {
        selector: 'edge.transition.timeout',
        style: { 'line-color': '#f97316', 'target-arrow-color': '#f97316', 'color': '#f97316' }
      },
      // Fact-driven transitions — purple
      {
        selector: 'edge.transition.fact',
        style: { 'line-color': '#a855f7', 'target-arrow-color': '#a855f7', 'color': '#a855f7' }
      }
    ],

    elements: [
      // Situations (Stage 1)
      { data: { id: 'sit_auth', label: 'Authorization_Required_Sit' }, classes: 'sit' },
      { data: { id: 'sit_startup', label: 'System_Startup_Sit' }, classes: 'sit' },
      { data: { id: 'sit_base', label: 'At_Base_Station_Sit' }, classes: 'sit' },
      { data: { id: 'sit_human', label: 'Human_Proximity_Sit' }, classes: 'sit' },
      { data: { id: 'sit_obstacle', label: 'Restricted_Zone_Path_Sit' }, classes: 'sit' },
      { data: { id: 'sit_holding', label: 'Holding_Box_Sit' }, classes: 'sit' },
      { data: { id: 'sit_mission', label: 'Mission_Complete_Sit' }, classes: 'sit' },

      // AgentActions (Stage 2)
      { data: { id: 'act_cred', label: 'Verify_Server_Credentials' }, classes: 'act' },
      { data: { id: 'act_sensors', label: 'Verify_LiDAR_and_Battery' }, classes: 'act' },
      { data: { id: 'act_shelf', label: 'Drive_To_Shelf_Coordinates' }, classes: 'act' },
      { data: { id: 'act_speed', label: 'Set_Motor_Velocity_0.5' }, classes: 'act' },
      { data: { id: 'act_reroute', label: 'Calculate_New_Trajectory' }, classes: 'act' },
      { data: { id: 'act_line', label: 'Drive_To_Line_Coordinates' }, classes: 'act' },
      { data: { id: 'act_log', label: 'Write_Mission_Text_File' }, classes: 'act' },

      // PlanActions (Stage 3)
      { data: { id: 'pact_auth', label: 'Authorization_Verification' }, classes: 'planact' },
      { data: { id: 'pact_sensors', label: 'System_Health_Check' }, classes: 'planact' },
      { data: { id: 'pact_shelf', label: 'Movement_To' }, classes: 'planact' },
      { data: { id: 'pact_speed', label: 'Reduce_Speed_Instruction' }, classes: 'planact' },
      { data: { id: 'pact_reroute', label: 'Reroute_Path_Instruction' }, classes: 'planact' },
      { data: { id: 'pact_line', label: 'Movement_From' }, classes: 'planact' },
      { data: { id: 'pact_log', label: 'Log_Mission_Data' }, classes: 'planact' },

      // AgentPlans (Stage 4)
      { data: { id: 'plan_init', label: 'Initialization_Plan' }, classes: 'plan' },
      { data: { id: 'plan_shelf', label: 'Transport_To_Shelf_Plan' }, classes: 'plan' },
      { data: { id: 'plan_safe', label: 'Safe_Passage_Plan' }, classes: 'plan' },
      { data: { id: 'plan_zone', label: 'Zone_Avoidance_Plan' }, classes: 'plan' },
      { data: { id: 'plan_delivery', label: 'Delivery_And_Log_Plan' }, classes: 'plan' },

      // Norms (Stage 5)
      { data: { id: 'norm_task', label: 'Accept_Task_Assignments_Norm' }, classes: 'norm' },
      { data: { id: 'norm_effort', label: 'Complete_Task_With_Best_Effort_Norm' }, classes: 'norm' },
      { data: { id: 'norm_yield', label: 'Yield_To_Human_Norm' }, classes: 'norm' },
      { data: { id: 'norm_zone', label: 'Do_Not_Enter_Restricted_Area_Norm' }, classes: 'norm' },

      // Edges (Bottom-up Traversal Links)
      { data: { source: 'sit_auth', target: 'act_cred', label: 'has_precondition⁻¹' } },
      { data: { source: 'sit_startup', target: 'act_sensors', label: 'has_precondition⁻¹' } },
      { data: { source: 'sit_base', target: 'act_shelf', label: 'has_precondition⁻¹' } },
      { data: { source: 'sit_human', target: 'act_speed', label: 'has_precondition⁻¹' } },
      { data: { source: 'sit_obstacle', target: 'act_reroute', label: 'has_precondition⁻¹' } },
      { data: { source: 'sit_holding', target: 'act_line', label: 'has_precondition⁻¹' } },
      { data: { source: 'sit_mission', target: 'act_log', label: 'has_precondition⁻¹' } },

      { data: { source: 'act_cred', target: 'pact_auth', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_sensors', target: 'pact_sensors', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_shelf', target: 'pact_shelf', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_speed', target: 'pact_speed', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_reroute', target: 'pact_reroute', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_line', target: 'pact_line', label: 'is_implemented_by⁻¹' } },
      { data: { source: 'act_log', target: 'pact_log', label: 'is_implemented_by⁻¹' } },

      { data: { source: 'pact_auth', target: 'plan_init', label: 'contains⁻¹' } },
      { data: { source: 'pact_sensors', target: 'plan_init', label: 'contains⁻¹' } },
      { data: { source: 'pact_shelf', target: 'plan_shelf', label: 'contains⁻¹' } },
      { data: { source: 'pact_speed', target: 'plan_safe', label: 'contains⁻¹' } },
      { data: { source: 'pact_reroute', target: 'plan_zone', label: 'contains⁻¹' } },
      { data: { source: 'pact_line', target: 'plan_delivery', label: 'contains⁻¹' } },
      { data: { source: 'pact_log', target: 'plan_delivery', label: 'contains⁻¹' } },

      { data: { source: 'plan_init', target: 'norm_task', label: 'satisfies' } },
      { data: { source: 'plan_shelf', target: 'norm_effort', label: 'satisfies' } },
      { data: { source: 'plan_safe', target: 'norm_yield', label: 'satisfies' } },
      { data: { source: 'plan_zone', target: 'norm_zone', label: 'satisfies' } },
      { data: { source: 'plan_delivery', target: 'norm_effort', label: 'satisfies' } }
    ],

    layout: {
      name: 'breadthfirst',
      directed: true,
      padding: 20,
      spacingFactor: 1.3
    }
  });

  // Tap listener to show Node Inspector
  cy.on('tap', 'node', function(evt) {
    const node = evt.target;
    showNodeInspector(node);
  });

  cy.on('tap', function(evt) {
    if (evt.target === cy) {
      hideNodeInspector();
    }
  });
}

function showNodeInspector(node) {
  if (!nodeInspector) return;
  const data = node.data();
  const classes = node.classes() || [];

  let categoryName = 'Individual';
  let stageName = 'Stage 1 — Perception';
  let badgeClass = 'badge-sit';

  if (classes.includes('sit')) {
    categoryName = 'Situation';
    stageName = 'Stage 1 — Perception / Entry Point';
    badgeClass = 'badge-sit';
  } else if (classes.includes('act')) {
    categoryName = 'AgentAction';
    stageName = 'Stage 2 — Concrete Motor Action';
    badgeClass = 'badge-act';
  } else if (classes.includes('planact')) {
    categoryName = 'PlanAction';
    stageName = 'Stage 3 — Abstract Task Step';
    badgeClass = 'badge-planact';
  } else if (classes.includes('plan')) {
    categoryName = 'AgentPlan';
    stageName = 'Stage 4 — Mission Strategy';
    badgeClass = 'badge-plan';
  } else if (classes.includes('norm')) {
    categoryName = 'Deontic Norm';
    stageName = 'Stage 5 — Ethical Authorization';
    badgeClass = 'badge-norm';
  }

  const isActive = node.hasClass('active');
  const connectedEdges = node.connectedEdges();

  inspectorTitle.textContent = data.label || data.id;
  inspectorType.textContent = categoryName;
  inspectorType.className = `inspector-value badge ${badgeClass}`;
  inspectorStage.textContent = stageName;

  inspectorStatus.textContent = isActive ? 'ACTIVE' : 'Inactive';
  inspectorStatus.className = `inspector-value badge ${isActive ? 'badge-success' : 'badge-inactive'}`;

  inspectorDesc.textContent = getOntologyNodeDescription(data.id, categoryName);

  if (connectedEdges.length > 0) {
    inspectorEdges.innerHTML = connectedEdges.map(e => {
      const targetLabel = e.target().data('label');
      const edgeLabel = e.data('label') || 'relates';
      return `<span class="chip">${edgeLabel} → ${targetLabel}</span>`;
    }).join('');
  } else {
    inspectorEdges.innerHTML = '<span class="chip chip-empty">No connected relations</span>';
  }

  nodeInspector.classList.remove('collapsed');
}

function hideNodeInspector() {
  if (nodeInspector) {
    nodeInspector.classList.add('collapsed');
  }
}

function getOntologyNodeDescription(nodeId, category) {
  const descriptions = {
    'Authorization_Required_Sit': 'Triggered on startup when robot identity requires server handshake.',
    'System_Startup_Sit': 'Triggered when ROS 2 nodes initialize and perform health diagnostics.',
    'At_Base_Station_Sit': 'Robot is stationed at charging/home base awaiting mission dispatch.',
    'Human_Proximity_Sit': 'Triggered when a human worker is detected within 2.5 meters safety radius.',
    'Restricted_Zone_Path_Sit': 'Triggered when an obstacle or restricted zone lies directly on robot trajectory.',
    'Holding_Box_Sit': 'Robot has picked up payload box and is transporting it.',
    'Mission_Complete_Sit': 'Robot has arrived at destination and task is completed.',
    'Calculate_New_Trajectory': 'Computes an alternative detour path avoiding blocked grid cells.',
    'Set_Motor_Velocity_0.5': 'Clamps maximum robot speed to 0.3-0.5 m/s near humans.',
    'Yield_To_Human_Norm': 'Deontic Norm: Robot MUST yield right of way and slow down near human operators.',
    'Do_Not_Enter_Restricted_Area_Norm': 'Deontic Norm: Robot MUST NOT cross into restricted or blocked zones.'
  };
  return descriptions[nodeId] || `${category} OWL individual: ${nodeId}. Evaluated during bottom-up ABox reasoning cycle.`;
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

// ── OWL Transition Panel: countdown timers + escalation banners ──────────────
// Reads situation_transitions and last_escalation from telemetry.
// Reflects what is declared in the OWL ABox — no situation names hardcoded here.
let lastEscalationAt = 0;

function updateTransitionPanel(telemetry) {
  if (!transitionPanel) return;

  const transitions = telemetry.situation_transitions || {};
  const esc = telemetry.last_escalation || {};

  // ─ Live countdown rows ─────────────────────────────────────────
  // Build rows from the situation_transitions map (sit name → elapsed seconds).
  // The OWL graph data already loaded into Cytoscape holds the timeout_sec per node.
  const rows = Object.entries(transitions).map(([sit, elapsed]) => {
    const node = cy ? cy.getElementById(sit) : null;
    const timeoutSec = node ? node.data('timeout_sec') : null;
    const reqFact = node ? node.data('requires_fact') : null;

    if (timeoutSec != null) {
      const remaining = Math.max(0, timeoutSec - elapsed);
      const pct = Math.min(100, (elapsed / timeoutSec) * 100);
      const color = pct > 80 ? '#ef4444' : pct > 50 ? '#f97316' : '#38bdf8';
      return `
        <div class="transition-row">
          <span class="tr-sit">⏱ ${sit}</span>
          <div class="tr-bar-wrap">
            <div class="tr-bar" style="width:${pct.toFixed(1)}%;background:${color}"></div>
          </div>
          <span class="tr-label">${elapsed.toFixed(1)}s / ${timeoutSec}s → ${remaining.toFixed(1)}s left</span>
        </div>`;
    } else if (reqFact) {
      const done = (telemetry.asserted_facts || []).includes(reqFact);
      return `
        <div class="transition-row">
          <span class="tr-sit">🔑 ${sit}</span>
          <span class="tr-label fact-trigger ${done ? 'fact-done' : ''}">
            awaiting fact: <b>${reqFact}</b> ${done ? '✔ READY' : ''}
          </span>
        </div>`;
    }
    return '';
  }).filter(Boolean).join('');

  const countdownDiv = document.getElementById('transitionCountdowns');
  if (countdownDiv) countdownDiv.innerHTML = rows || '<span class="chip chip-empty">No active timed transitions</span>';

  // ─ Escalation flash banner ──────────────────────────────────
  const escBanner = document.getElementById('escalationBanner');
  if (escBanner && esc.at && esc.at !== lastEscalationAt) {
    lastEscalationAt = esc.at;
    const triggerInfo = esc.trigger === 'timeout'
      ? `⏱ ${esc.elapsed_sec}s ≥ ${esc.timeout_sec}s timeout`
      : `🔑 fact '${esc.fact}' asserted`;
    escBanner.innerHTML =
      `<span class="esc-arrow">⚡ ESCALATION:</span> <b>${esc.from}</b> → <b>${esc.to}</b> — ${triggerInfo}`;
    escBanner.classList.add('flash');
    appendLog('warn', `[ONTO-ESCALATE] ${esc.from} → ${esc.to} (${triggerInfo})`);
    setTimeout(() => escBanner.classList.remove('flash'), 4000);
  }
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

// ── Initialize App ─────────────────────────────────────────────────────────
document.addEventListener('DOMContentLoaded', () => {
  initNavbar();
  initOntologyGraph();
  connectWebSocket();

  if (closeInspectorBtn) {
    closeInspectorBtn.addEventListener('click', hideNodeInspector);
  }

  document.querySelectorAll('.btn-layout').forEach(btn => {
    btn.addEventListener('click', () => {
      const layoutName = btn.getAttribute('data-layout');
      document.querySelectorAll('.btn-layout').forEach(b => b.classList.remove('active'));
      btn.classList.add('active');

      if (cy) {
        let layoutOpts = { name: layoutName, directed: true, padding: 25 };
        if (layoutName === 'breadthfirst') {
          layoutOpts.spacingFactor = 1.3;
        } else if (layoutName === 'concentric') {
          layoutOpts.spacingFactor = 1.1;
        }
        cy.layout(layoutOpts).run();
      }
    });
  });
});

