import * as THREE from "three";
import { DronePhysics } from "./physics.js";

const WS_URL = "ws://127.0.0.1:8765";
const WS_STATE_MAX_AGE_MS = 600;
const NORMALIZED_FIELDS = [
  "forward_backward",
  "left_right",
  "yaw_rate",
  "altitude",
];
const physics = new DronePhysics();
const elements = {
  websocketStatus: document.querySelector("#websocket-status"),
  serialStatus: document.querySelector("#serial-status"),
  sensorStatus: document.querySelector("#sensor-status"),
  flightMode: document.querySelector("#flight-mode"),
  armState: document.querySelector("#arm-state"),
  neutralButton: document.querySelector("#neutral-button"),
  emergencyButton: document.querySelector("#emergency-button"),
  resetButton: document.querySelector("#reset-button"),
  throttleUp: document.querySelector("#throttle-up"),
  throttleDown: document.querySelector("#throttle-down"),
  keyboardTestButton: document.querySelector("#keyboard-test-button"),
  sensitivity: document.querySelector("#sensitivity"),
  sensitivityValue: document.querySelector("#sensitivity-value"),
  deadZone: document.querySelector("#dead-zone"),
  deadZoneValue: document.querySelector("#dead-zone-value"),
  fullScale: document.querySelector("#full-scale"),
  fullScaleValue: document.querySelector("#full-scale-value"),
  smoothing: document.querySelector("#smoothing"),
  smoothingValue: document.querySelector("#smoothing-value"),
  notice: document.querySelector("#notice"),
  roll: document.querySelector("#roll"),
  pitch: document.querySelector("#pitch"),
  yaw: document.querySelector("#yaw"),
  yawSource: document.querySelector("#yaw-source"),
  forwardCommand: document.querySelector("#forward-command"),
  lateralCommand: document.querySelector("#lateral-command"),
  yawCommand: document.querySelector("#yaw-command"),
  throttleCommand: document.querySelector("#throttle-command"),
  rawRoll: document.querySelector("#raw-roll"),
  rawPitch: document.querySelector("#raw-pitch"),
  rawYaw: document.querySelector("#raw-yaw"),
  neutralRoll: document.querySelector("#neutral-roll"),
  neutralPitch: document.querySelector("#neutral-pitch"),
  neutralYaw: document.querySelector("#neutral-yaw"),
  calibratedRoll: document.querySelector("#calibrated-roll"),
  calibratedPitch: document.querySelector("#calibrated-pitch"),
  calibratedYaw: document.querySelector("#calibrated-yaw"),
  relativeRoll: document.querySelector("#relative-roll"),
  relativePitch: document.querySelector("#relative-pitch"),
  normalizedForward: document.querySelector("#normalized-forward"),
  normalizedLateral: document.querySelector("#normalized-lateral"),
  normalizedYaw: document.querySelector("#normalized-yaw"),
  normalizedAltitude: document.querySelector("#normalized-altitude"),
  debugSource: document.querySelector("#debug-source"),
  altitude: document.querySelector("#altitude"),
  speed: document.querySelector("#speed"),
  packetSequence: document.querySelector("#packet-sequence"),
  packetAge: document.querySelector("#packet-age"),
  comPort: document.querySelector("#com-port"),
  sequenceGaps: document.querySelector("#sequence-gaps"),
  invalidLines: document.querySelector("#invalid-lines"),
  attitudeHorizon: document.querySelector("#attitude-horizon"),
  sceneContainer: document.querySelector("#scene-container"),
  sceneError: document.querySelector("#scene-error"),
  linkWarning: document.querySelector("#link-warning"),
};

let socket;
let socketConnected = false;
let currentState = null;
let lastStateAt = 0;
let retryDelay = 500;
let lastAnimationAt = 0;
let noticeTimer;
let lastLoggedPacket = null;
let lastInvalidMessage = null;
let keyboardTestEnabled = false;
let keyboardTestEmergencyStopped = false;
const keyboardTestControls = {
  forward_backward: 0,
  left_right: 0,
  yaw_rate: 0,
  altitude: 0,
};
const pressedTestKeys = new Set();

function showNotice(message, isError = false) {
  elements.notice.textContent = message;
  elements.notice.className = `notice${isError ? " error" : " success"}`;
  clearTimeout(noticeTimer);
  noticeTimer = setTimeout(() => {
    elements.notice.className = "notice";
  }, 3500);
}

function sendCommand(action, details = {}) {
  if (!socketConnected || !socket || socket.readyState !== WebSocket.OPEN) {
    showNotice("WebSocket bridge is disconnected.", true);
    return;
  }
  socket.send(JSON.stringify({ action, ...details }));
}

function setWebSocketStatus(connected, message) {
  elements.websocketStatus.className = `connection-chip ${connected ? "online" : "offline"}`;
  elements.websocketStatus.lastElementChild.textContent = message;
}

function validNullableVector(value) {
  return value === null || (
    value !== null
    && typeof value === "object"
    && (
      ["roll_deg", "pitch_deg", "yaw_deg"].every(
        (key) => typeof value[key] === "number" && Number.isFinite(value[key]),
      )
      || ["roll_deg", "pitch_deg", "yaw_deg"].every(
        (key) => value[key] === null,
      )
    )
  );
}

function validateStateMessage(message) {
  if (
    !message
    || message.type !== "state"
    || typeof message.control_valid !== "boolean"
    || typeof message.telemetry_fresh !== "boolean"
    || typeof message.serial_connected !== "boolean"
    || typeof message.emergency_stopped !== "boolean"
    || typeof message.armed !== "boolean"
    || typeof message.magnetic_heading_used !== "boolean"
    || typeof message.transmission_error_seen !== "boolean"
    || typeof message.flight_mode !== "string"
    || !(message.serial_port === null || typeof message.serial_port === "string")
    || !(message.telemetry_age_ms === null || (
      Number.isFinite(message.telemetry_age_ms) && message.telemetry_age_ms >= 0
    ))
    || !(message.sequence === null || Number.isInteger(message.sequence))
    || !Number.isInteger(message.generation)
    || !Number.isInteger(message.sequence_gaps)
    || !Number.isInteger(message.invalid_lines)
    || !message.orientation
    || !message.commands_normalized
  ) {
    throw new Error("State is missing required connection or control fields.");
  }
  if (
    !validNullableVector(message.orientation)
    || !validNullableVector(message.raw_orientation)
    || !validNullableVector(message.neutral_reference)
    || !validNullableVector(message.calibrated_orientation)
    || !validNullableVector(message.relative_orientation)
  ) {
    throw new Error("State contains invalid orientation fields.");
  }
  for (const field of NORMALIZED_FIELDS) {
    const value = message.commands_normalized[field];
    if (typeof value !== "number" || !Number.isFinite(value)) {
      throw new Error(`State is missing numeric command '${field}'.`);
    }
    const minimum = field === "altitude" ? 0 : -1;
    if (value < minimum || value > 1) {
      throw new Error(`Command '${field}' is outside its normalized range.`);
    }
    if (!message.control_valid && value !== 0) {
      throw new Error(`Invalid control state contains nonzero '${field}'.`);
    }
  }
  if (
    !message.mapping_config
    || !["dead_zone_deg", "full_scale_tilt_deg", "sensitivity", "smoothing_seconds"]
      .every((key) => Number.isFinite(message.mapping_config[key]))
  ) {
    throw new Error("State is missing valid mapping configuration.");
  }
  const config = message.mapping_config;
  if (
    config.dead_zone_deg < 0
    || config.dead_zone_deg > 10
    || config.full_scale_tilt_deg <= config.dead_zone_deg
    || config.full_scale_tilt_deg > 90
    || config.sensitivity < 0.25
    || config.sensitivity > 2
    || config.smoothing_seconds < 0
    || config.smoothing_seconds > 1
  ) {
    throw new Error("State contains out-of-range gesture mapping settings.");
  }
}

function showClientFailsafe(mode, message) {
  const localEmergency = keyboardTestEmergencyStopped || currentState?.emergency_stopped;
  const keyboardActive = keyboardTestEnabled && !localEmergency;
  elements.flightMode.textContent = localEmergency ? "EMERGENCY STOP" : keyboardActive ? "KEYBOARD TEST" : mode;
  elements.flightMode.className = `flight-mode ${
    localEmergency ? "mode-emergency-stop" : keyboardActive ? "mode-armed" : "mode-failsafe"
  }`;
  elements.armState.textContent = localEmergency
    ? "EMERGENCY STOP"
    : keyboardActive ? "TEST INPUT" : "FAILSAFE";
  elements.armState.className = `small-status ${
    localEmergency ? "danger" : keyboardActive ? "online" : "danger"
  }`;
  elements.sensorStatus.textContent = "NO FRESH DATA";
  elements.sensorStatus.className = "small-status danger";
  elements.roll.textContent = "—";
  elements.pitch.textContent = "—";
  elements.yaw.textContent = "—";
  elements.yawSource.textContent = "Telemetry unavailable";
  const debugCommands = keyboardActive
    ? keyboardTestControls
    : { forward_backward: 0, left_right: 0, yaw_rate: 0, altitude: 0 };
  updateMovementReadouts(debugCommands);
  elements.rawRoll.textContent = "—";
  elements.rawPitch.textContent = "—";
  elements.rawYaw.textContent = "—";
  elements.neutralRoll.textContent = "—";
  elements.neutralPitch.textContent = "—";
  elements.neutralYaw.textContent = "—";
  elements.calibratedRoll.textContent = "—";
  elements.calibratedPitch.textContent = "—";
  elements.calibratedYaw.textContent = "—";
  elements.relativeRoll.textContent = "—";
  elements.relativePitch.textContent = "—";
  elements.normalizedForward.textContent = formatNormalized(debugCommands.forward_backward);
  elements.normalizedLateral.textContent = formatNormalized(debugCommands.left_right);
  elements.normalizedYaw.textContent = formatNormalized(debugCommands.yaw_rate);
  elements.normalizedAltitude.textContent = debugCommands.altitude.toFixed(2);
  elements.debugSource.textContent = keyboardActive
    ? "KEYBOARD TEST"
    : localEmergency ? "EMERGENCY STOP" : "NO LINK";
  elements.packetAge.textContent = "—";
  elements.attitudeHorizon.style.transform = "rotate(0deg) translateY(0px)";
  elements.neutralButton.disabled = true;
  elements.throttleUp.disabled = true;
  elements.throttleDown.disabled = true;
  elements.linkWarning.textContent = keyboardActive
    ? `Keyboard test is active; sensor commands are bypassed. ${message}`
    : message;
}

function connectWebSocket() {
  socket = new WebSocket(WS_URL);
  socket.addEventListener("open", () => {
    socketConnected = true;
    currentState = null;
    lastStateAt = 0;
    lastLoggedPacket = null;
    retryDelay = 500;
    setWebSocketStatus(true, "Bridge connected");
    showNotice("Bridge connected; waiting for fresh sensor telemetry.");
  });
  socket.addEventListener("message", (event) => {
    try {
      const message = JSON.parse(event.data);
      if (message.type === "state") {
        validateStateMessage(message);
        lastInvalidMessage = null;
        const packetKey = `${message.generation}:${message.sequence}`;
        if (packetKey !== lastLoggedPacket) {
          console.debug(
            "[bridge→browser]",
            `seq=${message.sequence}`,
            "raw=", message.raw_orientation,
            "relative=", message.relative_orientation,
            "normalized=", message.commands_normalized,
            `valid=${message.control_valid}`,
          );
          lastLoggedPacket = packetKey;
        }
        currentState = message;
        lastStateAt = performance.now();
        updateDashboard(message);
      } else if (message.type === "command_result") {
        showNotice(message.message, !message.ok);
        if (message.sensitivity !== undefined) {
          elements.sensitivity.value = message.sensitivity;
          elements.sensitivityValue.textContent = Number(message.sensitivity).toFixed(2);
        }
        if (message.mapping_config) updateMappingControls(message.mapping_config);
      } else {
        throw new Error(`Unsupported WebSocket message type '${message.type}'.`);
      }
    } catch (error) {
      const errorMessage = error instanceof Error ? error.message : String(error);
      if (errorMessage !== lastInvalidMessage) {
        console.error("Invalid message from Python bridge:", error);
        lastInvalidMessage = errorMessage;
      }
      currentState = null;
      lastStateAt = 0;
      showClientFailsafe("FAILSAFE", "Invalid bridge message; controls rejected.");
      showNotice("Invalid message received from Python bridge.", true);
    }
  });
  window.addEventListener("blur", () => {
    pressedTestKeys.clear();
    if (keyboardTestEnabled) updateKeyboardAxes();
  });
  socket.addEventListener("close", () => {
    socketConnected = false;
    currentState = null;
    lastStateAt = 0;
    setWebSocketStatus(false, "Bridge disconnected");
    elements.serialStatus.textContent = "BRIDGE OFFLINE";
    elements.serialStatus.className = "small-status danger";
    showClientFailsafe(
      "BRIDGE OFFLINE",
      "WebSocket disconnected: simulator commands are neutral.",
    );
    setTimeout(connectWebSocket, retryDelay);
    retryDelay = Math.min(retryDelay * 1.7, 5000);
  });
  socket.addEventListener("error", () => {
    socket.close();
  });
}

function formatAngle(value) {
  return Number.isFinite(value) ? `${value > 0 ? "+" : ""}${value.toFixed(1)}` : "—";
}

function formatPercent(value) {
  return `${value > 0 ? "+" : ""}${Math.round(value)}`;
}

function formatNormalized(value) {
  return `${value > 0 ? "+" : ""}${value.toFixed(2)}`;
}

function setVectorDisplay(vector, rollElement, pitchElement, yawElement) {
  rollElement.textContent = vector ? formatAngle(vector.roll_deg) : "—";
  pitchElement.textContent = vector ? formatAngle(vector.pitch_deg) : "—";
  yawElement.textContent = vector ? formatAngle(vector.yaw_deg) : "—";
}

function updateMappingControls(config) {
  elements.deadZone.max = Math.min(10, config.full_scale_tilt_deg - 1);
  elements.fullScale.min = Math.min(90, Math.ceil(config.dead_zone_deg) + 1);
  elements.sensitivity.value = config.sensitivity;
  elements.sensitivityValue.textContent = Number(config.sensitivity).toFixed(2);
  elements.deadZone.value = config.dead_zone_deg;
  elements.deadZoneValue.textContent = Number(config.dead_zone_deg).toFixed(1);
  elements.fullScale.value = config.full_scale_tilt_deg;
  elements.fullScaleValue.textContent = Number(config.full_scale_tilt_deg).toFixed(0);
  elements.smoothing.value = config.smoothing_seconds;
  elements.smoothingValue.textContent = Number(config.smoothing_seconds).toFixed(2);
}

function updateMovementReadouts(commands) {
  elements.forwardCommand.textContent = formatPercent(commands.forward_backward * 100);
  elements.lateralCommand.textContent = formatPercent(commands.left_right * 100);
  elements.yawCommand.textContent = formatPercent(commands.yaw_rate * 100);
  elements.throttleCommand.textContent = Math.round(commands.altitude * 100).toString();
}

function updateDashboard(state) {
  const orientation = state.orientation;
  const mapped = state.commands_normalized;
  const keyboardActive = keyboardTestEnabled
    && !keyboardTestEmergencyStopped
    && !state.emergency_stopped;
  const displayedCommands = keyboardActive ? keyboardTestControls : mapped;
  const debugCommands = keyboardActive ? keyboardTestControls : mapped;
  const mode = state.flight_mode || "WAITING";
  const modeClass = mode.toLowerCase().replaceAll(" ", "-");

  elements.flightMode.textContent = keyboardActive ? "KEYBOARD TEST" : mode;
  elements.flightMode.className = `flight-mode ${
    keyboardActive ? "mode-armed" : `mode-${modeClass}`
  }`;
  elements.armState.textContent = keyboardTestEnabled
    ? keyboardActive ? "TEST INPUT" : "EMERGENCY STOP"
    : state.control_valid ? "ARMED" : mode;
  elements.armState.className = `small-status ${
    keyboardTestEnabled
      ? keyboardActive ? "online" : "danger"
      : state.control_valid ? "online" : mode.includes("STOP") || mode === "FAILSAFE" ? "danger" : "warning"
  }`;
  elements.debugSource.textContent = keyboardActive
    ? "KEYBOARD TEST"
    : state.control_valid ? "MAPPER ACTIVE" : state.neutral_reference ? "DISARMED" : "CAPTURE N";

  elements.serialStatus.textContent = state.serial_connected
    ? state.telemetry_fresh ? "SERIAL LIVE" : "NO FRESH DATA"
    : "SERIAL OFFLINE";
  elements.serialStatus.className = `small-status ${
    state.telemetry_fresh ? "online" : "danger"
  }`;
  elements.neutralButton.disabled = !state.telemetry_fresh || state.emergency_stopped;
  elements.throttleUp.disabled = !state.control_valid;
  elements.throttleDown.disabled = !state.control_valid;

  elements.roll.textContent = formatAngle(orientation.roll_deg);
  elements.pitch.textContent = formatAngle(orientation.pitch_deg);
  elements.yaw.textContent = formatAngle(orientation.yaw_deg);
  elements.attitudeHorizon.style.transform =
    `rotate(${-Number(orientation.roll_deg || 0)}deg) translateY(${Number(orientation.pitch_deg || 0) * 0.65}px)`;
  elements.yawSource.textContent = state.magnetic_heading_used
    ? "Yaw reference: calibrated magnetic heading"
    : "Yaw reference: gyro-based (relative / drifting)";

  updateMovementReadouts(displayedCommands);
  setVectorDisplay(
    state.raw_orientation,
    elements.rawRoll,
    elements.rawPitch,
    elements.rawYaw,
  );
  setVectorDisplay(
    state.neutral_reference,
    elements.neutralRoll,
    elements.neutralPitch,
    elements.neutralYaw,
  );
  setVectorDisplay(
    state.calibrated_orientation,
    elements.calibratedRoll,
    elements.calibratedPitch,
    elements.calibratedYaw,
  );
  elements.relativeRoll.textContent = state.relative_orientation
    ? formatAngle(state.relative_orientation.roll_deg)
    : "—";
  elements.relativePitch.textContent = state.relative_orientation
    ? formatAngle(state.relative_orientation.pitch_deg)
    : "—";
  elements.normalizedForward.textContent = formatNormalized(debugCommands.forward_backward);
  elements.normalizedLateral.textContent = formatNormalized(debugCommands.left_right);
  elements.normalizedYaw.textContent = formatNormalized(debugCommands.yaw_rate);
  elements.normalizedAltitude.textContent = debugCommands.altitude.toFixed(2);
  elements.packetSequence.textContent = `SEQ ${state.sequence ?? "—"}`;
  elements.packetAge.textContent = state.telemetry_age_ms === null
    ? "—"
    : `${state.telemetry_age_ms} ms`;
  elements.comPort.textContent = state.serial_port || "—";
  elements.sequenceGaps.textContent = state.sequence_gaps;
  elements.invalidLines.textContent = state.invalid_lines;
  if (
    ![
      elements.sensitivity,
      elements.deadZone,
      elements.fullScale,
      elements.smoothing,
    ].includes(document.activeElement)
  ) {
    updateMappingControls(state.mapping_config);
  }

  if (keyboardActive) {
    elements.linkWarning.textContent = "Keyboard test is active; sensor commands are bypassed locally in this virtual simulator.";
  } else if (state.emergency_stopped || keyboardTestEmergencyStopped) {
    elements.linkWarning.textContent = "Emergency stop is latched. Press R to reset, then N to re-arm.";
  } else if (!state.telemetry_fresh) {
    elements.linkWarning.textContent = "Failsafe active: controls are zero and disarmed until fresh telemetry and neutral capture.";
  } else if (!state.control_valid) {
    elements.linkWarning.textContent = "Capture a neutral hand pose with N before flight commands are enabled.";
  } else if (state.transmission_error_seen) {
    elements.linkWarning.textContent = "Firmware reported a serial transmission or queue error.";
  } else {
    elements.linkWarning.textContent = "Commands are virtual only; no motor or flight-controller output exists.";
  }
}

function latchEmergencyStop() {
  if (socketConnected) sendCommand("emergency_stop");
  else if (!keyboardTestEnabled) showNotice("WebSocket bridge is disconnected.", true);
  keyboardTestEmergencyStopped = true;
  pressedTestKeys.clear();
  keyboardTestControls.forward_backward = 0;
  keyboardTestControls.left_right = 0;
  keyboardTestControls.yaw_rate = 0;
  keyboardTestControls.altitude = 0;
  if (currentState) {
    currentState = {
      ...currentState,
      control_valid: false,
      emergency_stopped: true,
      flight_mode: "EMERGENCY STOP",
      control: { roll: 0, pitch: 0, yaw: 0, throttle: 0 },
    };
    updateDashboard(currentState);
  } else {
    showClientFailsafe(
      "EMERGENCY STOP",
      "Emergency stop is latched. Press R to reset.",
    );
  }
}

function resetControls() {
  if (socketConnected) sendCommand("reset");
  else if (!keyboardTestEnabled) showNotice("WebSocket bridge is disconnected.", true);
  keyboardTestEmergencyStopped = false;
  pressedTestKeys.clear();
  keyboardTestControls.forward_backward = 0;
  keyboardTestControls.left_right = 0;
  keyboardTestControls.yaw_rate = 0;
  keyboardTestControls.altitude = 0;
  if (currentState) updateDashboard(currentState);
  else if (keyboardTestEnabled) {
    showNotice("Keyboard test reset; hold a movement key to move.");
  } else {
    showClientFailsafe(
      "BRIDGE OFFLINE",
      "Sensor control remains failsafe until the bridge reconnects.",
    );
  }
}

function updateKeyboardAxes() {
  if (keyboardTestEmergencyStopped || currentState?.emergency_stopped) {
    pressedTestKeys.clear();
    keyboardTestControls.forward_backward = 0;
    keyboardTestControls.left_right = 0;
    keyboardTestControls.yaw_rate = 0;
    keyboardTestControls.altitude = 0;
  } else {
    keyboardTestControls.forward_backward =
      Number(pressedTestKeys.has("ArrowUp")) - Number(pressedTestKeys.has("ArrowDown"));
    keyboardTestControls.left_right =
      Number(pressedTestKeys.has("ArrowRight")) - Number(pressedTestKeys.has("ArrowLeft"));
    keyboardTestControls.yaw_rate =
      Number(pressedTestKeys.has("d")) - Number(pressedTestKeys.has("a"));
  }
  updateMovementReadouts(keyboardTestControls);
}

function changeKeyboardAltitude(direction) {
  if (keyboardTestEmergencyStopped || currentState?.emergency_stopped) return;
  keyboardTestControls.altitude = Math.max(
    0,
    Math.min(1, keyboardTestControls.altitude + direction * 0.05),
  );
  updateMovementReadouts(keyboardTestControls);
}

function captureNeutral() {
  if (keyboardTestEnabled) {
    showNotice("Disable keyboard test mode to capture sensor neutral.");
    return;
  }
  sendCommand("neutral");
}

function setKeyboardTestMode(enabled) {
  keyboardTestEnabled = enabled;
  pressedTestKeys.clear();
  keyboardTestControls.forward_backward = 0;
  keyboardTestControls.left_right = 0;
  keyboardTestControls.yaw_rate = 0;
  keyboardTestControls.altitude = 0;
  elements.keyboardTestButton.setAttribute("aria-pressed", String(enabled));
  elements.keyboardTestButton.innerHTML = enabled
    ? 'Disable keyboard test <kbd>T</kbd>'
    : 'Enable keyboard test <kbd>T</kbd>';
  if (currentState) updateDashboard(currentState);
  else {
    showClientFailsafe(
      enabled ? "KEYBOARD TEST" : "BRIDGE OFFLINE",
      enabled
        ? "Keyboard test enabled: use arrows and A/D to move the virtual drone."
        : "WebSocket disconnected: simulator commands are neutral.",
    );
  }
  showNotice(
    enabled
      ? "Keyboard test enabled. Arrows move; A/D yaw; W/S altitude."
      : "Keyboard test disabled; physical serial controls require fresh telemetry.",
  );
}

function createScene() {
  const container = elements.sceneContainer;
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x9ab8c7);
  scene.fog = new THREE.Fog(0x9ab8c7, 65, 190);

  const camera = new THREE.PerspectiveCamera(54, 1, 0.1, 260);
  camera.position.set(0, 5, 12);
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.1;
  container.prepend(renderer.domElement);

  scene.add(new THREE.HemisphereLight(0xe4f3ff, 0x4c5844, 2.1));
  const sun = new THREE.DirectionalLight(0xfff1d8, 3.0);
  sun.position.set(-25, 38, 20);
  sun.castShadow = true;
  sun.shadow.mapSize.set(1024, 1024);
  sun.shadow.camera.left = -35;
  sun.shadow.camera.right = 35;
  sun.shadow.camera.top = 35;
  sun.shadow.camera.bottom = -35;
  scene.add(sun);

  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(220, 220),
    new THREE.MeshStandardMaterial({ color: 0x718a68, roughness: 0.96 }),
  );
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  scene.add(ground);

  const grid = new THREE.GridHelper(180, 36, 0x92a88a, 0x8c9f83);
  grid.position.y = 0.012;
  grid.material.transparent = true;
  grid.material.opacity = 0.35;
  scene.add(grid);

  addRunway(scene);
  addLandscape(scene);
  addLakes(scene);
  addHouses(scene);
  const { drone, propellers } = createDrone();
  scene.add(drone);

  const worldAxes = new THREE.AxesHelper(2.2);
  worldAxes.position.set(-10, 0.04, -9);
  scene.add(worldAxes);

  const lookTarget = new THREE.Vector3();
  const cameraOffset = new THREE.Vector3();
  const resizeObserver = new ResizeObserver(() => {
    const width = container.clientWidth;
    const height = container.clientHeight;
    if (!width || !height) return;
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    renderer.setSize(width, height, false);
  });
  resizeObserver.observe(container);

  return { scene, camera, renderer, drone, propellers, lookTarget, cameraOffset };
}

function addRunway(scene) {
  const runway = new THREE.Mesh(
    new THREE.PlaneGeometry(7, 70),
    new THREE.MeshStandardMaterial({ color: 0x4f5c5b, roughness: 0.88 }),
  );
  runway.rotation.x = -Math.PI / 2;
  runway.position.set(0, 0.02, -14);
  runway.receiveShadow = true;
  scene.add(runway);

  const markingMaterial = new THREE.MeshStandardMaterial({ color: 0xd7d8c0 });
  for (let index = 0; index < 13; index += 1) {
    const mark = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.025, 2.0), markingMaterial);
    mark.position.set(0, 0.04, 15 - index * 5);
    scene.add(mark);
  }

  const helipad = new THREE.Mesh(
    new THREE.CylinderGeometry(3.2, 3.2, 0.08, 48),
    new THREE.MeshStandardMaterial({ color: 0x394b48, roughness: 0.8 }),
  );
  helipad.position.set(15, 0.04, 5);
  helipad.receiveShadow = true;
  scene.add(helipad);
  const ring = new THREE.Mesh(
    new THREE.TorusGeometry(2.4, 0.08, 8, 48),
    new THREE.MeshStandardMaterial({ color: 0xd8ddc8, emissive: 0x25251b }),
  );
  ring.rotation.x = Math.PI / 2;
  ring.position.set(15, 0.1, 5);
  scene.add(ring);
  const padCenter = new THREE.Mesh(
    new THREE.BoxGeometry(0.25, 0.04, 2.5),
    new THREE.MeshStandardMaterial({ color: 0xe7eadc }),
  );
  padCenter.position.set(15, 0.1, 5);
  scene.add(padCenter);
}

function addLandscape(scene) {
  let seed = 721;
  const random = () => {
    seed = (seed * 1664525 + 1013904223) % 4294967296;
    return seed / 4294967296;
  };
  const hillMaterial = new THREE.MeshStandardMaterial({ color: 0x61795d, roughness: 1 });
  const treeMaterials = [
    new THREE.MeshStandardMaterial({ color: 0x385b43, roughness: 1 }),
    new THREE.MeshStandardMaterial({ color: 0x4b6949, roughness: 1 }),
    new THREE.MeshStandardMaterial({ color: 0x6b7953, roughness: 1 }),
  ];
  const trunkMaterial = new THREE.MeshStandardMaterial({ color: 0x66513a, roughness: 1 });
  for (let index = 0; index < 112; index += 1) {
    const angle = random() * Math.PI * 2;
    const radius = 30 + random() * 65;
    const x = Math.cos(angle) * radius;
    const z = Math.sin(angle) * radius;
    if (Math.abs(x) < 8 && Math.abs(z) < 30) continue;

    if (index % 4 === 0) {
      const hill = new THREE.Mesh(
        new THREE.ConeGeometry(5 + random() * 8, 9 + random() * 14, 7),
        hillMaterial,
      );
      hill.position.set(x, hill.geometry.parameters.height / 2 - 0.2, z);
      hill.castShadow = true;
      scene.add(hill);
      continue;
    }

    const scale = 0.7 + random() * 1.1;
    const trunk = new THREE.Mesh(
      new THREE.CylinderGeometry(0.12 * scale, 0.2 * scale, 1.4 * scale, 7),
      trunkMaterial,
    );
    trunk.position.set(x, 0.7 * scale, z);
    trunk.castShadow = true;
    const crown = new THREE.Mesh(
      new THREE.ConeGeometry(0.9 * scale, 2.6 * scale, 8),
      treeMaterials[Math.floor(random() * treeMaterials.length)],
    );
    crown.position.set(x, 2.4 * scale, z);
    crown.castShadow = true;
    scene.add(trunk, crown);
  }
}

function addLakes(scene) {
  const shoreMaterial = new THREE.MeshStandardMaterial({ color: 0xc5b98a, roughness: 0.92 });
  const waterMaterial = new THREE.MeshStandardMaterial({
    color: 0x278eaa,
    roughness: 0.2,
    metalness: 0.12,
    transparent: true,
    opacity: 0.9,
  });
  const glintMaterial = new THREE.MeshBasicMaterial({ color: 0xa9e9e9, transparent: true, opacity: 0.5 });
  const makeLake = (x, z, rx, rz) => {
    const shore = new THREE.Mesh(new THREE.CircleGeometry(1, 56), shoreMaterial);
    shore.rotation.x = -Math.PI / 2;
    shore.position.set(x, 0.025, z);
    shore.scale.set(rx * 1.12, rz * 1.12, 1);
    shore.receiveShadow = true;
    scene.add(shore);

    const water = new THREE.Mesh(new THREE.CircleGeometry(1, 56), waterMaterial);
    water.rotation.x = -Math.PI / 2;
    water.position.set(x, 0.04, z);
    water.scale.set(rx, rz, 1);
    water.receiveShadow = true;
    scene.add(water);

    for (let index = 0; index < 4; index += 1) {
      const glint = new THREE.Mesh(new THREE.CircleGeometry(1, 20), glintMaterial);
      glint.rotation.x = -Math.PI / 2;
      glint.position.set(x + (index - 1.5) * rx * 0.24, 0.052, z - rz * 0.12 + (index % 2) * rz * 0.22);
      glint.scale.set(rx * 0.09, rz * 0.018, 1);
      scene.add(glint);
    }
  };

  makeLake(-29, -28, 10, 6.8);
  makeLake(33, -48, 7, 4.8);
}

function addHouses(scene) {
  const wallMaterials = [0xd3c6a8, 0xc1d0c5, 0xd8b79a, 0xd7d8ce].map((color) =>
    new THREE.MeshStandardMaterial({ color, roughness: 0.9 }),
  );
  const roofMaterials = [0x784d3b, 0x47565a, 0x9b6442].map((color) =>
    new THREE.MeshStandardMaterial({ color, roughness: 0.86 }),
  );
  const windowMaterial = new THREE.MeshStandardMaterial({
    color: 0x91c9d0,
    emissive: 0x244751,
    emissiveIntensity: 0.25,
    roughness: 0.28,
    metalness: 0.16,
  });
  const doorMaterial = new THREE.MeshStandardMaterial({ color: 0x604938, roughness: 0.92 });
  const foundationMaterial = new THREE.MeshStandardMaterial({ color: 0x827d6c, roughness: 1 });
  const homes = [
    [-43, -8, 0.9], [-36, -2, 0.75], [-47, 1, 0.8], [-39, 8, 0.95], [-49, 12, 0.72],
    [39, -8, 0.82], [47, -3, 1], [41, 5, 0.72], [51, 8, 0.8],
    [-44, -42, 0.78], [-37, -38, 0.88], [45, -38, 0.82],
  ];

  homes.forEach(([x, z, scale], index) => {
    const width = (2.8 + (index % 3) * 0.28) * scale;
    const height = (2.1 + (index % 2) * 0.28) * scale;
    const depth = (2.4 + (index % 2) * 0.32) * scale;
    const base = new THREE.Mesh(new THREE.BoxGeometry(width + 0.22, 0.2, depth + 0.22), foundationMaterial);
    base.position.set(x, 0.1, z);
    base.receiveShadow = true;
    scene.add(base);

    const walls = new THREE.Mesh(new THREE.BoxGeometry(width, height, depth), wallMaterials[index % wallMaterials.length]);
    walls.position.set(x, 0.2 + height / 2, z);
    walls.castShadow = true;
    walls.receiveShadow = true;
    scene.add(walls);

    const roof = new THREE.Mesh(new THREE.ConeGeometry(width * 0.78, 1.45 * scale, 4), roofMaterials[index % roofMaterials.length]);
    roof.position.set(x, 0.2 + height + 0.64 * scale, z);
    roof.rotation.y = Math.PI / 4;
    roof.castShadow = true;
    scene.add(roof);

    const door = new THREE.Mesh(new THREE.BoxGeometry(0.48 * scale, 1.05 * scale, 0.08), doorMaterial);
    door.position.set(x, 0.2 + 0.53 * scale, z - depth / 2 - 0.045);
    scene.add(door);
    for (const side of [-1, 1]) {
      const window = new THREE.Mesh(new THREE.BoxGeometry(0.48 * scale, 0.48 * scale, 0.075), windowMaterial);
      window.position.set(x + side * width * 0.28, 0.2 + height * 0.65, z - depth / 2 - 0.04);
      scene.add(window);
    }
  });
}

function createDrone() {
  const drone = new THREE.Group();
  const frameMaterial = new THREE.MeshStandardMaterial({
    color: 0x202c33,
    metalness: 0.72,
    roughness: 0.32,
  });
  const bodyMaterial = new THREE.MeshStandardMaterial({
    color: 0xdbe4df,
    metalness: 0.45,
    roughness: 0.28,
  });
  const darkMaterial = new THREE.MeshStandardMaterial({ color: 0x17232a, roughness: 0.38 });
  const redLight = new THREE.MeshStandardMaterial({
    color: 0xff524d,
    emissive: 0x9e100a,
    emissiveIntensity: 1.1,
  });
  const cyanLight = new THREE.MeshStandardMaterial({
    color: 0x5ce8d1,
    emissive: 0x0e8777,
    emissiveIntensity: 1.4,
  });

  const body = new THREE.Mesh(new THREE.BoxGeometry(0.92, 0.25, 0.78), bodyMaterial);
  body.castShadow = true;
  body.position.y = 0.23;
  drone.add(body);

  const topDeck = new THREE.Mesh(new THREE.BoxGeometry(0.65, 0.1, 0.52), darkMaterial);
  topDeck.position.y = 0.4;
  topDeck.castShadow = true;
  drone.add(topDeck);
  const battery = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.12, 0.28), frameMaterial);
  battery.position.set(0, 0.5, 0.02);
  drone.add(battery);

  const cameraPod = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.2, 0.3), darkMaterial);
  cameraPod.position.set(0, 0.1, -0.52);
  cameraPod.castShadow = true;
  drone.add(cameraPod);
  const lens = new THREE.Mesh(
    new THREE.SphereGeometry(0.1, 18, 14),
    new THREE.MeshStandardMaterial({ color: 0x182936, metalness: 0.55, roughness: 0.16, emissive: 0x12364a, emissiveIntensity: 0.35 }),
  );
  lens.position.set(0, 0.1, -0.69);
  drone.add(lens);

  const deckStripe = new THREE.Mesh(
    new THREE.BoxGeometry(0.12, 0.025, 0.35),
    new THREE.MeshStandardMaterial({ color: 0x47d9c1, emissive: 0x11675a, emissiveIntensity: 0.5, metalness: 0.25, roughness: 0.35 }),
  );
  deckStripe.position.set(0, 0.46, 0.05);
  drone.add(deckStripe);

  const motorPositions = [
    [-1.12, 0.82],
    [1.12, 0.82],
    [-1.12, -0.82],
    [1.12, -0.82],
  ];
  const propellers = [];
  for (const [x, z] of motorPositions) {
    const armStart = new THREE.Vector3(0, 0.22, 0);
    const armEnd = new THREE.Vector3(x, 0.18, z);
    const direction = new THREE.Vector3().subVectors(armEnd, armStart);
    const arm = new THREE.Mesh(
      new THREE.CylinderGeometry(0.075, 0.105, direction.length(), 12),
      frameMaterial,
    );
    arm.position.copy(armStart).add(armEnd).multiplyScalar(0.5);
    arm.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), direction.normalize());
    arm.castShadow = true;
    drone.add(arm);

    const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.25, 0.19, 20), darkMaterial);
    motor.position.set(x, 0.24, z);
    motor.castShadow = true;
    drone.add(motor);
    const motorTop = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.18, 0.1, 20), bodyMaterial);
    motorTop.position.set(x, 0.37, z);
    drone.add(motorTop);

    const propeller = new THREE.Group();
    propeller.position.set(x, 0.45, z);
    const bladeMaterial = new THREE.MeshStandardMaterial({
      color: 0x384950,
      metalness: 0.35,
      roughness: 0.3,
      transparent: true,
      opacity: 0.82,
    });
    for (const angle of [0, Math.PI]) {
      const blade = new THREE.Mesh(new THREE.BoxGeometry(0.92, 0.035, 0.14), bladeMaterial);
      blade.rotation.y = angle;
      blade.rotation.z = angle === 0 ? 0.04 : -0.04;
      blade.position.y = 0.02;
      propeller.add(blade);
    }
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.12, 0.08, 16), frameMaterial);
    hub.position.y = 0.03;
    propeller.add(hub);
    drone.add(propeller);
    propellers.push(propeller);

    const guard = new THREE.Mesh(
      new THREE.TorusGeometry(0.68, 0.035, 8, 40),
      frameMaterial,
    );
    guard.rotation.x = Math.PI / 2;
    guard.position.set(x, 0.18, z);
    drone.add(guard);
  }

  for (const x of [-0.36, 0.36]) {
    const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.045, 0.43, 8), frameMaterial);
    leg.position.set(x, -0.12, 0.05);
    leg.castShadow = true;
    drone.add(leg);
  }
  const skid = new THREE.Mesh(new THREE.BoxGeometry(1.1, 0.065, 0.09), frameMaterial);
  skid.position.set(0, -0.34, 0.05);
  drone.add(skid);
  for (const z of [-0.42, 0.42]) {
    const crossbar = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.06, 0.22), frameMaterial);
    crossbar.position.set(0, -0.34, z);
    drone.add(crossbar);
  }

  const nose = new THREE.Mesh(new THREE.SphereGeometry(0.075, 14, 10), redLight);
  nose.position.set(0, 0.28, -0.43);
  drone.add(nose);
  const statusLight = new THREE.Mesh(new THREE.SphereGeometry(0.06, 14, 10), cyanLight);
  statusLight.position.set(0, 0.48, 0.31);
  drone.add(statusLight);

  drone.traverse((object) => {
    if (object.isMesh) object.castShadow = true;
  });
  return { drone, propellers };
}

function animateScene(sceneParts) {
  const {
    scene,
    camera,
    renderer,
    drone,
    propellers,
    lookTarget,
    cameraOffset,
  } = sceneParts;
  const frame = (timestamp) => {
    requestAnimationFrame(frame);
    const dt = lastAnimationAt === 0
      ? 0
      : Math.min((timestamp - lastAnimationAt) / 1000, 0.05);
    lastAnimationAt = timestamp;

    const stateIsFresh = currentState !== null
      && performance.now() - lastStateAt <= WS_STATE_MAX_AGE_MS;
    const localEmergency = keyboardTestEmergencyStopped
      || currentState?.emergency_stopped;
    const keyboardActive = keyboardTestEnabled && !localEmergency;
    const liveCommandsAreValid = socketConnected
      && stateIsFresh
      && currentState?.control_valid === true;
    const commandsAreValid = keyboardActive || liveCommandsAreValid;
    const control = keyboardActive
      ? keyboardTestControls
      : liveCommandsAreValid ? currentState.commands_normalized : {};
    const flight = physics.step({
      valid: commandsAreValid,
      forward_backward: control.forward_backward ?? 0,
      left_right: control.left_right ?? 0,
      yaw_rate: control.yaw_rate ?? 0,
      altitude: control.altitude ?? 0,
    }, dt);

    drone.position.set(flight.position.x, flight.position.y, flight.position.z);
    drone.rotation.order = "YXZ";
    drone.rotation.set(flight.pitch, flight.yaw, flight.roll);
    const rotorSpeed = commandsAreValid
      ? 42 + Math.max(0, control.altitude) * 32
      : 14;
    for (const propeller of propellers) {
      propeller.rotation.y += rotorSpeed * dt;
    }

    cameraOffset.set(0, 5.2, 12.5).applyAxisAngle(
      new THREE.Vector3(0, 1, 0),
      flight.yaw,
    );
    const cameraPosition = drone.position.clone().add(cameraOffset);
    camera.position.lerp(cameraPosition, 1 - Math.exp(-2.2 * dt));
    lookTarget.copy(drone.position).add(new THREE.Vector3(0, 0.75, 0));
    camera.lookAt(lookTarget);

    elements.altitude.textContent = flight.altitude.toFixed(1);
    elements.speed.textContent = flight.horizontalSpeed.toFixed(1);
    if (!keyboardActive && !stateIsFresh && socketConnected) {
      if (elements.flightMode.textContent !== "FAILSAFE") {
        showClientFailsafe(
          "FAILSAFE",
          "No recent WebSocket state: simulator commands are neutral.",
        );
      }
    } else if (!keyboardActive && !socketConnected) {
      if (elements.flightMode.textContent !== "BRIDGE OFFLINE") {
        showClientFailsafe(
          "BRIDGE OFFLINE",
          "WebSocket disconnected: simulator commands are neutral.",
        );
      }
    }
    renderer.render(scene, camera);
  };
  requestAnimationFrame(frame);
}

elements.neutralButton.addEventListener("click", captureNeutral);
elements.emergencyButton.addEventListener("click", latchEmergencyStop);
elements.resetButton.addEventListener("click", resetControls);
elements.throttleUp.addEventListener("click", () => sendCommand("throttle", { direction: 1 }));
elements.throttleDown.addEventListener("click", () => sendCommand("throttle", { direction: -1 }));
elements.keyboardTestButton.addEventListener("click", () => {
  setKeyboardTestMode(!keyboardTestEnabled);
});

const mappingSliders = [
  {
    element: elements.sensitivity,
    valueElement: elements.sensitivityValue,
    key: "sensitivity",
    digits: 2,
  },
  {
    element: elements.deadZone,
    valueElement: elements.deadZoneValue,
    key: "dead_zone_deg",
    digits: 1,
  },
  {
    element: elements.fullScale,
    valueElement: elements.fullScaleValue,
    key: "full_scale_tilt_deg",
    digits: 0,
  },
  {
    element: elements.smoothing,
    valueElement: elements.smoothingValue,
    key: "smoothing_seconds",
    digits: 2,
  },
];
for (const slider of mappingSliders) {
  slider.element.addEventListener("input", () => {
    slider.valueElement.textContent = Number(slider.element.value).toFixed(slider.digits);
  });
  slider.element.addEventListener("change", () => {
    sendCommand("mapping_config", {
      settings: { [slider.key]: Number(slider.element.value) },
    });
  });
}

document.addEventListener("keydown", (event) => {
  if (event.repeat || event.target instanceof HTMLInputElement) return;
  const key = event.key.toLowerCase();
  if (key === "t") {
    setKeyboardTestMode(!keyboardTestEnabled);
    return;
  }
  if (event.code === "Space") {
    event.preventDefault();
    elements.emergencyButton.click();
    return;
  }
  if (key === "r") {
    resetControls();
    return;
  }
  if (keyboardTestEnabled) {
    if (["ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"].includes(event.key)) {
      event.preventDefault();
      pressedTestKeys.add(event.key);
      updateKeyboardAxes();
    } else if (key === "a" || key === "d") {
      pressedTestKeys.add(key);
      updateKeyboardAxes();
    } else if (key === "w") {
      changeKeyboardAltitude(1);
    } else if (key === "s") {
      changeKeyboardAltitude(-1);
    }
    return;
  }
  if (key === "n") captureNeutral();
  else if (key === "w" || event.key === "ArrowUp") {
    event.preventDefault();
    sendCommand("throttle", { direction: 1 });
  } else if (key === "s" || event.key === "ArrowDown") {
    event.preventDefault();
    sendCommand("throttle", { direction: -1 });
  }
});
document.addEventListener("keyup", (event) => {
  if (!keyboardTestEnabled) return;
  const key = event.key.toLowerCase();
  if (pressedTestKeys.delete(event.key) || pressedTestKeys.delete(key)) {
    updateKeyboardAxes();
    event.preventDefault();
  }
});

connectWebSocket();
try {
  animateScene(createScene());
} catch (error) {
  console.error("Could not initialize the Three.js simulator:", error);
  elements.sceneError.hidden = false;
  elements.sceneError.textContent = `3D simulator could not start: ${error.message}`;
}
