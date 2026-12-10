// ==UserScript==
// @name         WME Auto Turn Override (44°-47°)
// @namespace    https://github.com/EdjOne/wme-angle-turn-override
// @version      1.1.1
// @description  Автоматично аналізує вузол на кути сірої зони (44°–47°) та встановлює примусову підказку «Поверніть ліворуч» / «Поверніть праворуч» (TIO)
// @author       EdjOne
// @match        https://www.waze.com/editor*
// @match        https://www.waze.com/*/editor*
// @match        https://beta.waze.com/editor*
// @match        https://beta.waze.com/*/editor*
// @exclude      https://www.waze.com/user/editor*
// @exclude      https://beta.waze.com/user/editor*
// @exclude      https://www.waze.com/editor/sdk/*
// @exclude      https://beta.waze.com/editor/sdk/*
// @grant        unsafeWindow
// @noframes
// @updateURL    https://raw.githubusercontent.com/EdjOne/wme-angle-turn-override/main/wme-angle-turn-override.user.js
// @downloadURL  https://raw.githubusercontent.com/EdjOne/wme-angle-turn-override/main/wme-angle-turn-override.user.js
// @license      MIT
// ==/UserScript==

(function (root) {
  'use strict';

  const SCRIPT_ID = 'wme-angle-turn-override';
  const SCRIPT_NAME = 'WME Auto Turn Override';
  const SCRIPT_VERSION = '1.1.1';
  const STORAGE_KEY = 'wme_ato_settings';

  // Waze turn classification constants (matching WME Junction Angle Info v4.2.0)
  const TURN_ANGLE = 45.5;
  const GRAY_ZONE = 1.5;
  const DEFAULT_MIN_ANGLE = TURN_ANGLE - GRAY_ZONE; // 44.0°
  const DEFAULT_MAX_ANGLE = TURN_ANGLE + GRAY_ZONE; // 47.0°

  // Non-drivable WME road types excluded from vehicle routing analysis
  // 5: Walking Trail, 10: Pedestrian Boardwalk, 16: Stairway, 18: Railroad, 19: Runway
  const NON_DRIVABLE_ROAD_TYPES = new Set([5, 10, 16, 18, 19]);

  const DEFAULT_SETTINGS = Object.freeze({
    autoApplyOnSelect: true,
    skipExistingOverride: true,
    skipSingleAllowedExit: true,
    showToast: true,
    minAngle: DEFAULT_MIN_ANGLE,
    maxAngle: DEFAULT_MAX_ANGLE,
  });

  function toRadians(degrees) {
    return (degrees * Math.PI) / 180;
  }

  function toDegrees(radians) {
    return (radians * 180) / Math.PI;
  }

  /**
   * Computes spherical forward azimuth (compass bearing in degrees, [-180, 180], 0 = North, CW).
   * Used as a fallback for nearly-antipodal points if Vincenty does not converge.
   *
   * @param {number[]} p1 - [lon, lat]
   * @param {number[]} p2 - [lon, lat]
   * @returns {number}
   */
  function sphericalBearing(p1, p2) {
    const lon1 = toRadians(p1[0]);
    const lat1 = toRadians(p1[1]);
    const lon2 = toRadians(p2[0]);
    const lat2 = toRadians(p2[1]);
    const a = Math.sin(lon2 - lon1) * Math.cos(lat2);
    const b =
      Math.cos(lat1) * Math.sin(lat2) -
      Math.sin(lat1) * Math.cos(lat2) * Math.cos(lon2 - lon1);
    return toDegrees(Math.atan2(a, b));
  }

  /**
   * Computes ellipsoidal (WGS84) forward azimuth via Vincenty's inverse formula
   * (compass bearing in degrees, [-180, 180], 0 = North, CW).
   * More accurate than spherical bearing near 44°/47° thresholds (~0.1° difference at mid-latitudes).
   *
   * @param {number[]} p1 - [lon, lat]
   * @param {number[]} p2 - [lon, lat]
   * @returns {number}
   */
  function geodesicBearing(p1, p2) {
    const a = 6378137.0;
    const f = 1 / 298.257223563;
    const phi1 = toRadians(p1[1]);
    const phi2 = toRadians(p2[1]);
    const L = toRadians(p2[0] - p1[0]);

    if (Math.abs(phi1 - phi2) < 1e-15 && Math.abs(L) < 1e-15) {
      return 0;
    }

    const U1 = Math.atan((1 - f) * Math.tan(phi1));
    const U2 = Math.atan((1 - f) * Math.tan(phi2));
    const sinU1 = Math.sin(U1);
    const cosU1 = Math.cos(U1);
    const sinU2 = Math.sin(U2);
    const cosU2 = Math.cos(U2);

    let lambda = L;
    let lambdaPrev;
    let iterLimit = 100;
    let sinLambda;
    let cosLambda;
    let sinSigma;
    let cosSigma;
    let sigma;
    let sinAlpha;
    let cosSqAlpha;
    let cos2SigmaM;

    do {
      sinLambda = Math.sin(lambda);
      cosLambda = Math.cos(lambda);
      const term1 = cosU2 * sinLambda;
      const term2 = cosU1 * sinU2 - sinU1 * cosU2 * cosLambda;
      sinSigma = Math.sqrt(term1 * term1 + term2 * term2);
      if (sinSigma === 0) {
        return 0;
      }
      cosSigma = sinU1 * sinU2 + cosU1 * cosU2 * cosLambda;
      sigma = Math.atan2(sinSigma, cosSigma);
      sinAlpha = (cosU1 * cosU2 * sinLambda) / sinSigma;
      cosSqAlpha = 1 - sinAlpha * sinAlpha;
      cos2SigmaM = cosSqAlpha !== 0 ? cosSigma - (2 * sinU1 * sinU2) / cosSqAlpha : 0;
      const C = (f / 16) * cosSqAlpha * (4 + f * (4 - 3 * cosSqAlpha));
      lambdaPrev = lambda;
      lambda =
        L +
        (1 - C) *
          f *
          sinAlpha *
          (sigma + C * sinSigma * (cos2SigmaM + C * cosSigma * (-1 + 2 * cos2SigmaM * cos2SigmaM)));
    } while (Math.abs(lambda - lambdaPrev) > 1e-12 && --iterLimit > 0);

    if (iterLimit === 0) {
      return sphericalBearing(p1, p2);
    }

    const alpha1 = Math.atan2(cosU2 * sinLambda, cosU1 * sinU2 - sinU1 * cosU2 * cosLambda);
    return toDegrees(alpha1);
  }

  /**
   * Computes the immediate departure math angle (0° = East, CCW, [0, 360))
   * of a segment leaving the given node.
   *
   * @param {number} nodeId
   * @param {object} segment
   * @returns {number|null}
   */
  function getSegmentDepartureAngle(nodeId, segment) {
    if (
      nodeId == null ||
      segment == null ||
      !segment.geometry ||
      !Array.isArray(segment.geometry.coordinates) ||
      segment.geometry.coordinates.length < 2
    ) {
      return null;
    }

    const coords = segment.geometry.coordinates;
    let p1;
    let p2;

    if (segment.fromNodeId === nodeId) {
      p1 = coords[0];
      p2 = coords[1];
    } else if (segment.toNodeId === nodeId) {
      p1 = coords[coords.length - 1];
      p2 = coords[coords.length - 2];
    } else {
      return null;
    }

    if (!Array.isArray(p1) || !Array.isArray(p2)) {
      return null;
    }

    const bearing = geodesicBearing(p1, p2);
    return (90 - bearing + 360) % 360;
  }

  /**
   * Computes signed turn angle in degrees matching WME JAI ja_angle_diff(aIn, aOut, false).
   * Positive angle (> 0) = left turn, negative angle (< 0) = right turn, 0 = straight.
   *
   * @param {number} aIn
   * @param {number} aOut
   * @returns {number}
   */
  function computeTurnAngle(aIn, aOut) {
    let a = parseFloat(aOut) - parseFloat(aIn);
    if (a > 180) {
      a -= 360;
    }
    if (a < -180) {
      a += 360;
    }
    return a > 0 ? a - 180 : a + 180;
  }

  /**
   * Checks whether a turn angle falls inside the gray zone [minAngle, maxAngle)
   * and returns the forced instructionOpCode ('TURN_LEFT' or 'TURN_RIGHT'), or null.
   *
   * @param {number} angle
   * @param {number} [minAngle=44.0]
   * @param {number} [maxAngle=47.0]
   * @returns {'TURN_LEFT'|'TURN_RIGHT'|null}
   */
  function classifyGrayZoneTurn(
    angle,
    minAngle = DEFAULT_MIN_ANGLE,
    maxAngle = DEFAULT_MAX_ANGLE,
  ) {
    if (angle == null || Number.isNaN(angle)) {
      return null;
    }
    const absAngle = Math.abs(angle);
    if (absAngle < minAngle || absAngle >= maxAngle) {
      return null;
    }
    if (angle > 0) {
      return 'TURN_LEFT';
    }
    if (angle < 0) {
      return 'TURN_RIGHT';
    }
    return null;
  }

  function formatOpCodeLabel(opCode) {
    switch (opCode) {
      case 'TURN_LEFT':
        return '↰ Поверніть ліворуч';
      case 'TURN_RIGHT':
        return '↱ Поверніть праворуч';
      case 'KEEP_LEFT':
        return '↖ Тримайтеся лівіше';
      case 'KEEP_RIGHT':
        return '↗ Тримайтеся правіше';
      case 'CONTINUE':
        return '↑ Прямо';
      case 'EXIT_LEFT':
        return '↖ Зʼїзд ліворуч';
      case 'EXIT_RIGHT':
        return '↗ Зʼїзд праворуч';
      case 'UTURN':
        return '↶ Розворот';
      case 'NONE':
        return '— Без підказки (NONE)';
      default:
        return opCode || 'Авто';
    }
  }

  /**
   * Analyzes all allowed non-roundabout turns passing through `nodeId` using the WME SDK.
   *
   * @param {object} sdk - Async WmeSDK instance
   * @param {number} nodeId
   * @param {object} [options]
   * @returns {Promise<object>}
   */
  async function analyzeNodeTurns(sdk, nodeId, options = {}) {
    const minAngle = Number.isFinite(Number(options.minAngle))
      ? Number(options.minAngle)
      : DEFAULT_MIN_ANGLE;
    const maxAngle = Number.isFinite(Number(options.maxAngle))
      ? Number(options.maxAngle)
      : DEFAULT_MAX_ANGLE;
    const skipExistingOverride = options.skipExistingOverride !== false;
    const skipSingleAllowedExit = options.skipSingleAllowedExit !== false;

    const node = await sdk.DataModel.Nodes.getById({ nodeId });
    if (!node || !Array.isArray(node.connectedSegmentIds) || node.connectedSegmentIds.length < 3) {
      return {
        nodeId,
        segmentCount: node && Array.isArray(node.connectedSegmentIds) ? node.connectedSegmentIds.length : 0,
        canEdit: false,
        reason: 'few_segments',
        candidates: [],
        skipped: [],
      };
    }

    const streetNameCache = new Map();
    async function getSegmentLabel(seg) {
      let streetName = '';
      if (seg.primaryStreetId != null) {
        if (streetNameCache.has(seg.primaryStreetId)) {
          streetName = streetNameCache.get(seg.primaryStreetId);
        } else {
          const street = await sdk.DataModel.Streets.getById({ streetId: seg.primaryStreetId });
          streetName = street && street.name ? street.name : '';
          streetNameCache.set(seg.primaryStreetId, streetName);
        }
      }
      return streetName ? `${streetName} (#${seg.id})` : `Сегмент #${seg.id}`;
    }

    const segmentEntries = [];
    for (const segmentId of node.connectedSegmentIds) {
      const seg = await sdk.DataModel.Segments.getById({ segmentId });
      if (!seg) continue;
      if (seg.roadType != null && NON_DRIVABLE_ROAD_TYPES.has(seg.roadType)) continue;
      const angle = getSegmentDepartureAngle(nodeId, seg);
      const label = await getSegmentLabel(seg);
      segmentEntries.push({ seg, angle, label });
    }

    if (segmentEntries.length < 3) {
      return {
        nodeId,
        segmentCount: segmentEntries.length,
        canEdit: false,
        reason: 'few_segments',
        candidates: [],
        skipped: [],
      };
    }

    const turns = (await sdk.DataModel.Turns.getTurnsThroughNode({ nodeId })) || [];
    const turnMap = new Map();
    for (const turn of turns) {
      if (turn.isPathTurn || turn.isJunctionBoxTurn) continue;
      turnMap.set(`${turn.fromSegmentId}->${turn.toSegmentId}`, turn);
    }

    let canEdit = false;
    try {
      const editingAllowed = await sdk.Editing.isEditingAllowed();
      const canEditNodeTurns = await sdk.DataModel.Turns.canEditTurnsThroughNode({ nodeId });
      canEdit = Boolean(editingAllowed) && Boolean(canEditNodeTurns);
    } catch (_) {
      canEdit = false;
    }

    const candidates = [];
    const skipped = [];

    for (const sIn of segmentEntries) {
      if (sIn.angle == null || sIn.seg.junctionId != null) continue;

      // Pre-compute allowed non-U-turn exits (explicitly excludes sOut.seg.id === sIn.seg.id)
      const allowedExits = [];
      for (const sOut of segmentEntries) {
        if (sIn.seg.id === sOut.seg.id) continue;

        const dirAllowed = await sdk.DataModel.Turns.isTurnAllowedBySegmentDirections({
          fromSegmentId: sIn.seg.id,
          nodeId,
          toSegmentId: sOut.seg.id,
        });
        if (!dirAllowed) continue;

        const turnAllowed = await sdk.DataModel.Turns.isTurnAllowed({
          fromSegmentId: sIn.seg.id,
          nodeId,
          toSegmentId: sOut.seg.id,
        });
        if (!turnAllowed) continue;

        allowedExits.push(sOut);
      }

      for (const sOut of allowedExits) {
        if (sOut.angle == null || sOut.seg.junctionId != null) continue;

        const angle = computeTurnAngle(sIn.angle, sOut.angle);
        const targetOpCode = classifyGrayZoneTurn(angle, minAngle, maxAngle);
        if (!targetOpCode) continue;

        const turn = turnMap.get(`${sIn.seg.id}->${sOut.seg.id}`) || null;
        const existingOpCode = turn && turn.instructionOpCode != null ? turn.instructionOpCode : null;

        const item = {
          nodeId,
          fromSegmentId: sIn.seg.id,
          toSegmentId: sOut.seg.id,
          fromLabel: sIn.label,
          toLabel: sOut.label,
          angle,
          absAngle: Math.abs(angle),
          targetOpCode,
          existingOpCode,
          turnId: turn ? turn.id : null,
        };

        if (existingOpCode === targetOpCode) {
          skipped.push(Object.assign({}, item, { status: 'already_matching' }));
        } else if (existingOpCode !== null && skipExistingOverride) {
          skipped.push(Object.assign({}, item, { status: 'existing_override' }));
        } else if (skipSingleAllowedExit && allowedExits.length <= 1) {
          skipped.push(Object.assign({}, item, { status: 'single_allowed_exit' }));
        } else {
          candidates.push(item);
        }
      }
    }

    return {
      nodeId,
      segmentCount: segmentEntries.length,
      canEdit,
      reason: null,
      candidates,
      skipped,
    };
  }

  /**
   * Resolves WME's internal SetTurn action class.
   * Official WME SDK (v2.382/v2.385) exposes `Turn.instructionOpCode` read-only and does not
   * yet support writing `instructionOpCode` via `DataModel.Turns.updateTurn()`.
   */
  function resolveSetTurnAction(pageWindow) {
    if (pageWindow && typeof pageWindow.require === 'function') {
      try {
        const mod = pageWindow.require('Waze/Model/Graph/Actions/SetTurn');
        const resolved = mod && mod.default ? mod.default : mod;
        if (typeof resolved === 'function') {
          return resolved;
        }
      } catch (_) {
        // Fallback below
      }
    }
    if (pageWindow && pageWindow.W && pageWindow.W.Action && typeof pageWindow.W.Action.SetTurn === 'function') {
      return pageWindow.W.Action.SetTurn;
    }
    return null;
  }

  /**
   * Writes a turn instruction opcode override onto the WME graph via SetTurn + ActionManager.
   *
   * @param {object} pageWindow
   * @param {object} params
   * @returns {{ok: boolean, skipped?: boolean, reason?: string, error?: string}}
   */
  function applyTurnInstructionOverride(pageWindow, params) {
    const {
      nodeId,
      fromSegmentId,
      toSegmentId,
      opCode,
      skipExistingOverride = true,
    } = params;

    try {
      const W = pageWindow && pageWindow.W;
      if (!W || !W.model || !W.model.actionManager) {
        return { ok: false, error: 'Не знайдено W.model.actionManager у поточній версії WME' };
      }

      const SetTurn = resolveSetTurnAction(pageWindow);
      if (!SetTurn) {
        return { ok: false, error: 'Не знайдено дію SetTurn у WME (потрібне оновлення під нову версію WME)' };
      }

      const turnGraph =
        typeof W.model.getTurnGraph === 'function'
          ? W.model.getTurnGraph()
          : W.model.turnGraph;
      if (!turnGraph || typeof turnGraph.getTurnThroughNode !== 'function') {
        return { ok: false, error: 'Не знайдено turnGraph.getTurnThroughNode у WME' };
      }

      const nodeModel = W.model.nodes && W.model.nodes.getObjectById(nodeId);
      const fromSegModel = W.model.segments && W.model.segments.getObjectById(fromSegmentId);
      const toSegModel = W.model.segments && W.model.segments.getObjectById(toSegmentId);

      if (!nodeModel || !fromSegModel || !toSegModel) {
        return { ok: false, error: `Не знайдено модель вузла #${nodeId} або сегментів` };
      }

      const graphTurn = turnGraph.getTurnThroughNode(nodeModel, fromSegModel, toSegModel);
      if (!graphTurn || typeof graphTurn.getTurnData !== 'function' || typeof graphTurn.withTurnData !== 'function') {
        return { ok: false, error: `Поворот ${fromSegmentId} → ${toSegmentId} відсутній у turnGraph` };
      }

      const turnData = graphTurn.getTurnData();
      if (!turnData || typeof turnData.withInstructionOpcode !== 'function') {
        return { ok: false, error: 'TurnData.withInstructionOpcode недоступний у цій версії WME' };
      }

      const currentOpcode =
        typeof turnData.getInstructionOpcode === 'function'
          ? turnData.getInstructionOpcode()
          : turnData.instructionOpcode;
      if (skipExistingOverride && currentOpcode != null) {
        return { ok: false, skipped: true, reason: 'existing_override' };
      }
      if (currentOpcode === opCode) {
        return { ok: false, skipped: true, reason: 'already_matching' };
      }

      const updatedTurnData = turnData.withInstructionOpcode(opCode);
      const updatedTurn = graphTurn.withTurnData(updatedTurnData);
      W.model.actionManager.add(new SetTurn(turnGraph, updatedTurn));

      return { ok: true };
    } catch (err) {
      return {
        ok: false,
        error: err && err.message ? err.message : String(err),
      };
    }
  }

  function sanitizeSettings(raw) {
    const merged = Object.assign({}, DEFAULT_SETTINGS, raw && typeof raw === 'object' ? raw : {});
    merged.autoApplyOnSelect = Boolean(merged.autoApplyOnSelect);
    merged.skipExistingOverride = Boolean(merged.skipExistingOverride);
    merged.skipSingleAllowedExit = Boolean(merged.skipSingleAllowedExit);
    merged.showToast = Boolean(merged.showToast);

    let minAngle = parseFloat(merged.minAngle);
    let maxAngle = parseFloat(merged.maxAngle);
    if (!Number.isFinite(minAngle) || minAngle < 1 || minAngle > 179) {
      minAngle = DEFAULT_MIN_ANGLE;
    }
    if (!Number.isFinite(maxAngle) || maxAngle <= minAngle || maxAngle > 180) {
      maxAngle = Math.max(DEFAULT_MAX_ANGLE, minAngle + 0.5);
    }
    merged.minAngle = Math.round(minAngle * 10) / 10;
    merged.maxAngle = Math.round(maxAngle * 10) / 10;

    return merged;
  }

  /**
   * Waits for WME's SDK_INITIALIZED promise to appear and resolve, then resolves getWmeSdk
   * and returns an initialized SDK instance.
   *
   * Note: In WME, `window.getWmeSdk` is attached only after `window.SDK_INITIALIZED` resolves,
   * so checking `getWmeSdk` beforehand will fail.
   *
   * @param {object} win - Window / unsafeWindow object
   * @param {{timeoutMs?: number, intervalMs?: number}} [opts]
   * @returns {Promise<object>}
   */
  async function waitForWmeSdk(win, { timeoutMs = 30000, intervalMs = 100 } = {}) {
    const start = Date.now();
    while (!win || !win.SDK_INITIALIZED) {
      if (Date.now() - start >= timeoutMs) {
        throw new Error('WME SDK_INITIALIZED не зʼявився вчасно');
      }
      await new Promise((resolve) => setTimeout(resolve, intervalMs));
    }

    await win.SDK_INITIALIZED;

    const getWmeSdkFn =
      typeof win.getWmeSdk === 'function'
        ? win.getWmeSdk
        : typeof getWmeSdk === 'function'
          ? getWmeSdk
          : null;

    if (!getWmeSdkFn) {
      throw new Error('getWmeSdk недоступний після завершення SDK_INITIALIZED');
    }

    try {
      return getWmeSdkFn({
        scriptId: SCRIPT_ID,
        scriptName: SCRIPT_NAME,
        mode: 'async',
      });
    } catch (_) {
      return getWmeSdkFn({
        scriptId: SCRIPT_ID,
        scriptName: SCRIPT_NAME,
      });
    }
  }

  // Export pure logic for Node.js unit testing
  const exported = {
    TURN_ANGLE,
    GRAY_ZONE,
    DEFAULT_MIN_ANGLE,
    DEFAULT_MAX_ANGLE,
    NON_DRIVABLE_ROAD_TYPES,
    DEFAULT_SETTINGS,
    sphericalBearing,
    geodesicBearing,
    getSegmentDepartureAngle,
    computeTurnAngle,
    classifyGrayZoneTurn,
    formatOpCodeLabel,
    analyzeNodeTurns,
    applyTurnInstructionOverride,
    sanitizeSettings,
    waitForWmeSdk,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exported;
  }

  // Stop here when loaded in Node.js test environment
  if (typeof window === 'undefined' || typeof document === 'undefined') {
    return;
  }

  // ── Browser Runtime (WME Userscript) ──────────────────────────────────────
  const pageWindow = typeof unsafeWindow !== 'undefined' ? unsafeWindow : window;

  let sdk = null;
  let settings = loadSettings();
  let tabElements = null;
  let lastAnalysisResults = [];
  let recentLogs = [];
  let debounceTimer = null;
  let isProcessing = false;
  let toastTimeout = null;

  function loadSettings() {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      if (!raw) return sanitizeSettings({});
      return sanitizeSettings(JSON.parse(raw));
    } catch (_) {
      return sanitizeSettings({});
    }
  }

  function saveSettings(nextSettings) {
    settings = sanitizeSettings(nextSettings);
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(settings));
    } catch (_) {
      // Ignore storage quota / privacy mode errors
    }
  }

  function addLogEntry(entry) {
    recentLogs.unshift(entry);
    if (recentLogs.length > 10) {
      recentLogs = recentLogs.slice(0, 10);
    }
  }

  function escapeHtml(value) {
    return String(value)
      .replace(/&/g, '&amp;')
      .replace(/</g, '&lt;')
      .replace(/>/g, '&gt;')
      .replace(/"/g, '&quot;');
  }

  function showToast(message, variant = 'success') {
    if (!settings.showToast) return;

    let toast = document.getElementById('wme-ato-toast');
    if (!toast) {
      toast = document.createElement('div');
      toast.id = 'wme-ato-toast';
      toast.style.cssText = [
        'position:fixed',
        'bottom:24px',
        'right:24px',
        'z-index:99999',
        'max-width:360px',
        'padding:10px 14px',
        'border-radius:8px',
        'font-size:13px',
        'font-weight:500',
        'line-height:1.4',
        'box-shadow:0 4px 16px rgba(0,0,0,0.28)',
        'color:#fff',
        'transition:opacity 0.2s ease',
        'pointer-events:none',
      ].join(';');
      document.body.appendChild(toast);
    }

    toast.style.background =
      variant === 'error'
        ? '#c62828'
        : variant === 'warning'
          ? '#ef6c00'
          : '#2e7d32';
    toast.textContent = message;
    toast.style.opacity = '1';

    if (toastTimeout) {
      clearTimeout(toastTimeout);
    }
    toastTimeout = setTimeout(function () {
      if (toast) {
        toast.style.opacity = '0';
      }
    }, 4000);
  }

  function injectStyles() {
    if (document.getElementById('wme-ato-styles')) return;
    const style = document.createElement('style');
    style.id = 'wme-ato-styles';
    style.textContent = [
      '.wme-ato-panel { padding: 10px; font-size: 12px; color: var(--content_default, #222); box-sizing: border-box; }',
      '.wme-ato-header { display: flex; justify-content: space-between; align-items: center; padding: 8px 10px; margin-bottom: 10px; border-radius: 8px; background: linear-gradient(135deg, #f59e0b, #d97706); color: #111; }',
      '.wme-ato-title { font-weight: 700; font-size: 13px; }',
      '.wme-ato-version { font-size: 11px; opacity: 0.8; }',
      '.wme-ato-card { border: 1px solid var(--hairline, #dcdcdc); border-radius: 8px; margin-bottom: 10px; overflow: hidden; background: var(--background_default, #fff); }',
      '.wme-ato-card-title { padding: 7px 10px; font-weight: 700; font-size: 11px; text-transform: uppercase; letter-spacing: 0.03em; border-bottom: 1px solid var(--hairline, #dcdcdc); background: rgba(128,128,128,0.08); }',
      '.wme-ato-card-body { padding: 8px 10px; }',
      '.wme-ato-row { display: flex; justify-content: space-between; align-items: center; gap: 8px; margin-bottom: 8px; }',
      '.wme-ato-row:last-child { margin-bottom: 0; }',
      '.wme-ato-row label { flex: 1; margin: 0; font-weight: 400; cursor: pointer; }',
      '.wme-ato-row input[type="number"] { width: 64px; padding: 3px 6px; border: 1px solid var(--hairline, #ccc); border-radius: 4px; background: var(--background_default, #fff); color: var(--content_default, #222); text-align: right; }',
      '.wme-ato-actions { display: flex; flex-direction: column; gap: 6px; margin-bottom: 10px; }',
      '.wme-ato-btn { width: 100%; padding: 7px 10px; border-radius: 6px; border: 1px solid transparent; font-size: 12px; font-weight: 600; cursor: pointer; }',
      '.wme-ato-btn-primary { background: #1976d2; color: #fff; }',
      '.wme-ato-btn-primary:hover:not(:disabled) { background: #1565c0; }',
      '.wme-ato-btn-primary:disabled { opacity: 0.5; cursor: not-allowed; }',
      '.wme-ato-btn-secondary { background: transparent; border-color: var(--hairline, #ccc); color: var(--content_default, #333); }',
      '.wme-ato-btn-secondary:hover { background: rgba(128,128,128,0.1); }',
      '.wme-ato-turn-item { padding: 6px 8px; border: 1px solid var(--hairline, #e5e5e5); border-radius: 6px; margin-bottom: 6px; }',
      '.wme-ato-turn-item:last-child { margin-bottom: 0; }',
      '.wme-ato-turn-top { display: flex; justify-content: space-between; align-items: center; font-weight: 600; margin-bottom: 3px; gap: 6px; }',
      '.wme-ato-turn-path { font-size: 11px; opacity: 0.85; word-break: break-word; }',
      '.wme-ato-badge { display: inline-block; padding: 1px 6px; border-radius: 999px; font-size: 10px; font-weight: 600; white-space: nowrap; }',
      '.wme-ato-badge-apply { background: #fef3c7; color: #92400e; }',
      '.wme-ato-badge-ok { background: #dcfce7; color: #166534; }',
      '.wme-ato-badge-skip { background: #e5e7eb; color: #374151; }',
      '.wme-ato-badge-err { background: #fee2e2; color: #991b1b; }',
      '.wme-ato-muted { opacity: 0.72; font-size: 11px; }',
      '.wme-ato-log-item { font-size: 11px; padding: 4px 0; border-bottom: 1px dashed var(--hairline, #e0e0e0); }',
      '.wme-ato-log-item:last-child { border-bottom: none; }',
    ].join('\n');
    document.head.appendChild(style);
  }

  function updateTabIndicator() {
    if (!tabElements || !tabElements.tabLabel) return;
    const dot = tabElements.tabLabel.querySelector('#wme-ato-dot');
    if (dot) {
      dot.style.background = settings.autoApplyOnSelect ? '#22c55e' : '#9ca3af';
      dot.title = settings.autoApplyOnSelect ? 'Авто-режим увімкнено' : 'Авто-режим вимкнено';
    }
  }

  function renderPanel() {
    if (!tabElements || !tabElements.tabPane) return;
    const pane = tabElements.tabPane;
    pane.classList.add('wme-ato-panel');

    const totalCandidates = lastAnalysisResults.reduce((acc, r) => acc + r.candidates.length, 0);
    const hasSelectedNodes = lastAnalysisResults.length > 0;
    const hasEditableCandidates = lastAnalysisResults.some((r) => r.canEdit && r.candidates.length > 0);

    let analysisHtml = '';
    if (!hasSelectedNodes) {
      analysisHtml = '<div class="wme-ato-muted">Виберіть вузол на карті для аналізу кутів 44°–47°.</div>';
    } else {
      analysisHtml = lastAnalysisResults
        .map((res) => {
          const headerNote = !res.canEdit
            ? '<span class="wme-ato-badge wme-ato-badge-err">Немає прав</span>'
            : `<span class="wme-ato-muted">Сегментів: ${res.segmentCount}</span>`;

          if (res.reason === 'few_segments') {
            return `
              <div style="margin-bottom:8px;">
                <div class="wme-ato-row"><strong>Вузол #${res.nodeId}</strong>${headerNote}</div>
                <div class="wme-ato-muted">Менше 3 сегментів — розгалуження відсутнє.</div>
              </div>
            `;
          }

          const allItems = [
            ...res.candidates.map((c) => Object.assign({}, c, { status: 'candidate' })),
            ...res.skipped,
          ];

          if (allItems.length === 0) {
            return `
              <div style="margin-bottom:8px;">
                <div class="wme-ato-row"><strong>Вузол #${res.nodeId}</strong>${headerNote}</div>
                <div class="wme-ato-muted">Поворотів у діапазоні ${settings.minAngle}°–${settings.maxAngle}° не знайдено.</div>
              </div>
            `;
          }

          const itemsHtml = allItems
            .map((item) => {
              let badgeClass = 'wme-ato-badge-apply';
              let badgeText = 'Очікує';
              if (item.status === 'already_matching') {
                badgeClass = 'wme-ato-badge-ok';
                badgeText = 'Вже встановлено';
              } else if (item.status === 'existing_override') {
                badgeClass = 'wme-ato-badge-skip';
                badgeText = `Пропущено (${escapeHtml(item.existingOpCode)})`;
              } else if (item.status === 'single_allowed_exit') {
                badgeClass = 'wme-ato-badge-skip';
                badgeText = 'Пропущено (1 вихід)';
              } else if (!res.canEdit) {
                badgeClass = 'wme-ato-badge-err';
                badgeText = 'Недостатньо прав';
              }

              return `
                <div class="wme-ato-turn-item">
                  <div class="wme-ato-turn-top">
                    <span>${escapeHtml(formatOpCodeLabel(item.targetOpCode))} (${item.absAngle.toFixed(2)}°)</span>
                    <span class="wme-ato-badge ${badgeClass}">${badgeText}</span>
                  </div>
                  <div class="wme-ato-turn-path">
                    ${escapeHtml(item.fromLabel)} → ${escapeHtml(item.toLabel)}
                  </div>
                </div>
              `;
            })
            .join('');

          return `
            <div style="margin-bottom:8px;">
              <div class="wme-ato-row"><strong>Вузол #${res.nodeId}</strong>${headerNote}</div>
              ${itemsHtml}
            </div>
          `;
        })
        .join('');
    }

    const logsHtml =
      recentLogs.length === 0
        ? '<div class="wme-ato-muted">Ще немає застосованих змін у цій сесії.</div>'
        : recentLogs
            .map(
              (log) =>
                `<div class="wme-ato-log-item"><strong>${escapeHtml(log.time)}</strong> · Вузол #${log.nodeId}: ${escapeHtml(log.text)}</div>`,
            )
            .join('');

    pane.innerHTML = `
      <div class="wme-ato-header">
        <span class="wme-ato-title">Turn Override (44°–47°)</span>
        <span class="wme-ato-version">v${SCRIPT_VERSION}</span>
      </div>

      <div class="wme-ato-card">
        <div class="wme-ato-card-title">Налаштування</div>
        <div class="wme-ato-card-body">
          <div class="wme-ato-row">
            <label for="wme-ato-auto">Автоматично при виборі вузла</label>
            <input type="checkbox" id="wme-ato-auto" ${settings.autoApplyOnSelect ? 'checked' : ''}>
          </div>
          <div class="wme-ato-row">
            <label for="wme-ato-skip">Пропускати існуючі підказки (TIO)</label>
            <input type="checkbox" id="wme-ato-skip" ${settings.skipExistingOverride ? 'checked' : ''}>
          </div>
          <div class="wme-ato-row">
            <label for="wme-ato-single-exit">Пропускати, якщо лише 1 дозволений вихід</label>
            <input type="checkbox" id="wme-ato-single-exit" ${settings.skipSingleAllowedExit ? 'checked' : ''}>
          </div>
          <div class="wme-ato-row">
            <label for="wme-ato-toast-cb">Показувати сповіщення</label>
            <input type="checkbox" id="wme-ato-toast-cb" ${settings.showToast ? 'checked' : ''}>
          </div>
          <div class="wme-ato-row">
            <label for="wme-ato-min">Мін. кут (°)</label>
            <input type="number" id="wme-ato-min" step="0.1" min="1" max="179" value="${settings.minAngle}">
          </div>
          <div class="wme-ato-row">
            <label for="wme-ato-max">Макс. кут (°)</label>
            <input type="number" id="wme-ato-max" step="0.1" min="1" max="180" value="${settings.maxAngle}">
          </div>
        </div>
      </div>

      <div class="wme-ato-actions">
        <button type="button" id="wme-ato-apply-btn" class="wme-ato-btn wme-ato-btn-primary" ${hasEditableCandidates ? '' : 'disabled'}>
          Застосувати для вибраного вузла${totalCandidates > 0 ? ` (${totalCandidates})` : ''}
        </button>
        <button type="button" id="wme-ato-reset-btn" class="wme-ato-btn wme-ato-btn-secondary">
          Скинути налаштування
        </button>
      </div>

      <div class="wme-ato-card">
        <div class="wme-ato-card-title">Аналіз вибраного вузла</div>
        <div class="wme-ato-card-body">${analysisHtml}</div>
      </div>

      <div class="wme-ato-card">
        <div class="wme-ato-card-title">Останні дії</div>
        <div class="wme-ato-card-body">${logsHtml}</div>
      </div>

      <div style="margin-top:12px;padding-top:6px;border-top:1px solid #eee;width:100%;box-sizing:border-box;">
        <div style="background:#005bbb;color:#fff;padding:8px;font-size:25px;text-align:center;width:100%;box-sizing:border-box;">made in</div>
        <div style="background:#ffd500;color:#000;padding:8px;font-size:25px;text-align:center;width:100%;box-sizing:border-box;">Ukraine</div>
      </div>
    `;

    bindPanelEvents();
    updateTabIndicator();
  }

  function bindPanelEvents() {
    const autoEl = document.getElementById('wme-ato-auto');
    const skipEl = document.getElementById('wme-ato-skip');
    const singleExitEl = document.getElementById('wme-ato-single-exit');
    const toastEl = document.getElementById('wme-ato-toast-cb');
    const minEl = document.getElementById('wme-ato-min');
    const maxEl = document.getElementById('wme-ato-max');
    const applyBtn = document.getElementById('wme-ato-apply-btn');
    const resetBtn = document.getElementById('wme-ato-reset-btn');

    if (autoEl) {
      autoEl.addEventListener('change', () => {
        saveSettings(Object.assign({}, settings, { autoApplyOnSelect: autoEl.checked }));
        updateTabIndicator();
      });
    }
    if (skipEl) {
      skipEl.addEventListener('change', async () => {
        saveSettings(Object.assign({}, settings, { skipExistingOverride: skipEl.checked }));
        await processCurrentSelection(false);
      });
    }
    if (singleExitEl) {
      singleExitEl.addEventListener('change', async () => {
        saveSettings(Object.assign({}, settings, { skipSingleAllowedExit: singleExitEl.checked }));
        await processCurrentSelection(false);
      });
    }
    if (toastEl) {
      toastEl.addEventListener('change', () => {
        saveSettings(Object.assign({}, settings, { showToast: toastEl.checked }));
      });
    }
    const onRangeChange = async () => {
      saveSettings(
        Object.assign({}, settings, {
          minAngle: minEl ? minEl.value : settings.minAngle,
          maxAngle: maxEl ? maxEl.value : settings.maxAngle,
        }),
      );
      await processCurrentSelection(false);
    };
    if (minEl) minEl.addEventListener('change', onRangeChange);
    if (maxEl) maxEl.addEventListener('change', onRangeChange);

    if (applyBtn) {
      applyBtn.addEventListener('click', async () => {
        await processCurrentSelection(true);
      });
    }
    if (resetBtn) {
      resetBtn.addEventListener('click', async () => {
        saveSettings(DEFAULT_SETTINGS);
        await processCurrentSelection(false);
      });
    }
  }

  async function processCurrentSelection(shouldApply) {
    if (!sdk || isProcessing) return;
    isProcessing = true;

    try {
      const selection = await sdk.Editing.getSelection();
      if (!selection || selection.objectType !== 'node' || !Array.isArray(selection.ids) || selection.ids.length === 0) {
        lastAnalysisResults = [];
        renderPanel();
        return;
      }

      const results = [];
      let totalApplied = 0;
      let leftApplied = 0;
      let rightApplied = 0;
      let firstError = null;

      for (const nodeId of selection.ids) {
        const analysis = await analyzeNodeTurns(sdk, nodeId, settings);
        results.push(analysis);

        if (!shouldApply || !analysis.canEdit || analysis.candidates.length === 0) {
          continue;
        }

        let nodeApplied = 0;
        let nodeLeft = 0;
        let nodeRight = 0;

        for (const candidate of analysis.candidates) {
          const outcome = applyTurnInstructionOverride(pageWindow, {
            nodeId: candidate.nodeId,
            fromSegmentId: candidate.fromSegmentId,
            toSegmentId: candidate.toSegmentId,
            opCode: candidate.targetOpCode,
            skipExistingOverride: settings.skipExistingOverride,
          });

          if (outcome.ok) {
            nodeApplied += 1;
            totalApplied += 1;
            if (candidate.targetOpCode === 'TURN_LEFT') {
              nodeLeft += 1;
              leftApplied += 1;
            } else if (candidate.targetOpCode === 'TURN_RIGHT') {
              nodeRight += 1;
              rightApplied += 1;
            }
          } else if (!outcome.skipped && outcome.error && !firstError) {
            firstError = outcome.error;
          }
        }

        if (nodeApplied > 0) {
          const now = new Date().toLocaleTimeString('uk-UA', { hour: '2-digit', minute: '2-digit', second: '2-digit' });
          addLogEntry({
            time: now,
            nodeId,
            text: `встановлено ${nodeApplied} (↰ ${nodeLeft}, ↱ ${nodeRight})`,
          });
        }
      }

      // Re-analyze after applying so UI reflects updated instructionOpCode
      if (totalApplied > 0) {
        const refreshed = [];
        for (const nodeId of selection.ids) {
          refreshed.push(await analyzeNodeTurns(sdk, nodeId, settings));
        }
        lastAnalysisResults = refreshed;
        showToast(
          `Встановлено підказок: ${totalApplied} (ліворуч: ${leftApplied}, праворуч: ${rightApplied})`,
          'success',
        );
      } else {
        lastAnalysisResults = results;
        if (firstError) {
          showToast(`Помилка: ${firstError}`, 'error');
        }
      }

      renderPanel();
    } catch (err) {
      console.error(`[${SCRIPT_NAME}]`, err);
      showToast(`Помилка аналізу вузла: ${err && err.message ? err.message : err}`, 'error');
    } finally {
      isProcessing = false;
    }
  }

  function scheduleSelectionProcessing(shouldApply) {
    if (debounceTimer) {
      clearTimeout(debounceTimer);
    }
    debounceTimer = setTimeout(function () {
      debounceTimer = null;
      processCurrentSelection(shouldApply);
    }, 100);
  }

  async function init() {
    sdk = await waitForWmeSdk(pageWindow);

    // Register listener before checking isReady() so a wme-ready fired in between isn't missed.
    const readyEvent = sdk.Events.once({ eventName: 'wme-ready' });
    if (!(await sdk.State.isReady())) {
      await readyEvent;
    }

    injectStyles();

    tabElements = await sdk.Sidebar.registerScriptTab();
    tabElements.tabLabel.innerHTML =
      '<span id="wme-ato-dot" style="display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:5px;vertical-align:middle;"></span>' +
      '<span>Turn 44-47°</span>';

    renderPanel();
    console.info(`[${SCRIPT_NAME}] v${SCRIPT_VERSION} ініціалізовано`);

    sdk.Events.on({
      eventName: 'wme-selection-changed',
      eventHandler: function () {
        scheduleSelectionProcessing(settings.autoApplyOnSelect);
      },
    });

    // Read-only UI refresh after manual edits/undo/redo
    sdk.Events.on({
      eventName: 'wme-after-edit',
      eventHandler: function () {
        scheduleSelectionProcessing(false);
      },
    });

    await processCurrentSelection(settings.autoApplyOnSelect);
  }

  init().catch(function (err) {
    console.error(`[${SCRIPT_NAME}] Помилка ініціалізації:`, err);
  });
})(typeof window !== 'undefined' ? window : globalThis);
