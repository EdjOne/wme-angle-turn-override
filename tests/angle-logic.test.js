'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');

const {
  TURN_ANGLE,
  GRAY_ZONE,
  DEFAULT_MIN_ANGLE,
  DEFAULT_MAX_ANGLE,
  NON_DRIVABLE_ROAD_TYPES,
  sphericalBearing,
  geodesicBearing,
  getSegmentDepartureAngle,
  computeTurnAngle,
  classifyGrayZoneTurn,
  analyzeNodeTurns,
  applyTurnInstructionOverride,
  sanitizeSettings,
  waitForWmeSdk,
} = require('../wme-angle-turn-override.user.js');

/**
 * Helper to create a destination [lon, lat] point from origin [lon, lat] at compass bearing (deg)
 * and distance (meters) on the WGS84 ellipsoid (Vincenty direct formula).
 */
function destinationPoint(origin, distanceMeters, compassBearingDeg) {
  const a = 6378137.0;
  const f = 1 / 298.257223563;
  const b = (1 - f) * a;
  const lon1 = (origin[0] * Math.PI) / 180;
  const lat1 = (origin[1] * Math.PI) / 180;
  const alpha1 = (compassBearingDeg * Math.PI) / 180;

  const sinAlpha1 = Math.sin(alpha1);
  const cosAlpha1 = Math.cos(alpha1);
  const tanU1 = (1 - f) * Math.tan(lat1);
  const cosU1 = 1 / Math.sqrt(1 + tanU1 * tanU1);
  const sinU1 = tanU1 * cosU1;

  const sigma1 = Math.atan2(tanU1, cosAlpha1);
  const sinAlpha = cosU1 * sinAlpha1;
  const cosSqAlpha = 1 - sinAlpha * sinAlpha;
  const uSq = (cosSqAlpha * (a * a - b * b)) / (b * b);
  const A = 1 + (uSq / 16384) * (4096 + uSq * (-768 + uSq * (320 - 175 * uSq)));
  const B = (uSq / 1024) * (256 + uSq * (-128 + uSq * (74 - 47 * uSq)));

  let sigma = distanceMeters / (b * A);
  let sigmaP;
  let cos2SigmaM;
  let sinSigma;
  let cosSigma;

  do {
    cos2SigmaM = Math.cos(2 * sigma1 + sigma);
    sinSigma = Math.sin(sigma);
    cosSigma = Math.cos(sigma);
    const deltaSigma =
      B *
      sinSigma *
      (cos2SigmaM +
        (B / 4) *
          (cosSigma * (-1 + 2 * cos2SigmaM * cos2SigmaM) -
            (B / 6) * cos2SigmaM * (-3 + 4 * sinSigma * sinSigma) * (-3 + 4 * cos2SigmaM * cos2SigmaM)));
    sigmaP = sigma;
    sigma = distanceMeters / (b * A) + deltaSigma;
  } while (Math.abs(sigma - sigmaP) > 1e-12);

  const tmp = sinU1 * sinSigma - cosU1 * cosSigma * cosAlpha1;
  const lat2 = Math.atan2(
    sinU1 * cosSigma + cosU1 * sinSigma * cosAlpha1,
    (1 - f) * Math.sqrt(sinAlpha * sinAlpha + tmp * tmp),
  );
  const lambda = Math.atan2(sinSigma * sinAlpha1, cosU1 * cosSigma - sinU1 * sinSigma * cosAlpha1);
  const C = (f / 16) * cosSqAlpha * (4 + f * (4 - 3 * cosSqAlpha));
  const L =
    lambda -
    (1 - C) *
      f *
      sinAlpha *
      (sigma + C * sinSigma * (cos2SigmaM + C * cosSigma * (-1 + 2 * cos2SigmaM * cos2SigmaM)));
  const lon2 = lon1 + L;

  return [(lon2 * 180) / Math.PI, (lat2 * 180) / Math.PI];
}

function createMockSdk({
  nodes,
  segments,
  streets = {},
  turns = [],
  disallowedPairs = [],
  directionBlockedPairs = [],
  editingAllowed = true,
  canEditTurns = true,
}) {
  const disallowedSet = new Set(disallowedPairs);
  const dirBlockedSet = new Set(directionBlockedPairs);

  return {
    DataModel: {
      Nodes: {
        async getById({ nodeId }) {
          return nodes[nodeId] || null;
        },
      },
      Segments: {
        async getById({ segmentId }) {
          return segments[segmentId] || null;
        },
      },
      Streets: {
        async getById({ streetId }) {
          return streets[streetId] || null;
        },
      },
      Turns: {
        async getTurnsThroughNode({ nodeId }) {
          return turns.filter((t) => t.nodeId === nodeId);
        },
        async isTurnAllowedBySegmentDirections({ fromSegmentId, toSegmentId }) {
          return !dirBlockedSet.has(`${fromSegmentId}->${toSegmentId}`);
        },
        async isTurnAllowed({ fromSegmentId, toSegmentId }) {
          return !disallowedSet.has(`${fromSegmentId}->${toSegmentId}`);
        },
        async canEditTurnsThroughNode() {
          return canEditTurns;
        },
      },
    },
    Editing: {
      async isEditingAllowed() {
        return editingAllowed;
      },
    },
  };
}

test('constants match WME JAI gray-zone definition (44.0° - 47.0°)', () => {
  assert.equal(TURN_ANGLE, 45.5);
  assert.equal(GRAY_ZONE, 1.5);
  assert.equal(DEFAULT_MIN_ANGLE, 44.0);
  assert.equal(DEFAULT_MAX_ANGLE, 47.0);
});

test('geodesicBearing computes accurate cardinal and diagonal compass bearings', () => {
  const center = [30.5234, 50.4501]; // Kyiv
  const north = destinationPoint(center, 100, 0);
  const east = destinationPoint(center, 100, 90);
  const south = destinationPoint(center, 100, 180);
  const west = destinationPoint(center, 100, -90);
  const ne = destinationPoint(center, 100, 45);
  const nw = destinationPoint(center, 100, -45);

  assert.ok(Math.abs(geodesicBearing(center, north) - 0) < 0.01);
  assert.ok(Math.abs(geodesicBearing(center, east) - 90) < 0.01);
  assert.ok(Math.abs(Math.abs(geodesicBearing(center, south)) - 180) < 0.01);
  assert.ok(Math.abs(geodesicBearing(center, west) - -90) < 0.01);
  assert.ok(Math.abs(geodesicBearing(center, ne) - 45) < 0.01);
  assert.ok(Math.abs(geodesicBearing(center, nw) - -45) < 0.01);
});

test('getSegmentDepartureAngle handles fromNodeId, toNodeId, curved segments, and invalid input', () => {
  const nodePt = [30.5234, 50.4501];
  const nearNorth = destinationPoint(nodePt, 30, 0);
  const farEast = destinationPoint(nearNorth, 100, 90);

  // Segment starts at nodeId (goes North initially, then turns East) -> must use first vertex (North = 90° math)
  const segFrom = {
    id: 1,
    fromNodeId: 10,
    toNodeId: 20,
    geometry: { type: 'LineString', coordinates: [nodePt, nearNorth, farEast] },
  };
  const angleFrom = getSegmentDepartureAngle(10, segFrom);
  assert.ok(Math.abs(angleFrom - 90) < 0.05, `Expected ~90, got ${angleFrom}`);

  // Segment ends at nodeId (reversed coordinate order) -> must use next-to-last -> last vertex (North = 90° math)
  const segTo = {
    id: 2,
    fromNodeId: 20,
    toNodeId: 10,
    geometry: { type: 'LineString', coordinates: [farEast, nearNorth, nodePt] },
  };
  const angleTo = getSegmentDepartureAngle(10, segTo);
  assert.ok(Math.abs(angleTo - 90) < 0.05, `Expected ~90, got ${angleTo}`);

  // Unrelated node or missing geometry -> null
  assert.equal(getSegmentDepartureAngle(999, segFrom), null);
  assert.equal(getSegmentDepartureAngle(10, null), null);
  assert.equal(getSegmentDepartureAngle(10, { fromNodeId: 10, toNodeId: 20, geometry: { coordinates: [nodePt] } }), null);
});

test('computeTurnAngle preserves WME JAI sign convention across all quadrants', () => {
  // Driving North -> incoming segment leaves node toward South (math 270°)
  assert.equal(computeTurnAngle(270, 90), 0); // straight North
  assert.equal(computeTurnAngle(270, 45), -45); // 45° right (NE) -> negative
  assert.equal(computeTurnAngle(270, 135), 45); // 45° left (NW) -> positive

  // Driving East -> incoming segment leaves node toward West (math 180°)
  assert.equal(computeTurnAngle(180, 0), 0); // straight East
  assert.equal(computeTurnAngle(180, 315), -45); // 45° right (SE)
  assert.equal(computeTurnAngle(180, 45), 45); // 45° left (NE)

  // Driving South -> incoming segment leaves node toward North (math 90°)
  assert.equal(computeTurnAngle(90, 270), 0); // straight South
  assert.equal(computeTurnAngle(90, 225), -45); // 45° right (SW)
  assert.equal(computeTurnAngle(90, 315), 45); // 45° left (SE)

  // Wrap-around across 0°/360° (driving West -> incoming leaves East = 0°)
  assert.equal(computeTurnAngle(0, 180), 0); // straight West
  assert.equal(computeTurnAngle(0, 135), -45); // 45° right (NW)
  assert.equal(computeTurnAngle(0, 225), 45); // 45° left (SW)
});

test('classifyGrayZoneTurn checks boundaries [44.0, 47.0) and direction signs', () => {
  assert.equal(classifyGrayZoneTurn(43.99), null);
  assert.equal(classifyGrayZoneTurn(-43.99), null);
  assert.equal(classifyGrayZoneTurn(44.0), 'TURN_LEFT');
  assert.equal(classifyGrayZoneTurn(-44.0), 'TURN_RIGHT');
  assert.equal(classifyGrayZoneTurn(45.5), 'TURN_LEFT');
  assert.equal(classifyGrayZoneTurn(-45.5), 'TURN_RIGHT');
  assert.equal(classifyGrayZoneTurn(46.99), 'TURN_LEFT');
  assert.equal(classifyGrayZoneTurn(-46.99), 'TURN_RIGHT');
  assert.equal(classifyGrayZoneTurn(47.0), null);
  assert.equal(classifyGrayZoneTurn(-47.0), null);
  assert.equal(classifyGrayZoneTurn(168.0), null); // U-turn gray zone must NOT be touched
  assert.equal(classifyGrayZoneTurn(NaN), null);
  assert.equal(classifyGrayZoneTurn(null), null);
});

test('analyzeNodeTurns detects gray-zone left and right turns at a 4-way intersection', async () => {
  const center = [30.5234, 50.4501];
  const segSouth = {
    id: 101,
    fromNodeId: 1,
    toNodeId: 10,
    junctionId: null,
    primaryStreetId: 1,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, 180)] },
  };
  const segNorth = {
    id: 102,
    fromNodeId: 10,
    toNodeId: 2,
    junctionId: null,
    primaryStreetId: 1,
    geometry: { type: 'LineString', coordinates: [destinationPoint(center, 100, 0), center] },
  };
  const segNE = {
    id: 103,
    fromNodeId: 10,
    toNodeId: 3,
    junctionId: null,
    primaryStreetId: 2,
    geometry: { type: 'LineString', coordinates: [destinationPoint(center, 100, 45.5), center] },
  };
  const segNW = {
    id: 104,
    fromNodeId: 10,
    toNodeId: 4,
    junctionId: null,
    primaryStreetId: 3,
    geometry: { type: 'LineString', coordinates: [destinationPoint(center, 100, -45.5), center] },
  };

  const sdk = createMockSdk({
    nodes: { 10: { id: 10, connectedSegmentIds: [101, 102, 103, 104] } },
    segments: { 101: segSouth, 102: segNorth, 103: segNE, 104: segNW },
    streets: {
      1: { id: 1, name: 'Хрещатик' },
      2: { id: 2, name: 'Праве відгалуження' },
      3: { id: 3, name: 'Ліве відгалуження' },
    },
  });

  const result = await analyzeNodeTurns(sdk, 10);
  assert.equal(result.canEdit, true);
  assert.equal(result.reason, null);

  const fromSouthRight = result.candidates.find(
    (c) => c.fromSegmentId === 101 && c.toSegmentId === 103,
  );
  const fromSouthLeft = result.candidates.find(
    (c) => c.fromSegmentId === 101 && c.toSegmentId === 104,
  );

  assert.ok(fromSouthRight, 'Expected 101 -> 103 candidate');
  assert.equal(fromSouthRight.targetOpCode, 'TURN_RIGHT');
  assert.ok(Math.abs(fromSouthRight.absAngle - 45.5) < 0.05);

  assert.ok(fromSouthLeft, 'Expected 101 -> 104 candidate');
  assert.equal(fromSouthLeft.targetOpCode, 'TURN_LEFT');
  assert.ok(Math.abs(fromSouthLeft.absAngle - 45.5) < 0.05);
});

test('analyzeNodeTurns skips 2-segment nodes, roundabouts, disallowed turns, and existing overrides', async () => {
  const center = [30.5234, 50.4501];

  // 1. 2-segment node
  const sdkTwoSeg = createMockSdk({
    nodes: { 1: { id: 1, connectedSegmentIds: [11, 12] } },
    segments: {},
  });
  const resTwo = await analyzeNodeTurns(sdkTwoSeg, 1);
  assert.equal(resTwo.reason, 'few_segments');
  assert.equal(resTwo.candidates.length, 0);

  // 2. 4-segment node with roundabout, disallowed turn, existing override, matching override
  const segA = {
    id: 201,
    fromNodeId: 20,
    toNodeId: 21,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, 180)] },
  };
  const segB_ra = {
    id: 202,
    fromNodeId: 20,
    toNodeId: 22,
    junctionId: 555, // roundabout -> excluded
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, 45)] },
  };
  const segC_disallowed = {
    id: 203,
    fromNodeId: 20,
    toNodeId: 23,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, -45)] },
  };
  const segD_override = {
    id: 204,
    fromNodeId: 20,
    toNodeId: 24,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, 45.2)] },
  };
  const segE_matching = {
    id: 205,
    fromNodeId: 20,
    toNodeId: 25,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, -45.2)] },
  };

  const sdkComplex = createMockSdk({
    nodes: { 20: { id: 20, connectedSegmentIds: [201, 202, 203, 204, 205] } },
    segments: { 201: segA, 202: segB_ra, 203: segC_disallowed, 204: segD_override, 205: segE_matching },
    disallowedPairs: ['201->203'],
    directionBlockedPairs: ['203->201', '204->201', '205->201'],
    turns: [
      { id: 't1', nodeId: 20, fromSegmentId: 201, toSegmentId: 204, instructionOpCode: 'KEEP_RIGHT' },
      { id: 't2', nodeId: 20, fromSegmentId: 201, toSegmentId: 205, instructionOpCode: 'TURN_LEFT' },
    ],
    canEditTurns: false,
  });

  const resSkip = await analyzeNodeTurns(sdkComplex, 20, { skipExistingOverride: true });
  assert.equal(resSkip.canEdit, false);
  // Only 201->204 (existing_override) and 201->205 (already_matching) should be in skipped; 0 candidates
  assert.equal(
    resSkip.candidates.filter((c) => c.fromSegmentId === 201).length,
    0,
  );
  assert.ok(
    resSkip.skipped.some((s) => s.fromSegmentId === 201 && s.toSegmentId === 204 && s.status === 'existing_override'),
  );
  assert.ok(
    resSkip.skipped.some((s) => s.fromSegmentId === 201 && s.toSegmentId === 205 && s.status === 'already_matching'),
  );

  // When skipExistingOverride is false, 201->204 becomes a candidate
  const resOverwrite = await analyzeNodeTurns(sdkComplex, 20, { skipExistingOverride: false });
  assert.ok(
    resOverwrite.candidates.some(
      (c) => c.fromSegmentId === 201 && c.toSegmentId === 204 && c.targetOpCode === 'TURN_RIGHT',
    ),
  );
});

test('applyTurnInstructionOverride dispatches SetTurn action with instructionOpcode', () => {
  const addedActions = [];

  class FakeSetTurn {
    constructor(graph, turn) {
      this.graph = graph;
      this.turn = turn;
    }
  }

  function makeTurnData(opcode) {
    return {
      instructionOpcode: opcode,
      getInstructionOpcode() {
        return this.instructionOpcode;
      },
      withInstructionOpcode(nextOpcode) {
        return makeTurnData(nextOpcode);
      },
    };
  }

  const fakeTurnGraph = {
    getTurnThroughNode(nodeModel, fromModel, toModel) {
      assert.equal(nodeModel.id, 10);
      assert.equal(fromModel.id, 101);
      assert.equal(toModel.id, 103);
      return {
        turnData: makeTurnData(null),
        getTurnData() {
          return this.turnData;
        },
        withTurnData(nextTurnData) {
          return { turnData: nextTurnData };
        },
      };
    },
  };

  const fakeWindow = {
    require(path) {
      assert.equal(path, 'Waze/Model/Graph/Actions/SetTurn');
      return { default: FakeSetTurn };
    },
    W: {
      model: {
        getTurnGraph: () => fakeTurnGraph,
        nodes: { getObjectById: (id) => ({ id }) },
        segments: { getObjectById: (id) => ({ id }) },
        actionManager: {
          add(action) {
            addedActions.push(action);
          },
        },
      },
    },
  };

  const outcome = applyTurnInstructionOverride(fakeWindow, {
    nodeId: 10,
    fromSegmentId: 101,
    toSegmentId: 103,
    opCode: 'TURN_RIGHT',
    skipExistingOverride: true,
  });

  assert.equal(outcome.ok, true);
  assert.equal(addedActions.length, 1);
  assert.equal(addedActions[0].turn.turnData.getInstructionOpcode(), 'TURN_RIGHT');
});

test('sanitizeSettings validates bounds and restores defaults safely', () => {
  const s = sanitizeSettings({
    autoApplyOnSelect: false,
    minAngle: 'bad',
    maxAngle: 40,
  });
  assert.equal(s.autoApplyOnSelect, false);
  assert.equal(s.minAngle, 44.0);
  assert.equal(s.maxAngle, 47.0);
});

test('waitForWmeSdk waits for SDK_INITIALIZED before accessing getWmeSdk', async () => {
  const fakeWin = {};
  const fakeSdkInstance = { id: 'mock-sdk' };

  setTimeout(() => {
    fakeWin.SDK_INITIALIZED = new Promise((resolve) => {
      setTimeout(() => {
        fakeWin.getWmeSdk = (opts) => {
          assert.equal(opts.scriptId, 'wme-angle-turn-override');
          assert.equal(opts.mode, 'async');
          return fakeSdkInstance;
        };
        resolve();
      }, 20);
    });
  }, 20);

  const sdk = await waitForWmeSdk(fakeWin, { timeoutMs: 1000, intervalMs: 5 });
  assert.equal(sdk, fakeSdkInstance);
});

test('geodesicBearing uses WGS84 ellipsoid and differs ~0.08° from spherical at 50°N', () => {
  const origin = [30.5234, 50.0];
  const dLat = 0.001;
  const dLon = 0.001 / Math.cos((50.0 * Math.PI) / 180);
  const diag = [origin[0] + dLon, origin[1] + dLat];

  const sph = sphericalBearing(origin, diag);
  const wgs = geodesicBearing(origin, diag);
  const diff = Math.abs(wgs - sph);

  assert.ok(Math.abs(sph - 45.0) < 0.01, `Expected spherical ~45°, got ${sph}`);
  assert.ok(diff > 0.05 && diff < 0.15, `Expected WGS84 vs sphere diff ~0.08°, got ${diff}`);
  assert.ok(Math.abs(geodesicBearing(origin, [origin[0], origin[1] + 0.001]) - 0) < 1e-6);
  assert.ok(Math.abs(geodesicBearing(origin, [origin[0] + 0.001, origin[1]]) - 90) < 1e-3);
});

test('analyzeNodeTurns excludes U-turns on 2-segment nodes and non-drivable segments', async () => {
  const center = [30.5234, 50.4501];

  // 2-segment bend ~45° with allowed U-turn (101->101) must still be skipped as few_segments
  const seg1 = {
    id: 101,
    fromNodeId: 1,
    toNodeId: 10,
    roadType: 1,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [destinationPoint(center, 100, 180), center] },
  };
  const seg2 = {
    id: 102,
    fromNodeId: 10,
    toNodeId: 2,
    roadType: 1,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, 45)] },
  };
  const segTrail = {
    id: 103,
    fromNodeId: 10,
    toNodeId: 3,
    roadType: 5, // Walking Trail (non-drivable)
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, -45)] },
  };

  assert.ok(NON_DRIVABLE_ROAD_TYPES.has(5));
  assert.ok(NON_DRIVABLE_ROAD_TYPES.has(18));

  const sdkTwo = createMockSdk({
    nodes: { 10: { id: 10, connectedSegmentIds: [101, 102] } },
    segments: { 101: seg1, 102: seg2 },
  });
  const resTwo = await analyzeNodeTurns(sdkTwo, 10);
  assert.equal(resTwo.reason, 'few_segments');
  assert.equal(resTwo.candidates.length, 0);

  // 3rd segment is a Walking Trail -> only 2 drivable segments -> few_segments
  const sdkWithTrail = createMockSdk({
    nodes: { 10: { id: 10, connectedSegmentIds: [101, 102, 103] } },
    segments: { 101: seg1, 102: seg2, 103: segTrail },
  });
  const resTrail = await analyzeNodeTurns(sdkWithTrail, 10);
  assert.equal(resTrail.reason, 'few_segments');
  assert.equal(resTrail.candidates.length, 0);
});

test('analyzeNodeTurns skips 44-47° turn when incoming segment has only 1 allowed non-U-turn exit', async () => {
  const center = [30.5234, 50.4501];
  const segIn = {
    id: 301,
    fromNodeId: 1,
    toNodeId: 30,
    roadType: 1,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [destinationPoint(center, 100, 180), center] },
  };
  const segOnlyExit = {
    id: 302,
    fromNodeId: 30,
    toNodeId: 2,
    roadType: 1,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, 45.5)] },
  };
  const segBlockedExit = {
    id: 303,
    fromNodeId: 30,
    toNodeId: 3,
    roadType: 1,
    junctionId: null,
    geometry: { type: 'LineString', coordinates: [center, destinationPoint(center, 100, 0)] },
  };

  const sdk = createMockSdk({
    nodes: { 30: { id: 30, connectedSegmentIds: [301, 302, 303] } },
    segments: { 301: segIn, 302: segOnlyExit, 303: segBlockedExit },
    disallowedPairs: ['301->303'],
    directionBlockedPairs: ['302->301', '303->301'],
  });

  const resSkip = await analyzeNodeTurns(sdk, 30, { skipSingleAllowedExit: true });
  assert.equal(resSkip.candidates.length, 0);
  assert.ok(
    resSkip.skipped.some(
      (s) => s.fromSegmentId === 301 && s.toSegmentId === 302 && s.status === 'single_allowed_exit',
    ),
  );

  const resInclude = await analyzeNodeTurns(sdk, 30, { skipSingleAllowedExit: false });
  assert.equal(resInclude.candidates.length, 1);
  assert.equal(resInclude.candidates[0].targetOpCode, 'TURN_RIGHT');
});
