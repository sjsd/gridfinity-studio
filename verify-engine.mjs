import assert from 'node:assert/strict';
import {
  SPEC,
  calculateDrawerPlan,
  generateBaseplate,
  generateBin,
  generateBaseplateOpenSCAD,
  generateBinOpenSCAD,
  estimatePrintStats,
  calculateDrawerCabinetSpec,
  getApothecaryHandleSpec,
  generateDrawerHousing,
  generateDrawerTray,
  generateApothecaryHandle,
  generateDrawerHousingOpenSCAD,
  generateDrawerTrayOpenSCAD,
  generateApothecaryHandleOpenSCAD,
} from './gridfinity-engine.js';

function assertClose(actual, expected, tol = 0.01, label = '') {
  assert.ok(
    Math.abs(actual - expected) <= tol,
    `${label}: expected ${expected} ± ${tol}, got ${actual}`
  );
}

function verifyMesh(name, mesh, expectedDims) {
  const info = mesh.analyze();
  const stats = estimatePrintStats(info);
  const stl = mesh.toBinarySTL(name);
  const expectedBytes = 84 + info.triangleCount * 50;

  assert.equal(stl.byteLength, expectedBytes, `${name}: STL byte size mismatch`);
  assert.ok(info.watertight, `${name}: NOT watertight! openEdges=${info.openEdges}, dupEdges=${info.duplicateDirectedEdges}, vol=${info.volumeMm3}`);
  assert.ok(info.volumeMm3 > 0, `${name}: volume must be positive, got ${info.volumeMm3}`);

  if (expectedDims.x !== undefined) assertClose(info.bounds.sizeX, expectedDims.x, 0.02, `${name} sizeX`);
  if (expectedDims.y !== undefined) assertClose(info.bounds.sizeY, expectedDims.y, 0.02, `${name} sizeY`);
  if (expectedDims.z !== undefined) assertClose(info.bounds.sizeZ, expectedDims.z, 0.02, `${name} sizeZ`);
  assertClose(info.bounds.minZ, 0, 0.001, `${name} minZ must sit flat on build plate (z=0)`);

  console.log(
    `PASS  ${name.padEnd(40)} | ${info.bounds.sizeX.toFixed(2)}×${info.bounds.sizeY.toFixed(2)}×${info.bounds.sizeZ.toFixed(2)} mm | tris=${String(info.triangleCount).padStart(5)} | vol=${info.volumeCm3.toFixed(1).padStart(5)} cm³ | ~${stats.filamentG}g | watertight=OK`
  );
}

console.log('=== Verifying Gridfinity CAD Engine ===\n');

// 1. Drawer calculator & Bed Splitter
const plan = calculateDrawerPlan({
  drawerWidthMm: 420,
  drawerDepthMm: 340,
  drawerHeightMm: 70,
  bedWidthMm: 256,
  bedDepthMm: 256,
  baseplateStyle: 'thin',
});
assert.equal(plan.cols, 10);
assert.equal(plan.rows, 8);
assert.equal(plan.gridWidthMm, 420);
assert.equal(plan.gridDepthMm, 336);
assert.equal(plan.leftoverY, 4);
assert.equal(plan.tiles.length, 4); // 2x2 balanced tiles: 5x4 each!
assert.deepEqual(plan.colSplits, [5, 5]);
assert.deepEqual(plan.rowSplits, [4, 4]);
console.log(`PASS  Drawer plan (420×340 -> 10×8 grid, ${plan.tiles.length} balanced tiles: ${plan.tiles.map(t => `${t.id}=${t.cols}x${t.rows}`).join(', ')})\n`);

// 2. Baseplate variants
verifyMesh('Baseplate 1x1 thin', generateBaseplate({ cols: 1, rows: 1, style: 'thin' }), { x: 42, y: 42, z: 4.65 });
verifyMesh('Baseplate 3x2 thin', generateBaseplate({ cols: 3, rows: 2, style: 'thin' }), { x: 126, y: 84, z: 4.65 });
verifyMesh('Baseplate 4x3 solid (1.4mm)', generateBaseplate({ cols: 4, rows: 3, style: 'solid', floorThickness: 1.4 }), { x: 168, y: 126, z: 6.05 });
verifyMesh('Baseplate 2x2 magnet + M3', generateBaseplate({ cols: 2, rows: 2, style: 'magnet', screwHoles: true }), { x: 84, y: 84, z: 7.85 });
verifyMesh('Baseplate 3x2 + drawer padding', generateBaseplate({ cols: 3, rows: 2, style: 'thin', padLeft: 5, padRight: 5, padFront: 3, padBack: 7 }), { x: 136, y: 94, z: 4.65 });
verifyMesh('Baseplate 2x2 solid + 1-side pad', generateBaseplate({ cols: 2, rows: 2, style: 'solid', padRight: 12, padBack: 8 }), { x: 96, y: 92, z: 6.05 });

// 3. Classic bins
verifyMesh('Bin 1x1x3U classic (lip, scoop, mag)', generateBin({ binType: 'classic', gx: 1, gy: 1, heightU: 3, stackingLip: true, scoop: true, magnets: 'all' }), { x: 41.5, y: 41.5, z: 21 + SPEC.LIP_TOTAL_H });
verifyMesh('Bin 1x1x3U classic (no lip)', generateBin({ binType: 'classic', gx: 1, gy: 1, heightU: 3, stackingLip: false, scoop: false, magnets: 'none' }), { x: 41.5, y: 41.5, z: 21.0 });
verifyMesh('Bin 2x3x6U classic (3x2 div, label)', generateBin({ binType: 'classic', gx: 2, gy: 3, heightU: 6, divX: 3, divY: 2, scoop: true, labelTab: true, stackingLip: true, magnets: 'corners', screwHoles: true }), { x: 83.5, y: 125.5, z: 42 + SPEC.LIP_TOTAL_H });
verifyMesh('Bin 3x1x4U classic (3x1 div, press)', generateBin({ binType: 'classic', gx: 3, gy: 1, heightU: 4, divX: 3, divY: 1, scoop: true, labelTab: true, stackingLip: true, magnets: 'all', magnetFit: 'press' }), { x: 125.5, y: 41.5, z: 28 + SPEC.LIP_TOTAL_H });

// 4. Open-front hopper bins
verifyMesh('Bin 1x2x5U hopper (open front)', generateBin({ binType: 'hopper', gx: 1, gy: 2, heightU: 5, hopperCutoutRatio: 0.55, magnets: 'corners' }), { x: 41.5, y: 83.5, z: 35.0 });
verifyMesh('Bin 2x2x6U hopper (open front)', generateBin({ binType: 'hopper', gx: 2, gy: 2, heightU: 6, hopperCutoutRatio: 0.6, magnets: 'all', screwHoles: true }), { x: 83.5, y: 83.5, z: 42.0 });

// 5. Tool / Bit / Battery Organizer bins
verifyMesh('Bin 2x1x3U hex-bit organizer (4x2)', generateBin({ binType: 'organizer', gx: 2, gy: 1, heightU: 3, holeCols: 4, holeRows: 2, holeDiameter: 6.8, holeDepth: 14, holeShape: 'hex', stackingLip: false }), { x: 83.5, y: 41.5, z: 21.0 });
verifyMesh('Bin 2x2x6U AA-battery holder (4x4)', generateBin({ binType: 'organizer', gx: 2, gy: 2, heightU: 6, holeCols: 4, holeRows: 4, holeDiameter: 15.0, holeDepth: 32, holeShape: 'circle', stackingLip: true, magnets: 'corners' }), { x: 83.5, y: 83.5, z: 42 + SPEC.LIP_TOTAL_H });

// 6. Solid block / spacer
verifyMesh('Bin 2x1x3U solid blank (with lip)', generateBin({ binType: 'solid', gx: 2, gy: 1, heightU: 3, stackingLip: true, magnets: 'none' }), { x: 83.5, y: 41.5, z: 21 + SPEC.LIP_TOTAL_H });

// 6b. 4 New Popular Community Bin Variants: Eco, Cards/USB, Tool/Cable Rack, Dust-Cover Lid!
console.log('\n--- 4 New Popular Bin Variants (Eco, Cards/USB, Rack, Lid) ---');
const classic22 = generateBin({ binType: 'classic', gx: 2, gy: 2, heightU: 4, wallThickness: 1.2, stackingLip: true, magnets: 'none' }).analyze();
const eco22Mesh = generateBin({ binType: 'eco', gx: 2, gy: 2, heightU: 4, wallThickness: 1.0, ecoFloorT: 1.0, stackingLip: true });
verifyMesh('Bin 2x2x4U Eco / Ultra-Light (hollow)', eco22Mesh, { x: 83.5, y: 83.5, z: 28 + SPEC.LIP_TOTAL_H });
const eco22 = eco22Mesh.analyze();
assert.ok(eco22.volumeCm3 < classic22.volumeCm3 * 0.65, `Eco bin should save >35% filament vs classic (eco=${eco22.volumeCm3} vs classic=${classic22.volumeCm3})`);
verifyMesh('Bin 1x1x3U Eco / Ultra-Light (no lip)', generateBin({ binType: 'eco', gx: 1, gy: 1, heightU: 3, wallThickness: 0.95, ecoFloorT: 0.8, stackingLip: false }), { x: 41.5, y: 41.5, z: 21.0 });

verifyMesh('Bin 2x1x4U Cards Combo (SD+uSD+USB-A)', generateBin({ binType: 'cards', gx: 2, gy: 1, heightU: 4, cardPreset: 'combo', stackingLip: false, magnets: 'corners' }), { x: 83.5, y: 41.5, z: 28.0 });
verifyMesh('Bin 1x1x4U Cards Combo (tight 1x1)', generateBin({ binType: 'cards', gx: 1, gy: 1, heightU: 4, cardPreset: 'combo', stackingLip: true }), { x: 41.5, y: 41.5, z: 28 + SPEC.LIP_TOTAL_H });
verifyMesh('Bin 2x1x3U Cards SD grid (2x4)', generateBin({ binType: 'cards', gx: 2, gy: 1, heightU: 3, cardPreset: 'sd', slotCols: 2, slotRows: 4, stackingLip: false }), { x: 83.5, y: 41.5, z: 21.0 });
verifyMesh('Bin 2x2x4U Cards USB-A / Custom', generateBin({ binType: 'cards', gx: 2, gy: 2, heightU: 4, cardPreset: 'usba', slotCols: 4, slotRows: 3, stackingLip: true }), { x: 83.5, y: 83.5, z: 28 + SPEC.LIP_TOTAL_H });

verifyMesh('Bin 2x2x5U Tool Rack (5 vertical fins)', generateBin({ binType: 'rack', gx: 2, gy: 2, heightU: 5, rackStyle: 'fins', rackSlots: 5, magnets: 'corners' }), { x: 83.5, y: 83.5, z: 35.0 });
verifyMesh('Bin 1x2x4U Cable Rack (3 vertical fins)', generateBin({ binType: 'rack', gx: 1, gy: 2, heightU: 4, rackStyle: 'fins', rackSlots: 3 }), { x: 41.5, y: 83.5, z: 28.0 });
verifyMesh('Bin 3x2x4U Screwdriver Cradle (6 slots)', generateBin({ binType: 'rack', gx: 3, gy: 2, heightU: 4, rackStyle: 'cradle', rackSlots: 6, magnets: 'corners' }), { x: 125.5, y: 83.5, z: 28.0 });

verifyMesh('Bin 2x1 Lid (raised pull bar)', generateBin({ binType: 'lid', gx: 2, gy: 1, lidStyle: 'handle', stackingLip: false }), { x: 83.5, y: 41.5, z: 12.5 });
verifyMesh('Bin 2x2 Lid (recessed finger pull)', generateBin({ binType: 'lid', gx: 2, gy: 2, lidStyle: 'recess', stackingLip: false }), { x: 83.5, y: 83.5, z: 7.0 });
verifyMesh('Bin 2x2 Lid (flat stackable w/ lip)', generateBin({ binType: 'lid', gx: 2, gy: 2, lidStyle: 'flat', stackingLip: true }), { x: 83.5, y: 83.5, z: 7.0 + SPEC.LIP_TOTAL_H });

// 7. Apothecary Drawer System (Compact Max-Storage DEFAULT + Gridfinity-aligned mode!)
console.log('\n--- Apothecary Drawer System: Compact Max-Storage (DEFAULT) ---');
const cmp22 = calculateDrawerCabinetSpec({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4, allowBinLip: true });
assert.equal(cmp22.cabinetMode, 'compact');
assert.ok(cmp22.outerW < 100 && cmp22.outerD < 95, `Compact 2x2 should be tightly sized (got ${cmp22.outerW}x${cmp22.outerD})`);
assert.ok(cmp22.storageEfficiencyPct >= 75, `Compact 2x2 storage efficiency should be >= 75% (got ${cmp22.storageEfficiencyPct}%)`);
assert.equal(cmp22.handleSize, 'standard', 'Compact 2x2 4U fits halved 35x15 mm standard handle!');
assertClose(cmp22.openingW - cmp22.trayW, 2 * cmp22.slideClearance, 0.01, 'Compact sliding clearance X');

const cmp11 = calculateDrawerCabinetSpec({ cabinetMode: 'compact', innerGx: 1, innerGy: 1, innerBinU: 3, allowBinLip: true });
assert.equal(cmp11.handleSize, 'standard', 'Compact 1x1 now also fits halved 35x15 mm standard handle!');

verifyMesh('Compact Housing 2x2 (4U, 4-side rim)', generateDrawerHousing({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4, topGrid: true }), { x: cmp22.outerW, y: cmp22.outerD, z: cmp22.totalHousingH });
verifyMesh('Compact Housing 2x2 (4U, flat roof)', generateDrawerHousing({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4, topGrid: false }), { x: cmp22.outerW, y: cmp22.outerD, z: cmp22.H });
verifyMesh('Compact Housing 1x1 (3U, 4-side rim)', generateDrawerHousing({ cabinetMode: 'compact', innerGx: 1, innerGy: 1, innerBinU: 3, topGrid: true }), { x: cmp11.outerW, y: cmp11.outerD, z: cmp11.totalHousingH });
verifyMesh('Compact Housing 3x2 (6U, 4-side rim)', generateDrawerHousing({ cabinetMode: 'compact', innerGx: 3, innerGy: 2, innerBinU: 6, topGrid: true }), {});
verifyMesh('Compact Tray 2x2 M2 holes (low wall)', generateDrawerTray({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4, wallStyle: 'low', handleStyle: 'apothecary', mountStyle: 'screws' }), { x: cmp22.trayW, y: cmp22.trayD, z: cmp22.frontH });
verifyMesh('Compact Tray 2x2 M2 holes (full wall)', generateDrawerTray({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4, wallStyle: 'full', handleStyle: 'apothecary', mountStyle: 'screws' }), { x: cmp22.trayW, y: cmp22.trayD, z: cmp22.frontH });
verifyMesh('Compact Tray 1x1 M2 holes (3U)', generateDrawerTray({ cabinetMode: 'compact', innerGx: 1, innerGy: 1, innerBinU: 3, wallStyle: 'low', handleStyle: 'apothecary', mountStyle: 'screws' }), { x: cmp11.trayW, y: cmp11.trayD, z: cmp11.frontH });
verifyMesh('Compact Tray 2x2 glue front (low)', generateDrawerTray({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4, wallStyle: 'low', handleStyle: 'apothecary', mountStyle: 'glue' }), { x: cmp22.trayW, y: cmp22.trayD, z: cmp22.frontH });
verifyMesh('Compact Tray 2x2 flush notch (low)', generateDrawerTray({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4, wallStyle: 'low', handleStyle: 'notch' }), { x: cmp22.trayW, y: cmp22.trayD, z: cmp22.frontH });

console.log('\n--- Apothecary Drawer System: Gridfinity-Aligned Cabinet ---');
const cab22 = calculateDrawerCabinetSpec({ cabinetMode: 'gridfinity', innerGx: 2, innerGy: 2, innerBinU: 4, allowBinLip: true });
assert.equal(cab22.outerGx, 3);
assert.equal(cab22.outerGy, 3);
assertClose(cab22.outerW, 125.5, 0.01, 'Cabinet 3x3 outerW');
assertClose(cab22.openingW - cab22.trayW, 2 * cab22.slideClearance, 0.01, 'Sliding clearance X');
assert.ok(cab22.openingH >= cab22.trayFloor + 4 * 7 + SPEC.LIP_TOTAL_H + 1.5, 'Sufficient headroom for 4U bin with lip');

verifyMesh('GF Housing 3x3 (inner 2x2, 4U, topGrid)', generateDrawerHousing({ cabinetMode: 'gridfinity', innerGx: 2, innerGy: 2, innerBinU: 4, topGrid: true, magnets: 'corners' }), { x: 125.5, y: 125.5, z: cab22.totalHousingH });
verifyMesh('GF Housing 2x2 (inner 1x1, 3U, flat roof)', generateDrawerHousing({ cabinetMode: 'gridfinity', innerGx: 1, innerGy: 1, innerBinU: 3, topGrid: false, magnets: 'all', screwHoles: true }), { x: 83.5, y: 83.5 });
verifyMesh('GF Housing 4x3 (inner 3x2, 6U, magnets)', generateDrawerHousing({ cabinetMode: 'gridfinity', innerGx: 3, innerGy: 2, innerBinU: 6, topGrid: true, magnets: 'all' }), { x: 167.5, y: 125.5 });
verifyMesh('GF Tray 2x2 M2 screw holes (low wall)', generateDrawerTray({ cabinetMode: 'gridfinity', innerGx: 2, innerGy: 2, innerBinU: 4, wallStyle: 'low', handleStyle: 'apothecary', mountStyle: 'screws' }), { x: cab22.trayW, y: cab22.trayD, z: cab22.frontH });
verifyMesh('GF Tray 2x2 flush notch (full wall)', generateDrawerTray({ cabinetMode: 'gridfinity', innerGx: 2, innerGy: 2, innerBinU: 4, wallStyle: 'full', handleStyle: 'notch' }), { x: cab22.trayW, y: cab22.trayD, z: cab22.frontH });

// Separate printable/paintable Retro Apothecary Cup Pull + Label Frame (all 3 halved sizes)!
const hStd = getApothecaryHandleSpec('standard');
const hCmp = getApothecaryHandleSpec('compact');
const hMin = getApothecaryHandleSpec('mini');
assert.equal(hStd.totalW, 35);
assert.equal(hStd.totalH, 15);
assert.equal(hStd.holeSpacing, 30);
assert.equal(hStd.windowW, 21);
assert.equal(hStd.windowH, 7);
verifyMesh('Handle Standard 35x15 (30mm cc, cup)', generateApothecaryHandle({ handleSize: 'standard' }), { x: 35.0, y: 15.0, z: hStd.plateT + hStd.cupDepth });
verifyMesh('Handle Compact 28x12 (23.6mm cc, cup)', generateApothecaryHandle({ handleSize: 'compact' }), { x: 28.0, y: 12.0, z: hCmp.plateT + hCmp.cupDepth });
verifyMesh('Handle Mini 22x10 (18mm cc, cup)', generateApothecaryHandle({ handleSize: 'mini' }), { x: 22.0, y: 10.0, z: hMin.plateT + hMin.cupDepth });

// 8. OpenSCAD & OBJ sanity
const scadBp = generateBaseplateOpenSCAD({ cols: 3, rows: 2, style: 'magnet' });
const scadBin = generateBinOpenSCAD({ binType: 'classic', gx: 2, gy: 1, heightU: 4 });
const scadHCmp = generateDrawerHousingOpenSCAD({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4 });
const scadHGF = generateDrawerHousingOpenSCAD({ cabinetMode: 'gridfinity', innerGx: 2, innerGy: 2, innerBinU: 4 });
const scadT = generateDrawerTrayOpenSCAD({ cabinetMode: 'compact', innerGx: 2, innerGy: 2, innerBinU: 4 });
const scadPull = generateApothecaryHandleOpenSCAD({ handleSize: 'standard' });
assert.ok(scadBp.includes('baseplate();'));
assert.ok(scadBin.includes('module foot()'));
assert.ok(scadHCmp.includes('stack_rim = true'));
assert.ok(scadHGF.includes('module roof_socket()'));
assert.ok(scadT.includes('module socket()'));
assert.ok(scadPull.includes('hole_cc = 30'));
const obj = generateBin({ binType: 'solid', gx: 1, gy: 1, heightU: 2 }).toOBJ('test_bin');
assert.ok(obj.includes('v ') && obj.includes('f '));

console.log('\nALL GRIDFINITY GEOMETRY & MANIFOLD TESTS PASSED!');
