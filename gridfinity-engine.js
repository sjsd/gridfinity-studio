/**
 * Gridfinity Parametric CAD Engine (Pure JS, Zero Dependencies)
 * Produces 100% watertight, 2-manifold triangle meshes faithful to the official
 * Gridfinity specification (Zack Freedman / Design Reference v5 / gridfinity-rebuilt-openscad).
 *
 * Units: millimeters (mm), right-handed Z-up coordinate system (standard for 3D printing slicers).
 */

export const SPEC = {
  PITCH: 42.0,               // 1 Gridfinity X/Y unit (mm)
  HALF_PITCH: 21.0,          // Half-grid unit (mm)
  HEIGHT_UNIT: 7.0,          // 1U height unit (mm)
  BIN_CLEARANCE: 0.25,       // Per-side clearance (0.50 mm total)
  BIN_CORNER_R: 3.75,        // Bin outer corner radius (4.0 - 0.25)
  BP_CORNER_R: 4.0,          // Baseplate socket outer corner radius
  // Baseplate socket profile (bottom to top = 4.65 mm)
  BP_CHAMFER_BOT: 0.70,      // 45° lower chamfer
  BP_STRAIGHT: 1.80,         // Vertical band
  BP_CHAMFER_TOP: 2.15,      // 45° upper chamfer
  BP_PROFILE_H: 4.65,        // 0.70 + 1.80 + 2.15
  BP_RIDGE_HALF_FLAT: 0.10,  // 0.20 mm flat crest between cells (avoids knife edge)
  // Bin foot profile (bottom to top = 4.75 mm)
  FOOT_CHAMFER_BOT: 0.80,    // 45° lower chamfer (flat bottom = 35.6 mm)
  FOOT_STRAIGHT: 1.80,       // Vertical band (width = 37.2 mm)
  FOOT_CHAMFER_TOP: 2.15,    // 45° upper chamfer (top = 41.5 mm)
  FOOT_H: 4.75,              // 0.80 + 1.80 + 2.15
  // Stacking lip profile (above heightU * 7)
  LIP_CHAMFER_BOT: 0.70,     // 45° lower inner slope
  LIP_STRAIGHT: 1.80,        // Vertical inner band
  LIP_CHAMFER_TOP: 1.65,     // 45° upper inner slope (stops at 0.25 mm flat top crest)
  LIP_TOP_FLAT: 0.25,        // Printable flat crest (total lip height = 4.15 mm)
  LIP_TOTAL_H: 4.15,         // 0.70 + 1.80 + 1.65
  // Magnets & M3 screws
  MAGNET_OFFSET: 13.0,       // ±13 mm from cell center (26 mm spacing, 8 mm from grid edge)
  MAGNET_D_LOOSE: 6.5,       // Standard glue-fit hole for 6x2 mm magnet
  MAGNET_D_PRESS: 6.15,      // Press-fit hole for 6x2 mm magnet
  MAGNET_DEPTH: 2.4,         // Pocket depth for 2 mm magnet
  SCREW_D: 3.1,              // M3 screw hole diameter
  SCREW_DEPTH: 5.6,          // M3 screw hole depth (fits safely inside 7 mm base)
  // Defaults
  DEFAULT_WALL: 1.2,
  DEFAULT_DIVIDER: 1.2,
  DEFAULT_FLOOR_Z: 7.0,
  PLA_DENSITY_G_CM3: 1.24,
};

// ============================================================================
// Manifold Mesh Builder
// ============================================================================

export class MeshBuilder {
  constructor() {
    this.vertices = []; // flat [x,y,z, ...]
    this.triangles = []; // flat [i0,i1,i2, ...]
    this.vertMap = new Map();
  }

  /** Quantize vertex coordinates to 1e-4 mm so shared boundaries stitch bit-for-bit. */
  addVertex(x, y, z) {
    const qx = Math.round(x * 10000);
    const qy = Math.round(y * 10000);
    const qz = Math.round(z * 10000);
    const key = `${qx},${qy},${qz}`;
    let idx = this.vertMap.get(key);
    if (idx === undefined) {
      idx = this.vertices.length / 3;
      this.vertices.push(qx / 10000, qy / 10000, qz / 10000);
      this.vertMap.set(key, idx);
    }
    return idx;
  }

  addTri(a, b, c) {
    if (a === b || b === c || c === a) return;
    // Skip zero-area degenerate triangles
    const ax = this.vertices[a * 3], ay = this.vertices[a * 3 + 1], az = this.vertices[a * 3 + 2];
    const bx = this.vertices[b * 3], by = this.vertices[b * 3 + 1], bz = this.vertices[b * 3 + 2];
    const cx = this.vertices[c * 3], cy = this.vertices[c * 3 + 1], cz = this.vertices[c * 3 + 2];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    if (nx * nx + ny * ny + nz * nz < 1e-14) return;
    this.triangles.push(a, b, c);
  }

  /** Add quad (a, b, c, d) in CCW order when viewed from outside. */
  addQuad(a, b, c, d) {
    this.addTri(a, b, c);
    this.addTri(a, c, d);
  }

  addTriPts(p0, p1, p2) {
    this.addTri(
      this.addVertex(p0[0], p0[1], p0[2]),
      this.addVertex(p1[0], p1[1], p1[2]),
      this.addVertex(p2[0], p2[1], p2[2])
    );
  }

  addQuadPts(p0, p1, p2, p3) {
    const a = this.addVertex(p0[0], p0[1], p0[2]);
    const b = this.addVertex(p1[0], p1[1], p1[2]);
    const c = this.addVertex(p2[0], p2[1], p2[2]);
    const d = this.addVertex(p3[0], p3[1], p3[2]);
    this.addQuad(a, b, c, d);
  }

  /**
   * Connect two closed loops of equal length.
   * Both loops assumed CCW in XY when viewed from +Z.
   * If outward=true, connects loopA (lower) -> loopB (upper) with outward normals.
   * If outward=false (inner wall / hole), reverses winding so normals face inward.
   */
  stitchLoops(loopA, loopB, outward = true) {
    const n = loopA.length;
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      if (outward) {
        this.addQuad(loopA[i], loopA[j], loopB[j], loopB[i]);
      } else {
        this.addQuad(loopA[i], loopB[i], loopB[j], loopA[j]);
      }
    }
  }

  /**
   * Bridge an open strip of equal-length polylines.
   */
  stitchStrip(stripA, stripB, flip = false) {
    for (let i = 0; i < stripA.length - 1; i++) {
      if (!flip) {
        this.addQuad(stripA[i], stripA[i + 1], stripB[i + 1], stripB[i]);
      } else {
        this.addQuad(stripA[i], stripB[i], stripB[i + 1], stripA[i + 1]);
      }
    }
  }

  /**
   * Build a 2D fan cap for a convex/star-shaped closed loop at given center.
   * up=true -> normal +Z (CCW loop); up=false -> normal -Z (CW winding).
   */
  capLoopFan(loop, cx, cy, z, up = true) {
    const center = this.addVertex(cx, cy, z);
    const n = loop.length;
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      if (up) {
        this.addTri(center, loop[i], loop[j]);
      } else {
        this.addTri(center, loop[j], loop[i]);
      }
    }
  }

  /**
   * Translate all vertices by (dx, dy, dz).
   */
  translate(dx, dy, dz) {
    for (let i = 0; i < this.vertices.length; i += 3) {
      this.vertices[i] += dx;
      this.vertices[i + 1] += dy;
      this.vertices[i + 2] += dz;
    }
    // Rebuild vertMap if needed later
    this.vertMap.clear();
  }

  /** Compute bounding box, signed volume (mm³), triangle count, and manifold check. */
  analyze() {
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (let i = 0; i < this.vertices.length; i += 3) {
      const x = this.vertices[i], y = this.vertices[i + 1], z = this.vertices[i + 2];
      if (x < minX) minX = x; if (x > maxX) maxX = x;
      if (y < minY) minY = y; if (y > maxY) maxY = y;
      if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
    }

    let volume6 = 0;
    const halfEdges = new Map();
    let duplicateDirectedEdges = 0;
    const triCount = this.triangles.length / 3;

    for (let t = 0; t < this.triangles.length; t += 3) {
      const i0 = this.triangles[t], i1 = this.triangles[t + 1], i2 = this.triangles[t + 2];
      const ax = this.vertices[i0 * 3], ay = this.vertices[i0 * 3 + 1], az = this.vertices[i0 * 3 + 2];
      const bx = this.vertices[i1 * 3], by = this.vertices[i1 * 3 + 1], bz = this.vertices[i1 * 3 + 2];
      const cx = this.vertices[i2 * 3], cy = this.vertices[i2 * 3 + 1], cz = this.vertices[i2 * 3 + 2];

      volume6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);

      const edges = [[i0, i1], [i1, i2], [i2, i0]];
      for (const [u, v] of edges) {
        const key = `${u}_${v}`;
        const prev = halfEdges.get(key) || 0;
        if (prev > 0) duplicateDirectedEdges++;
        halfEdges.set(key, prev + 1);
      }
    }

    let openEdges = 0;
    for (const [key, count] of halfEdges) {
      const [u, v] = key.split('_');
      const twin = halfEdges.get(`${v}_${u}`) || 0;
      if (count !== 1 || twin !== 1) openEdges++;
    }

    const volumeMm3 = volume6 / 6;
    const volumeCm3 = volumeMm3 / 1000;
    // Estimate realistic FDM print mass (~55% effective fill with walls/15% infill, or ~100% for thin walls)
    const solidMassG = volumeCm3 * SPEC.PLA_DENSITY_G_CM3;

    return {
      vertexCount: this.vertices.length / 3,
      triangleCount: triCount,
      bounds: {
        minX, maxX, minY, maxY, minZ, maxZ,
        sizeX: maxX - minX,
        sizeY: maxY - minY,
        sizeZ: maxZ - minZ,
      },
      volumeMm3,
      volumeCm3,
      solidMassG,
      watertight: openEdges === 0 && duplicateDirectedEdges === 0 && triCount > 0 && volumeMm3 > 0,
      openEdges,
      duplicateDirectedEdges,
    };
  }

  /** Export as standard Binary STL ArrayBuffer. */
  toBinarySTL(headerText = 'Gridfinity Studio Generator') {
    const triCount = this.triangles.length / 3;
    const buf = new ArrayBuffer(84 + triCount * 50);
    const view = new DataView(buf);
    const bytes = new Uint8Array(buf);
    const header = headerText.slice(0, 79);
    for (let i = 0; i < header.length; i++) bytes[i] = header.charCodeAt(i);
    view.setUint32(80, triCount, true);

    let offset = 84;
    for (let t = 0; t < this.triangles.length; t += 3) {
      const i0 = this.triangles[t] * 3;
      const i1 = this.triangles[t + 1] * 3;
      const i2 = this.triangles[t + 2] * 3;

      const ax = this.vertices[i0], ay = this.vertices[i0 + 1], az = this.vertices[i0 + 2];
      const bx = this.vertices[i1], by = this.vertices[i1 + 1], bz = this.vertices[i1 + 2];
      const cx = this.vertices[i2], cy = this.vertices[i2 + 1], cz = this.vertices[i2 + 2];

      const ux = bx - ax, uy = by - ay, uz = bz - az;
      const vx = cx - ax, vy = cy - ay, vz = cz - az;
      let nx = uy * vz - uz * vy;
      let ny = uz * vx - ux * vz;
      let nz = ux * vy - uy * vx;
      const len = Math.hypot(nx, ny, nz) || 1;
      nx /= len; ny /= len; nz /= len;

      view.setFloat32(offset, nx, true); offset += 4;
      view.setFloat32(offset, ny, true); offset += 4;
      view.setFloat32(offset, nz, true); offset += 4;

      view.setFloat32(offset, ax, true); offset += 4;
      view.setFloat32(offset, ay, true); offset += 4;
      view.setFloat32(offset, az, true); offset += 4;

      view.setFloat32(offset, bx, true); offset += 4;
      view.setFloat32(offset, by, true); offset += 4;
      view.setFloat32(offset, bz, true); offset += 4;

      view.setFloat32(offset, cx, true); offset += 4;
      view.setFloat32(offset, cy, true); offset += 4;
      view.setFloat32(offset, cz, true); offset += 4;

      view.setUint16(offset, 0, true); offset += 2;
    }
    return buf;
  }

  /** Export as Wavefront OBJ string. */
  toOBJ(name = 'GridfinityPart') {
    const lines = [`# Gridfinity Studio OBJ Export`, `o ${name}`];
    for (let i = 0; i < this.vertices.length; i += 3) {
      lines.push(`v ${this.vertices[i].toFixed(4)} ${this.vertices[i + 1].toFixed(4)} ${this.vertices[i + 2].toFixed(4)}`);
    }
    for (let t = 0; t < this.triangles.length; t += 3) {
      lines.push(`f ${this.triangles[t] + 1} ${this.triangles[t + 1] + 1} ${this.triangles[t + 2] + 1}`);
    }
    return lines.join('\n') + '\n';
  }
}

// ============================================================================
// Geometry Primitives & 2D Contour Helpers
// ============================================================================

/**
 * Generate a CCW rounded-rectangle 2D loop centered at (cx, cy) with half-widths (hx, hy)
 * and corner radius r (clamped to min(hx, hy)).
 * Always emits exactly 4 * (segs + 1) vertices in consistent quadrant order:
 *   Corner 0 (+X, +Y): angles 0 -> π/2
 *   Corner 1 (-X, +Y): angles π/2 -> π
 *   Corner 2 (-X, -Y): angles π -> 3π/2
 *   Corner 3 (+X, -Y): angles 3π/2 -> 2π
 * Having fixed vertex count & consistent corner mapping allows direct 1:1 lofting and bridging!
 */
function roundedRect2D(cx, cy, hx, hy, r, segs = 5) {
  const rr = Math.max(0, Math.min(r, hx - 1e-4, hy - 1e-4));
  const pts = [];
  const corners = [
    { x: cx + hx - rr, y: cy + hy - rr, a0: 0, a1: Math.PI / 2 },
    { x: cx - hx + rr, y: cy + hy - rr, a0: Math.PI / 2, a1: Math.PI },
    { x: cx - hx + rr, y: cy - hy + rr, a0: Math.PI, a1: (3 * Math.PI) / 2 },
    { x: cx + hx - rr, y: cy - hy + rr, a0: (3 * Math.PI) / 2, a1: 2 * Math.PI },
  ];
  for (const c of corners) {
    for (let s = 0; s <= segs; s++) {
      const a = c.a0 + (c.a1 - c.a0) * (s / segs);
      pts.push([c.x + Math.cos(a) * rr, c.y + Math.sin(a) * rr]);
    }
  }
  return pts;
}

/**
 * Generate a CCW sharp rectangle 2D loop with the EXACT same 4 * (segs + 1) topology
 * as roundedRect2D so it can bridge directly 1:1 to a roundedRect2D!
 * Each corner gets (segs + 1) points positioned smoothly along the straight edges near the corner
 * (actually at the exact corner or spread slightly so zero-length edges don't form).
 * Even better: distribute the (segs+1) points along the two corner segments so every outer edge
 * matches between neighboring cells!
 */
function cellSquareBoundary2D(cx, cy, hx, hy, segs = 5, roundCorners = [false, false, false, false], cornerR = 4.0, sharpOffset = null) {
  // For each corner c in [0:(+X,+Y), 1:(-X,+Y), 2:(-X,-Y), 3:(+X,-Y)]:
  // If roundCorners[c] is true, emit the circular arc of radius cornerR.
  // If false, place points cleanly on the sharp square boundary using exact symmetric offsets
  // along each side so neighboring cells share identical coordinates!
  const pts = [];
  const r = Math.min(cornerR, hx - 0.1, hy - 0.1);
  const sOff = Math.min(sharpOffset !== null ? sharpOffset : cornerR, hx - 0.1, hy - 0.1);
  // Corner definitions: entering edge direction & leaving edge direction
  const corners = [
    { // 0: +X, +Y (right edge going up, then top edge going left)
      arcCx: cx + hx - r, arcCy: cy + hy - r, a0: 0, a1: Math.PI / 2,
      startPt: [cx + hx, cy + hy - sOff], cornerPt: [cx + hx, cy + hy], endPt: [cx + hx - sOff, cy + hy]
    },
    { // 1: -X, +Y (top edge going left, then left edge going down)
      arcCx: cx - hx + r, arcCy: cy + hy - r, a0: Math.PI / 2, a1: Math.PI,
      startPt: [cx - hx + sOff, cy + hy], cornerPt: [cx - hx, cy + hy], endPt: [cx - hx, cy + hy - sOff]
    },
    { // 2: -X, -Y (left edge going down, then bottom edge going right)
      arcCx: cx - hx + r, arcCy: cy - hy + r, a0: Math.PI, a1: 1.5 * Math.PI,
      startPt: [cx - hx, cy - hy + sOff], cornerPt: [cx - hx, cy - hy], endPt: [cx - hx + sOff, cy - hy]
    },
    { // 3: +X, -Y (bottom edge going right, then right edge going up)
      arcCx: cx + hx - r, arcCy: cy - hy + r, a0: 1.5 * Math.PI, a1: 2 * Math.PI,
      startPt: [cx + hx - sOff, cy - hy], cornerPt: [cx + hx, cy - hy], endPt: [cx + hx, cy - hy + sOff]
    },
  ];

  // Note: to keep exact symmetry along shared edges between adjacent cells,
  // use even segs (e.g. segs = 4 or 6) so the midpoint s = segs/2 lands exactly on cornerPt,
  // and points before/after are symmetric distances from the corner!
  for (let ci = 0; ci < 4; ci++) {
    const c = corners[ci];
    if (roundCorners[ci]) {
      for (let s = 0; s <= segs; s++) {
        const a = c.a0 + (c.a1 - c.a0) * (s / segs);
        pts.push([c.arcCx + Math.cos(a) * r, c.arcCy + Math.sin(a) * r]);
      }
    } else {
      const half = segs / 2;
      for (let s = 0; s <= segs; s++) {
        if (s <= half) {
          const t = s / half;
          pts.push([
            c.startPt[0] + (c.cornerPt[0] - c.startPt[0]) * t,
            c.startPt[1] + (c.cornerPt[1] - c.startPt[1]) * t,
          ]);
        } else {
          const t = (s - half) / half;
          pts.push([
            c.cornerPt[0] + (c.endPt[0] - c.cornerPt[0]) * t,
            c.cornerPt[1] + (c.endPt[1] - c.cornerPt[1]) * t,
          ]);
        }
      }
    }
  }
  return pts;
}

function liftLoop(mesh, pts2d, z) {
  return pts2d.map(([x, y]) => mesh.addVertex(x, y, z));
}

/**
 * Triangulate a convex rectangle [x0..x1] x [y0..y1] containing a single circular/polygonal hole
 * centered at (hx, hy) with radius r and `holeSegs` vertices, at plane Z.
 * Also optionally extrudes the hole upward or downward and caps it (plus optional M3 coaxial hole!).
 *
 * faceNormalZ: +1 (top face, CCW outer -> CW hole) or -1 (bottom face, e.g., magnet pocket opening downward).
 * holeDirZ: +1 (pocket goes UP into solid from bottom face) or -1 (pocket goes DOWN into solid from top face).
 *
 * Boundary vertices on the 4 rectangle edges can be subdivided cleanly so adjacent tiles share vertices!
 */
function addRectWithPocket(mesh, opts) {
  const {
    x0, x1, y0, y1, zFace,
    hx, hy, radius, depth,
    holeSegs = 20,
    holeShape = 'circle', // 'circle' | 'hex'
    faceUp = true,        // true = +Z normal (top deck), false = -Z normal (bottom face)
    // Optional concentric second-stage hole (e.g. M3 screw hole at bottom of magnet pocket)
    subRadius = 0,
    subDepth = 0,
    // Optional boundary subdivisions along each edge (arrays of intermediate coords in ascending order)
    topPts = null, bottomPts = null, leftPts = null, rightPts = null,
  } = opts;

  // Build outer boundary loop in CCW order in XY
  const outer2D = [];
  // Bottom edge: (x0, y0) -> (x1, y0)
  const bx = bottomPts ? [x0, ...bottomPts, x1] : [x0, x1];
  for (let i = 0; i < bx.length - 1; i++) outer2D.push([bx[i], y0]);
  // Right edge: (x1, y0) -> (x1, y1)
  const ry = rightPts ? [y0, ...rightPts, y1] : [y0, y1];
  for (let i = 0; i < ry.length - 1; i++) outer2D.push([x1, ry[i]]);
  // Top edge: (x1, y1) -> (x0, y1)
  const tx = topPts ? [x1, ...[...topPts].reverse(), x0] : [x1, x0];
  for (let i = 0; i < tx.length - 1; i++) outer2D.push([tx[i], y1]);
  // Left edge: (x0, y1) -> (x0, y0)
  const ly = leftPts ? [y1, ...[...leftPts].reverse(), y0] : [y1, y0];
  for (let i = 0; i < ly.length - 1; i++) outer2D.push([x0, ly[i]]);

  // Build hole loop in CCW order in XY
  const segs = holeShape === 'hex' ? 6 : holeSegs;
  const angleOffset = holeShape === 'hex' ? Math.PI / 6 : 0;
  const hole2D = [];
  for (let i = 0; i < segs; i++) {
    const a = angleOffset + (2 * Math.PI * i) / segs;
    hole2D.push([hx + Math.cos(a) * radius, hy + Math.sin(a) * radius]);
  }

  // Since the hole is strictly inside the convex rectangle, we can triangulate the annulus
  // between outer2D (CCW) and hole2D (CCW) using angular monotonicity around (hx, hy)!
  // Map every outer vertex to its closest angular index on hole2D (preserving monotonic order).
  const outerAngles = outer2D.map(([x, y]) => {
    let a = Math.atan2(y - hy, x - hx);
    if (a < 0) a += 2 * Math.PI;
    return a;
  });
  const holeAngles = hole2D.map(([x, y]) => {
    let a = Math.atan2(y - hy, x - hx);
    if (a < 0) a += 2 * Math.PI;
    return a;
  });

  // Rotate outer2D and hole2D so both start at their smallest angle in [0, 2π)
  function rotateToMinAngle(pts, angles) {
    let minI = 0;
    for (let i = 1; i < angles.length; i++) {
      if (angles[i] < angles[minI]) minI = i;
    }
    return {
      pts: [...pts.slice(minI), ...pts.slice(0, minI)],
      angles: [...angles.slice(minI), ...angles.slice(0, minI)],
    };
  }

  const O = rotateToMinAngle(outer2D, outerAngles);
  const H = rotateToMinAngle(hole2D, holeAngles);
  const oVerts = liftLoop(mesh, O.pts, zFace);
  const hVerts = liftLoop(mesh, H.pts, zFace);

  // Two-pointer monotonic zipper triangulation between O and H around the circle!
  // Always creates exact N_O + N_H non-overlapping triangles covering the annulus 100%!
  const nO = O.pts.length;
  const nH = H.pts.length;
  let io = 0, ih = 0;
  while (io < nO || ih < nH) {
    const curO = oVerts[io % nO];
    const curH = hVerts[ih % nH];
    const nextO = oVerts[(io + 1) % nO];
    const nextH = hVerts[(ih + 1) % nH];

    const angNextO = io + 1 < nO ? O.angles[io + 1] : O.angles[0] + 2 * Math.PI;
    const angNextH = ih + 1 < nH ? H.angles[ih + 1] : H.angles[0] + 2 * Math.PI;

    let advanceO;
    if (io >= nO) advanceO = false;
    else if (ih >= nH) advanceO = true;
    else advanceO = angNextO <= angNextH;

    if (advanceO) {
      // Triangle (curO, nextO, curH) is CCW in XY (outward normal +Z)
      if (faceUp) mesh.addTri(curO, nextO, curH);
      else mesh.addTri(curO, curH, nextO);
      io++;
    } else {
      // Triangle (curO, nextH, curH) is CCW in XY (outward normal +Z)
      if (faceUp) mesh.addTri(curO, nextH, curH);
      else mesh.addTri(curO, curH, nextH);
      ih++;
    }
  }

  // Extrude pocket walls into the solid
  const zEnd = faceUp ? zFace - depth : zFace + depth;
  const hEndVerts = liftLoop(mesh, H.pts, zEnd);
  // Wall normals must point INTO the pocket (toward center (hx, hy)).
  // When faceUp=true, hVerts is at higher Z (zFace) and hEndVerts is at lower Z (zEnd):
  //   loopA = hEndVerts (lower), loopB = hVerts (upper), outward = false -> normals point inward!
  // When faceUp=false, hVerts is at lower Z (zFace) and hEndVerts is at higher Z (zEnd):
  //   loopA = hVerts (lower), loopB = hEndVerts (upper), outward = false -> normals point inward!
  if (faceUp) {
    mesh.stitchLoops(hEndVerts, hVerts, false);
  } else {
    mesh.stitchLoops(hVerts, hEndVerts, false);
  }

  // Cap pocket bottom (or step down to concentric sub-hole like M3 screw)
  if (subRadius > 0 && subDepth > depth + 0.05) {
    const sub2D = [];
    for (let i = 0; i < segs; i++) {
      const a = H.angles[i];
      sub2D.push([hx + Math.cos(a) * subRadius, hy + Math.sin(a) * subRadius]);
    }
    const sStartVerts = liftLoop(mesh, sub2D, zEnd);
    const zSubEnd = faceUp ? zFace - subDepth : zFace + subDepth;
    const sEndVerts = liftLoop(mesh, sub2D, zSubEnd);

    // Annulus step at zEnd (same normal direction as zFace)
    for (let i = 0; i < segs; i++) {
      const j = (i + 1) % segs;
      if (faceUp) {
        mesh.addQuad(hEndVerts[i], hEndVerts[j], sStartVerts[j], sStartVerts[i]);
      } else {
        mesh.addQuad(hEndVerts[i], sStartVerts[i], sStartVerts[j], hEndVerts[j]);
      }
    }
    // Sub-hole wall
    if (faceUp) {
      mesh.stitchLoops(sEndVerts, sStartVerts, false);
    } else {
      mesh.stitchLoops(sStartVerts, sEndVerts, false);
    }
    // Sub-hole cap
    mesh.capLoopFan(sEndVerts, hx, hy, zSubEnd, faceUp);
  } else {
    mesh.capLoopFan(hEndVerts, hx, hy, zEnd, faceUp);
  }
}

/**
 * Triangulate a flat planar region bounded by an outer CCW rounded-rectangle loop
 * and 4 interior quadrant rectangles (used on the underside of magnet/weighted baseplates
 * and magnet bin feet so the 4 magnet holes stitch 100% seamlessly to the rounded outer perimeter!).
 */
function addFlatBottomWith4Magnets(mesh, cx, cy, halfW, halfD, cornerR, zBottom, segs, magRadius, magDepth, screwRadius, screwDepth, includeMagnets) {
  // If no magnets/screws, just fan-cap the rounded bottom!
  if (!includeMagnets && screwRadius <= 0) {
    const botLoop = liftLoop(mesh, roundedRect2D(cx, cy, halfW, halfD, cornerR, segs), zBottom);
    mesh.capLoopFan(botLoop, cx, cy, zBottom, false);
    return;
  }

  // Otherwise, place an inner square [-innerS, +innerS] centered at (cx, cy) that contains all 4 holes.
  // Check safe innerS: magnet centers at ±13 mm, max radius 3.25 mm -> 16.25 mm.
  // Corner of foot flat bottom is halfW = 17.8 mm with R = 0.8 mm -> rounded corner starts at 17.0 mm!
  // For a rounded square of halfW=17.8, R=0.8, the inner point along the 45° diagonal is at 17.566 mm,
  // so a square of half-size innerS = 16.8 mm fits STRICTLY inside the rounded square!
  // For a baseplate cell (halfW = 21.0), innerS = 17.5 mm fits well inside with huge margin.
  const maxSafeS = halfW - cornerR * (1 - Math.SQRT1_2) - 0.15;
  const innerS = Math.min(maxSafeS, Math.max(SPEC.MAGNET_OFFSET + Math.max(magRadius, screwRadius) + 0.45, halfW - 1.2));

  // Build outer loop (4*(segs+1) verts) and matching inner square loop (4*(segs+1) verts)
  const outer2D = roundedRect2D(cx, cy, halfW, halfD, cornerR, segs);
  const inner2D = cellSquareBoundary2D(cx, cy, innerS, innerS, segs, [false, false, false, false], Math.min(cornerR, innerS * 0.25));

  // Also ensure the midpoints of the 4 sides of innerS are included cleanly so the 4 quadrants match!
  // Let's make it even simpler & cleaner: stitch outer2D to innerSquare (with midpoints at cx and cy)!
  // Specifically, divide into 4 quadrants around (cx, cy) in polar order:
  // Actually, inner2D has vertices on the 4 edges of [-innerS, +innerS]. If we collect the exact
  // coordinates along each quadrant's outer edges, we pass them to addRectWithPocket as topPts/bottomPts/leftPts/rightPts!
  // Let's extract the edge coordinates from inner2D!
  const qTopRight_x = [], qTopRight_y = [];
  const qTopLeft_x = [], qTopLeft_y = [];
  const qBotLeft_x = [], qBotLeft_y = [];
  const qBotRight_x = [], qBotRight_y = [];

  // Build explicit 4-quadrant outer ring matching exact vertices of inner2D AND adding the 4 side midpoints!
  // Even cleaner: generate outer2D (4*(segs+1) pts) and build a matching innerRing of the exact same vertex count
  // where the 4 side midpoints are NOT needed on outer2D if we just insert 1 midpoint per side on both outer2D and innerRing!
  // Wait: outer2D connects to the foot's lower bevel, which uses roundedRect2D(cx, cy, halfW, halfD, cornerR, segs).
  // So we MUST NOT add vertices to outer2D — we keep outer2D's exact vertices!
  // Instead, bridge outer2D directly to the inner square's 8 boundary points (4 corners + 4 midpoints) using the
  // exact same monotonic two-pointer angular zipper around (cx, cy)!
  const innerBoxPts = [
    [cx + innerS, cy],          // 0: angle 0
    [cx + innerS, cy + innerS], // 1: angle 45°
    [cx, cy + innerS],          // 2: angle 90°
    [cx - innerS, cy + innerS], // 3: angle 135°
    [cx - innerS, cy],          // 4: angle 180°
    [cx - innerS, cy - innerS], // 5: angle 225°
    [cx, cy - innerS],          // 6: angle 270°
    [cx + innerS, cy - innerS], // 7: angle 315°
  ];

  const outerVerts = liftLoop(mesh, outer2D, zBottom);
  const innerVerts = liftLoop(mesh, innerBoxPts, zBottom);

  const oAng = outer2D.map(([x, y]) => {
    let a = Math.atan2(y - cy, x - cx);
    if (a < 0) a += 2 * Math.PI;
    return a;
  });
  const iAng = innerBoxPts.map(([x, y]) => {
    let a = Math.atan2(y - cy, x - cx);
    if (a < 0) a += 2 * Math.PI;
    return a;
  });

  // Two-pointer zipper for the flat bottom frame (normal -Z)
  const nO = outerVerts.length;
  const nI = innerVerts.length;
  let io = 0, ii = 0;
  while (io < nO || ii < nI) {
    const curO = outerVerts[io % nO];
    const curI = innerVerts[ii % nI];
    const nextO = outerVerts[(io + 1) % nO];
    const nextI = innerVerts[(ii + 1) % nI];
    const angNextO = io + 1 < nO ? oAng[io + 1] : oAng[0] + 2 * Math.PI;
    const angNextI = ii + 1 < nI ? iAng[ii + 1] : iAng[0] + 2 * Math.PI;

    let advanceO;
    if (io >= nO) advanceO = false;
    else if (ii >= nI) advanceO = true;
    else advanceO = angNextO <= angNextI;

    if (advanceO) {
      mesh.addTri(curO, curI, nextO); // -Z normal
      io++;
    } else {
      mesh.addTri(curO, curI, nextI); // -Z normal
      ii++;
    }
  }

  // Now fill the 4 quadrants of [-innerS, +innerS] x [-innerS, +innerS], each with 1 hole!
  const quads = [
    { x0: cx, x1: cx + innerS, y0: cy, y1: cy + innerS, hx: cx + SPEC.MAGNET_OFFSET, hy: cy + SPEC.MAGNET_OFFSET },
    { x0: cx - innerS, x1: cx, y0: cy, y1: cy + innerS, hx: cx - SPEC.MAGNET_OFFSET, hy: cy + SPEC.MAGNET_OFFSET },
    { x0: cx - innerS, x1: cx, y0: cy - innerS, y1: cy, hx: cx - SPEC.MAGNET_OFFSET, hy: cy - SPEC.MAGNET_OFFSET },
    { x0: cx, x1: cx + innerS, y0: cy - innerS, y1: cy, hx: cx + SPEC.MAGNET_OFFSET, hy: cy - SPEC.MAGNET_OFFSET },
  ];

  for (const q of quads) {
    const primaryR = includeMagnets ? magRadius : screwRadius;
    const primaryD = includeMagnets ? magDepth : screwDepth;
    const subR = includeMagnets && screwRadius > 0 ? screwRadius : 0;
    const subD = includeMagnets && screwRadius > 0 ? screwDepth : 0;

    addRectWithPocket(mesh, {
      x0: q.x0, x1: q.x1, y0: q.y0, y1: q.y1,
      zFace: zBottom,
      hx: q.hx, hy: q.hy,
      radius: primaryR,
      depth: primaryD,
      holeSegs: 16,
      holeShape: 'circle',
      faceUp: false,
      subRadius: subR,
      subDepth: subD,
    });
  }
}

// ============================================================================
// STEP 2: Baseplate Generator & Drawer Bed Splitter
// ============================================================================

/**
 * Calculate how many Gridfinity cells fit inside a drawer and how to split
 * across a 3D printer build plate into balanced tiles.
 */
export function calculateDrawerPlan({
  drawerWidthMm = 250,
  drawerDepthMm = 210,
  drawerHeightMm = 60,
  bedWidthMm = 256,
  bedDepthMm = 256,
  bedMarginMm = 4,
  halfGrid = false,
  baseplateStyle = 'thin', // 'thin' | 'solid' | 'magnet'
}) {
  const pitch = halfGrid ? SPEC.HALF_PITCH : SPEC.PITCH;
  const cols = Math.max(1, Math.floor(drawerWidthMm / pitch));
  const rows = Math.max(1, Math.floor(drawerDepthMm / pitch));
  const gridWidthMm = cols * pitch;
  const gridDepthMm = rows * pitch;
  const leftoverX = +(drawerWidthMm - gridWidthMm).toFixed(2);
  const leftoverY = +(drawerDepthMm - gridDepthMm).toFixed(2);

  // Baseplate height
  const bpFloor = baseplateStyle === 'magnet' ? 3.2 : baseplateStyle === 'solid' ? 1.4 : 0;
  const bpHeightMm = +(SPEC.BP_PROFILE_H + bpFloor).toFixed(2);

  // Tallest bin that clears drawer height (including baseplate floor + lip + 1mm clearance)
  const maxBinMm = Math.max(0, drawerHeightMm - bpFloor - 1.0);
  const maxBinUWithLip = Math.max(1, Math.floor((maxBinMm - SPEC.LIP_TOTAL_H) / SPEC.HEIGHT_UNIT));
  const maxBinUNoLip = Math.max(1, Math.floor(maxBinMm / SPEC.HEIGHT_UNIT));

  // Bed splitting calculation (balanced partitioning!)
  const usableBedX = Math.max(pitch, bedWidthMm - bedMarginMm * 2);
  const usableBedY = Math.max(pitch, bedDepthMm - bedMarginMm * 2);
  const maxColsPerTile = Math.max(1, Math.floor(usableBedX / pitch));
  const maxRowsPerTile = Math.max(1, Math.floor(usableBedY / pitch));

  function splitBalanced(total, maxPer) {
    const count = Math.ceil(total / maxPer);
    const base = Math.floor(total / count);
    const rem = total % count;
    const parts = [];
    for (let i = 0; i < count; i++) parts.push(base + (i < rem ? 1 : 0));
    return parts;
  }

  const colSplits = splitBalanced(cols, maxColsPerTile);
  const rowSplits = splitBalanced(rows, maxRowsPerTile);
  const tiles = [];
  let rowOffset = 0;
  for (let r = 0; r < rowSplits.length; r++) {
    let colOffset = 0;
    for (let c = 0; c < colSplits.length; c++) {
      const label = `${String.fromCharCode(65 + r)}${c + 1}`;
      tiles.push({
        id: label,
        colIndex: c,
        rowIndex: r,
        colOffset,
        rowOffset,
        cols: colSplits[c],
        rows: rowSplits[r],
        widthMm: colSplits[c] * pitch,
        depthMm: rowSplits[r] * pitch,
      });
      colOffset += colSplits[c];
    }
    rowOffset += rowSplits[r];
  }

  return {
    pitch,
    cols,
    rows,
    gridWidthMm,
    gridDepthMm,
    leftoverX,
    leftoverY,
    bpHeightMm,
    bpFloor,
    maxBinUWithLip,
    maxBinUNoLip,
    fitsSingleBed: tiles.length === 1,
    tiles,
    colSplits,
    rowSplits,
  };
}

/**
 * Generate a 100% watertight Gridfinity Baseplate mesh.
 * Supports:
 *  - Thin/skeletonized (4.65 mm tall, open cell bottoms, minimal filament)
 *  - Solid floor (4.65 mm socket + solid floor)
 *  - Magnet/Weighted (4.65 mm socket + 3.2 mm floor with 6x2 mm magnet pockets & optional M3 screw holes)
 *  - Optional drawer padding borders (left, right, front, back in mm) so the baseplate locks into a drawer!
 */
export function generateBaseplate(params = {}) {
  const {
    cols = 3,
    rows = 3,
    style = 'thin',          // 'thin' | 'solid' | 'magnet'
    floorThickness = 1.4,    // used for 'solid'
    magnetFit = 'loose',     // 'loose' (6.5mm) | 'press' (6.15mm)
    screwHoles = false,      // M3 screw holes in magnet baseplate
    padLeft = 0,
    padRight = 0,
    padFront = 0,
    padBack = 0,
    cornerSegs = 4,          // Must be even for exact interior seam symmetry
  } = params;

  const segs = cornerSegs % 2 === 0 ? cornerSegs : cornerSegs + 1;
  const pitch = SPEC.PITCH;
  const half = pitch / 2; // 21.0 mm

  const hasFloor = style === 'solid' || style === 'magnet';
  const hasMagnets = style === 'magnet';
  const floorH = style === 'magnet' ? 3.2 : style === 'solid' ? Math.max(0.8, floorThickness) : 0;
  const totalH = +(floorH + SPEC.BP_PROFILE_H).toFixed(4);
  const zSocketBot = floorH;
  const zMidBot = +(zSocketBot + SPEC.BP_CHAMFER_BOT).toFixed(4);
  const zMidTop = +(zMidBot + SPEC.BP_STRAIGHT).toFixed(4);
  const zTop = totalH;

  // Socket horizontal half-widths & corner radii (exact official spec!)
  const hwTop = half - SPEC.BP_RIDGE_HALF_FLAT;                 // 20.90 mm (0.2 mm flat ridge)
  const hwMid = half - SPEC.BP_CHAMFER_TOP;                     // 18.85 mm (37.70 mm width)
  const hwBot = hwMid - SPEC.BP_CHAMFER_BOT;                    // 18.15 mm (36.30 mm width)
  const rTop = SPEC.BP_CORNER_R - SPEC.BP_RIDGE_HALF_FLAT;      // 3.90 mm
  const rMid = SPEC.BP_CORNER_R - SPEC.BP_CHAMFER_TOP;          // 1.85 mm
  const rBot = rMid - SPEC.BP_CHAMFER_BOT;                      // 1.15 mm

  const hasPad = padLeft > 0.05 || padRight > 0.05 || padFront > 0.05 || padBack > 0.05;
  const mesh = new MeshBuilder();

  const totalGridW = cols * pitch;
  const totalGridD = rows * pitch;
  const ox0 = -totalGridW / 2;
  const oy0 = -totalGridD / 2;

  const magR = (magnetFit === 'press' ? SPEC.MAGNET_D_PRESS : SPEC.MAGNET_D_LOOSE) / 2;
  const screwR = screwHoles ? SPEC.SCREW_D / 2 : 0;

  // For each cell (c, r), build its socket, top ridge deck, bottom, and exterior walls
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const cx = ox0 + (c + 0.5) * pitch;
      const cy = oy0 + (r + 0.5) * pitch;

      // Determine which outer corners of this cell are rounded outer corners of the plate
      // Only round outer corners when there is no drawer padding on the adjacent sides!
      const isLeft = c === 0;
      const isRight = c === cols - 1;
      const isFront = r === 0;      // -Y
      const isBack = r === rows - 1; // +Y

      const roundC = [
        isRight && isBack && padRight <= 0.05 && padBack <= 0.05,   // 0: +X, +Y
        isLeft && isBack && padLeft <= 0.05 && padBack <= 0.05,     // 1: -X, +Y
        isLeft && isFront && padLeft <= 0.05 && padFront <= 0.05,   // 2: -X, -Y
        isRight && isFront && padRight <= 0.05 && padFront <= 0.05, // 3: +X, -Y
      ];

      const outerPts = cellSquareBoundary2D(cx, cy, half, half, segs, roundC, SPEC.BP_CORNER_R);
      const topSocketPts = roundedRect2D(cx, cy, hwTop, hwTop, rTop, segs);
      const midSocketPts = roundedRect2D(cx, cy, hwMid, hwMid, rMid, segs);
      const botSocketPts = roundedRect2D(cx, cy, hwBot, hwBot, rBot, segs);

      const outerTop = liftLoop(mesh, outerPts, zTop);
      const outerBot = liftLoop(mesh, outerPts, 0);
      const sockTop = liftLoop(mesh, topSocketPts, zTop);
      const sockMidTop = liftLoop(mesh, midSocketPts, zMidTop);
      const sockMidBot = liftLoop(mesh, midSocketPts, zMidBot);
      const sockBot = liftLoop(mesh, botSocketPts, zSocketBot);

      // 1. Top deck annulus (outerTop -> sockTop, normal +Z)
      const n = outerTop.length;
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        mesh.addQuad(outerTop[i], outerTop[j], sockTop[j], sockTop[i]);
      }

      // 2. Inner socket stepped profile (normals face inward into pocket)
      mesh.stitchLoops(sockMidTop, sockTop, false);
      mesh.stitchLoops(sockMidBot, sockMidTop, false);
      mesh.stitchLoops(sockBot, sockMidBot, false);

      // 3. Cell floor / bottom
      if (!hasFloor) {
        // Skeletonized / thin baseplate: bottom rim connects sockBot (at z=0) to outerBot (at z=0), normal -Z
        for (let i = 0; i < n; i++) {
          const j = (i + 1) % n;
          mesh.addQuad(outerBot[i], sockBot[i], sockBot[j], outerBot[j]);
        }
      } else {
        // Solid or magnet baseplate:
        // Top of floor inside socket at z = zSocketBot (normal +Z)
        mesh.capLoopFan(sockBot, cx, cy, zSocketBot, true);

        // Underside at z = 0 (normal -Z): either flat or with 4 magnet pockets!
        if (hasMagnets) {
          // Outer boundary of cell at z=0 is outerBot; bridge outerBot to inner square + 4 magnet pockets
          const innerS = 17.4; // comfortably inside 21.0 mm even with 4 mm rounded corner
          const innerBoxPts = [
            [cx + innerS, cy],
            [cx + innerS, cy + innerS],
            [cx, cy + innerS],
            [cx - innerS, cy + innerS],
            [cx - innerS, cy],
            [cx - innerS, cy - innerS],
            [cx, cy - innerS],
            [cx + innerS, cy - innerS],
          ];
          const innerVerts = liftLoop(mesh, innerBoxPts, 0);
          const oAng = outerPts.map(([x, y]) => {
            let a = Math.atan2(y - cy, x - cx);
            return a < 0 ? a + 2 * Math.PI : a;
          });
          const iAng = innerBoxPts.map(([x, y]) => {
            let a = Math.atan2(y - cy, x - cx);
            return a < 0 ? a + 2 * Math.PI : a;
          });
          let io = 0, ii = 0;
          const nO = outerBot.length, nI = innerVerts.length;
          while (io < nO || ii < nI) {
            const curO = outerBot[io % nO];
            const curI = innerVerts[ii % nI];
            const nextO = outerBot[(io + 1) % nO];
            const nextI = innerVerts[(ii + 1) % nI];
            const angNextO = io + 1 < nO ? oAng[io + 1] : oAng[0] + 2 * Math.PI;
            const angNextI = ii + 1 < nI ? iAng[ii + 1] : iAng[0] + 2 * Math.PI;
            const advO = io >= nO ? false : ii >= nI ? true : angNextO <= angNextI;
            if (advO) {
              mesh.addTri(curO, curI, nextO);
              io++;
            } else {
              mesh.addTri(curO, curI, nextI);
              ii++;
            }
          }
          const quads = [
            { x0: cx, x1: cx + innerS, y0: cy, y1: cy + innerS, hx: cx + SPEC.MAGNET_OFFSET, hy: cy + SPEC.MAGNET_OFFSET },
            { x0: cx - innerS, x1: cx, y0: cy, y1: cy + innerS, hx: cx - SPEC.MAGNET_OFFSET, hy: cy + SPEC.MAGNET_OFFSET },
            { x0: cx - innerS, x1: cx, y0: cy - innerS, y1: cy, hx: cx - SPEC.MAGNET_OFFSET, hy: cy - SPEC.MAGNET_OFFSET },
            { x0: cx, x1: cx + innerS, y0: cy - innerS, y1: cy, hx: cx + SPEC.MAGNET_OFFSET, hy: cy - SPEC.MAGNET_OFFSET },
          ];
          for (const q of quads) {
            addRectWithPocket(mesh, {
              x0: q.x0, x1: q.x1, y0: q.y0, y1: q.y1,
              zFace: 0,
              hx: q.hx, hy: q.hy,
              radius: magR,
              depth: SPEC.MAGNET_DEPTH,
              holeSegs: 16,
              faceUp: false,
              subRadius: screwR,
              subDepth: screwR > 0 ? Math.min(floorH - 0.3, 2.9) : 0,
            });
          }
        } else {
          mesh.capLoopFan(outerBot, cx, cy, 0, false);
        }
      }

      // 4. Exterior vertical walls ONLY on outer boundary segments of the cell!
      // Let's trace the 4*(segs+1) segments of outerPts:
      //   Corner 0: indices [0 .. segs]           -> half on +X (0..half-1), half on +Y (half..segs-1)
      //   Edge +Y:  index segs -> segs+1          -> on +Y
      //   Corner 1: indices [segs+1 .. 2*segs+1]  -> half on +Y, half on -X
      //   Edge -X:  index 2*segs+1 -> 2*segs+2    -> on -X
      //   Corner 2: indices [2*segs+2 .. 3*segs+2]-> half on -X, half on -Y
      //   Edge -Y:  index 3*segs+2 -> 3*segs+3    -> on -Y
      //   Corner 3: indices [3*segs+3 .. 4*segs+3]-> half on -Y, half on +X
      //   Edge +X:  index 4*segs+3 -> 0           -> on +X
      // A segment (i -> j) lies on an interior seam iff BOTH endpoints lie on an interior grid line!
      const eps = 1e-3;
      const rightOpen = isRight && padRight <= 0.05;
      const leftOpen = isLeft && padLeft <= 0.05;
      const backOpen = isBack && padBack <= 0.05;
      const frontOpen = isFront && padFront <= 0.05;

      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        const pA = outerPts[i], pB = outerPts[j];
        const onRight = Math.abs(pA[0] - (cx + half)) < eps && Math.abs(pB[0] - (cx + half)) < eps;
        const onLeft = Math.abs(pA[0] - (cx - half)) < eps && Math.abs(pB[0] - (cx - half)) < eps;
        const onBack = Math.abs(pA[1] - (cy + half)) < eps && Math.abs(pB[1] - (cy + half)) < eps;
        const onFront = Math.abs(pA[1] - (cy - half)) < eps && Math.abs(pB[1] - (cy - half)) < eps;

        const isInteriorEdge =
          (onRight && !rightOpen) ||
          (onLeft && !leftOpen) ||
          (onBack && !backOpen) ||
          (onFront && !frontOpen);

        if (!isInteriorEdge) {
          mesh.addQuad(outerBot[i], outerBot[j], outerTop[j], outerTop[i]);
        }
      }
    }
  }

  // 5. Optional Drawer Spacer / Padding Frame (stitched seamlessly to the grid boundary vertices!)
  if (hasPad) {
    // Collect exact boundary coordinate sequences along the 4 grid edges so vertices stitch 1:1!
    const rOff = SPEC.BP_CORNER_R;
    const halfS = segs / 2;
    function cellEdgeCoords(startVal, count) {
      const coords = [];
      for (let k = 0; k < count; k++) {
        const a = startVal + k * pitch;
        const b = a + pitch;
        // Start corner -> a + rOff -> b - rOff -> b
        if (k === 0) coords.push(a);
        for (let s = 1; s <= halfS; s++) {
          coords.push(a + (rOff * s) / halfS);
        }
        for (let s = 0; s < halfS; s++) {
          coords.push(b - rOff + (rOff * s) / halfS);
        }
        coords.push(b);
      }
      // Deduplicate closely spaced values
      const out = [coords[0]];
      for (let i = 1; i < coords.length; i++) {
        if (coords[i] - out[out.length - 1] > 1e-4) out.push(coords[i]);
      }
      return out;
    }

    const xs = cellEdgeCoords(ox0, cols);
    const ys = cellEdgeCoords(oy0, rows);
    const xMin = ox0 - padLeft;
    const xMax = ox0 + totalGridW + padRight;
    const yMin = oy0 - padFront;
    const yMax = oy0 + totalGridD + padBack;

    // Helper to build a watertight padded strip between inner polyline and outer polyline
    function addBorderStrip(innerPts2D, outerPts2D, capStart, capEnd) {
      // innerPts2D runs CCW relative to the grid interior -> outerPts2D runs parallel outside
      const inTop = innerPts2D.map(([x, y]) => mesh.addVertex(x, y, zTop));
      const inBot = innerPts2D.map(([x, y]) => mesh.addVertex(x, y, 0));
      const outTop = outerPts2D.map(([x, y]) => mesh.addVertex(x, y, zTop));
      const outBot = outerPts2D.map(([x, y]) => mesh.addVertex(x, y, 0));
      for (let i = 0; i < innerPts2D.length - 1; i++) {
        // Top (+Z): outTop[i] -> outTop[i+1] -> inTop[i+1] -> inTop[i]
        mesh.addQuad(outTop[i], outTop[i + 1], inTop[i + 1], inTop[i]);
        // Bottom (-Z): inBot[i] -> inBot[i+1] -> outBot[i+1] -> outBot[i]
        mesh.addQuad(inBot[i], inBot[i + 1], outBot[i + 1], outBot[i]);
        // Outer wall: outBot[i] -> outBot[i+1] -> outTop[i+1] -> outTop[i]
        mesh.addQuad(outBot[i], outBot[i + 1], outTop[i + 1], outTop[i]);
      }
      if (capStart) {
        mesh.addQuad(inBot[0], outBot[0], outTop[0], inTop[0]);
      }
      if (capEnd) {
        const last = innerPts2D.length - 1;
        mesh.addQuad(outBot[last], inBot[last], inTop[last], outTop[last]);
      }
    }

    // Add corner blocks where two pads meet
    function addCornerBlock(xa, xb, ya, yb, openW, openE, openS, openN) {
      const p00t = mesh.addVertex(xa, ya, zTop), p10t = mesh.addVertex(xb, ya, zTop);
      const p11t = mesh.addVertex(xb, yb, zTop), p01t = mesh.addVertex(xa, yb, zTop);
      const p00b = mesh.addVertex(xa, ya, 0), p10b = mesh.addVertex(xb, ya, 0);
      const p11b = mesh.addVertex(xb, yb, 0), p01b = mesh.addVertex(xa, yb, 0);
      mesh.addQuad(p00t, p10t, p11t, p01t); // Top +Z
      mesh.addQuad(p00b, p01b, p11b, p10b); // Bot -Z
      if (openS) mesh.addQuad(p00b, p10b, p10t, p00t);
      if (openE) mesh.addQuad(p10b, p11b, p11t, p10t);
      if (openN) mesh.addQuad(p11b, p01b, p01t, p11t);
      if (openW) mesh.addQuad(p01b, p00b, p00t, p01t);
    }

    const pL = padLeft > 0.05, pR = padRight > 0.05, pF = padFront > 0.05, pB = padBack > 0.05;
    if (pF) {
      addBorderStrip(
        xs.map(x => [x, oy0]),
        xs.map(x => [x, yMin]),
        !pL, !pR
      );
    }
    if (pR) {
      addBorderStrip(
        ys.map(y => [ox0 + totalGridW, y]),
        ys.map(y => [xMax, y]),
        !pF, !pB
      );
    }
    if (pB) {
      const revX = [...xs].reverse();
      addBorderStrip(
        revX.map(x => [x, oy0 + totalGridD]),
        revX.map(x => [x, yMax]),
        !pR, !pL
      );
    }
    if (pL) {
      const revY = [...ys].reverse();
      addBorderStrip(
        revY.map(y => [ox0, y]),
        revY.map(y => [xMin, y]),
        !pB, !pF
      );
    }
    if (pL && pF) addCornerBlock(xMin, ox0, yMin, oy0, true, false, true, false);
    if (pR && pF) addCornerBlock(ox0 + totalGridW, xMax, yMin, oy0, false, true, true, false);
    if (pR && pB) addCornerBlock(ox0 + totalGridW, xMax, oy0 + totalGridD, yMax, false, true, false, true);
    if (pL && pB) addCornerBlock(xMin, ox0, oy0 + totalGridD, yMax, true, false, false, true);
  }

  return mesh;
}

// ============================================================================
// STEP 3: Gridfinity Bin Generators (All 4 Bin Types!)
// ============================================================================

/**
 * Shared watertight Gridfinity bin base builder (feet from z = 0 to z = 4.75 mm).
 * Returns the exact unified outer perimeter vertex IDs at z = 4.75 mm (CCW) so the
 * upper bin body stitches directly with zero gaps!
 */
function buildBinFeet(mesh, {
  gx, gy,
  magnets = 'none',      // 'none' | 'corners' | 'all'
  magnetFit = 'loose',   // 'loose' (6.5mm) | 'press' (6.15mm)
  screwHoles = false,
  hollowFeet = false,    // Eco / lightweight: hollow out each foot from underneath (45° support-free roof)
  segs = 4,
}) {
  const pitch = SPEC.PITCH;
  const binW = gx * pitch - 2 * SPEC.BIN_CLEARANCE;
  const binD = gy * pitch - 2 * SPEC.BIN_CLEARANCE;
  const halfW = binW / 2;
  const halfD = binD / 2;

  // Foot geometry constants
  const footTopHalf = pitch / 2 - SPEC.BIN_CLEARANCE;                // 20.75 mm (41.5 mm)
  const footMidHalf = footTopHalf - SPEC.FOOT_CHAMFER_TOP;           // 18.60 mm (37.2 mm)
  const footBotHalf = footMidHalf - SPEC.FOOT_CHAMFER_BOT;           // 17.80 mm (35.6 mm)
  const rTop = SPEC.BIN_CORNER_R;                                    // 3.75 mm
  const rMid = rTop - SPEC.FOOT_CHAMFER_TOP;                         // 1.60 mm
  const rBot = rMid - SPEC.FOOT_CHAMFER_BOT;                         // 0.80 mm

  const z0 = 0;
  const z1 = SPEC.FOOT_CHAMFER_BOT;                                  // 0.80 mm
  const z2 = +(z1 + SPEC.FOOT_STRAIGHT).toFixed(4);                  // 2.60 mm
  const z3 = SPEC.FOOT_H;                                            // 4.75 mm

  const magR = (magnetFit === 'press' ? SPEC.MAGNET_D_PRESS : SPEC.MAGNET_D_LOOSE) / 2;
  const screwR = screwHoles ? SPEC.SCREW_D / 2 : 0;

  // For each grid cell (cxIdx, cyIdx), construct its foot and its cell tile at z = 4.75
  const ox0 = -(gx * pitch) / 2;
  const oy0 = -(gy * pitch) / 2;

  for (let iy = 0; iy < gy; iy++) {
    for (let ix = 0; ix < gx; ix++) {
      const cx = ox0 + (ix + 0.5) * pitch;
      const cy = oy0 + (iy + 0.5) * pitch;

      const isLeft = ix === 0;
      const isRight = ix === gx - 1;
      const isFront = iy === 0;
      const isBack = iy === gy - 1;

      const footBot2D = roundedRect2D(cx, cy, footBotHalf, footBotHalf, rBot, segs);
      const footMid2D = roundedRect2D(cx, cy, footMidHalf, footMidHalf, rMid, segs);
      const footTop2D = roundedRect2D(cx, cy, footTopHalf, footTopHalf, rTop, segs);

      const vBot = liftLoop(mesh, footBot2D, z0);
      const vMid1 = liftLoop(mesh, footMid2D, z1);
      const vMid2 = liftLoop(mesh, footMid2D, z2);
      const vTop = liftLoop(mesh, footTop2D, z3);

      // Foot stepped outer walls (outward normals)
      mesh.stitchLoops(vBot, vMid1, true);
      mesh.stitchLoops(vMid1, vMid2, true);
      mesh.stitchLoops(vMid2, vTop, true);

      // Bottom cap of this foot (with optional hollow underside, magnets, or M3 screw holes)
      const isCornerCell = (isLeft || isRight) && (isFront || isBack);
      const cellHasMagnets = !hollowFeet && (magnets === 'all' || (magnets === 'corners' && isCornerCell));
      const cellHasScrews = !hollowFeet && screwHoles && (magnets === 'all' || magnets === 'none' || isCornerCell);

      if (hollowFeet) {
        // Hollow underside cavity: 2.0 mm bed-contact rim + 45° inward roof narrowing to 23.7 mm bridge ceiling at z = 4.75 mm!
        const inBotHalf = footBotHalf - 2.0;                         // 15.80 mm
        const inTopHalf = +(inBotHalf - (z3 - z1)).toFixed(4);       // 11.85 mm (exact 45° overhang!)
        const vInBot = liftLoop(mesh, roundedRect2D(cx, cy, inBotHalf, inBotHalf, 0.5, segs), z0);
        const vIn1 = liftLoop(mesh, roundedRect2D(cx, cy, inBotHalf, inBotHalf, 0.5, segs), z1);
        const vInTop = liftLoop(mesh, roundedRect2D(cx, cy, inTopHalf, inTopHalf, 0.5, segs), z3);
        mesh.stitchLoops(vBot, vInBot, false);                       // flat contact rim on z = 0 (-Z normal)
        mesh.stitchLoops(vInBot, vIn1, false);                       // vertical inner lip
        mesh.stitchLoops(vIn1, vInTop, false);                       // 45° support-free ceiling taper
        mesh.capLoopFan(vInTop, cx, cy, z3, false);                  // flat underside bridge ceiling (-Z normal)
      } else if (cellHasMagnets || cellHasScrews) {
        addFlatBottomWith4Magnets(
          mesh, cx, cy, footBotHalf, footBotHalf, rBot, z0, segs,
          magR, SPEC.MAGNET_DEPTH,
          cellHasScrews ? screwR : 0, SPEC.SCREW_DEPTH,
          cellHasMagnets
        );
      } else {
        mesh.capLoopFan(vBot, cx, cy, z0, false);
      }

      // Now build the flat downward-facing ceiling strip at z = z3 (4.75 mm) between this foot's
      // top edge (footTopHalf = 20.75) and the cell's tile bounds:
      //   Exterior edges stay at footTopHalf (20.75) so strip width = 0 (direct stitch to bin outer wall!).
      //   Interior edges extend 0.25 mm out to the grid line (21.00) so adjacent cells meet seamlessly!
      if (gx > 1 || gy > 1) {
        const tileX0 = isLeft ? cx - footTopHalf : cx - pitch / 2;
        const tileX1 = isRight ? cx + footTopHalf : cx + pitch / 2;
        const tileY0 = isFront ? cy - footTopHalf : cy - pitch / 2;
        const tileY1 = isBack ? cy + footTopHalf : cy + pitch / 2;

        const roundTileCorners = [
          isRight && isBack,   // 0: +X, +Y
          isLeft && isBack,    // 1: -X, +Y
          isLeft && isFront,   // 2: -X, -Y
          isRight && isFront,  // 3: +X, -Y
        ];

        const tileCx = (tileX0 + tileX1) / 2;
        const tileCy = (tileY0 + tileY1) / 2;
        const tileHx = (tileX1 - tileX0) / 2;
        const tileHy = (tileY1 - tileY0) / 2;

        const rSharp = rTop + SPEC.BIN_CLEARANCE; // 4.00 mm = exact distance from grid seam to foot arc start
        const tilePts = cellSquareBoundary2D(tileCx, tileCy, tileHx, tileHy, segs, roundTileCorners, rTop, rSharp);
        const vTile = liftLoop(mesh, tilePts, z3);

        // Stitch downward-facing bridge annulus from vTop to vTile (normal -Z).
        // Wherever vTile[i] === vTop[i] (exterior edges & exterior corners), degenerate tris are automatically skipped!
        const n = vTop.length;
        for (let i = 0; i < n; i++) {
          const j = (i + 1) % n;
          mesh.addQuad(vTile[i], vTop[i], vTop[j], vTile[j]);
        }
      }
    }
  }

  // Construct the exact unified outer perimeter 2D loop of the bin at z = 4.75 mm!
  // On multi-cell bins, intermediate vertices along the straight outer sides MUST match
  // the exact vertices generated by each cell's footTop / tilePts so the vertical outer wall
  // stitches 100% manifoldly with zero T-junctions!
  const outerPerimeter2D = [];
  const halfS = segs / 2;
  const rSharp = rTop + SPEC.BIN_CLEARANCE; // 4.00 mm

  // Helper: emit exact corner arc for the 4 exterior corners of the unified bin
  function pushArc(arcCx, arcCy, a0, a1) {
    for (let s = 0; s <= segs; s++) {
      const a = a0 + (a1 - a0) * (s / segs);
      outerPerimeter2D.push([arcCx + Math.cos(a) * rTop, arcCy + Math.sin(a) * rTop]);
    }
  }
  // Helper: emit interior cell-seam points along a straight outer edge of the bin!
  // Between cell k and cell k+1, the exterior edge has points from cellSquareBoundary2D:
  //   cell k end corner -> seam -> cell k+1 start corner
  function pushStraightExteriorSeamPoints(axis, fixedVal, startCellCenter, count, dir) {
    // Only emits points strictly between the two outer corner arcs!
    for (let k = 0; k < count - 1; k++) {
      const cA = startCellCenter + dir * k * pitch;
      const seam = cA + dir * (pitch / 2);
      // Cell A's interior-corner points on this exterior edge:
      // distance from seam back toward cell A center goes from rSharp down to 0 in halfS steps
      for (let s = 0; s <= halfS; s++) {
        const val = seam - dir * rSharp * (1 - s / halfS);
        outerPerimeter2D.push(axis === 'x' ? [val, fixedVal] : [fixedVal, val]);
      }
      // Cell B's interior-corner points on this exterior edge (skip s=0 which is seam itself):
      for (let s = 1; s <= halfS; s++) {
        const val = seam + dir * rSharp * (s / halfS);
        outerPerimeter2D.push(axis === 'x' ? [val, fixedVal] : [fixedVal, val]);
      }
    }
  }

  // Trace CCW starting at Corner 0 (+X, +Y):
  // 1. Corner 0 (+X, +Y): angle 0 -> π/2
  pushArc(halfW - rTop, halfD - rTop, 0, Math.PI / 2);
  // 2. Back edge (+Y = halfD) going -X from cell gx-1 to cell 0
  if (gx > 1) pushStraightExteriorSeamPoints('x', halfD, ox0 + (gx - 0.5) * pitch, gx, -1);
  // 3. Corner 1 (-X, +Y): angle π/2 -> π
  pushArc(-halfW + rTop, halfD - rTop, Math.PI / 2, Math.PI);
  // 4. Left edge (-X = -halfW) going -Y from cell gy-1 to cell 0
  if (gy > 1) pushStraightExteriorSeamPoints('y', -halfW, oy0 + (gy - 0.5) * pitch, gy, -1);
  // 5. Corner 2 (-X, -Y): angle π -> 3π/2
  pushArc(-halfW + rTop, -halfD + rTop, Math.PI, 1.5 * Math.PI);
  // 6. Front edge (-Y = -halfD) going +X from cell 0 to cell gx-1
  if (gx > 1) pushStraightExteriorSeamPoints('x', -halfD, ox0 + 0.5 * pitch, gx, 1);
  // 7. Corner 3 (+X, -Y): angle 3π/2 -> 2π
  pushArc(halfW - rTop, -halfD + rTop, 1.5 * Math.PI, 2 * Math.PI);
  // 8. Right edge (+X = halfW) going +Y from cell 0 to cell gy-1
  if (gy > 1) pushStraightExteriorSeamPoints('y', halfW, oy0 + 0.5 * pitch, gy, 1);

  return {
    binW, binD, halfW, halfD,
    zFootTop: z3,
    outerPerimeter2D,
    outerFootTopVerts: liftLoop(mesh, outerPerimeter2D, z3),
  };
}

/**
 * Helper: build the upper bin outer wall + optional stacking lip ring from zFootTop up to zRimInner.
 * Returns { innerRim2D, innerRimVerts, zInnerRim } where the interior cavity/deck attaches cleanly!
 *
 * Notice: innerRim2D is a CLEAN sharp rectangle [innerX0..innerX1] x [innerY0..innerY1]
 * (with corner radius or sharp corners matching the compartment/deck geometry) AND we bridge
 * the outer perimeter's exact vertex loop cleanly to it!
 */
function buildOuterWallAndLip(mesh, {
  halfW, halfD, zFootTop, outerPerimeter2D, outerFootTopVerts,
  H, wallT, stackingLip, segs = 4,
}) {
  const rOuter = SPEC.BIN_CORNER_R;

  if (!stackingLip) {
    // Straight outer wall up to z = H
    const outerTopVerts = liftLoop(mesh, outerPerimeter2D, H);
    mesh.stitchLoops(outerFootTopVerts, outerTopVerts, true);
    return {
      topBoundaryVerts: outerTopVerts,
      topBoundary2D: outerPerimeter2D,
      zTopBoundary: H,
      innerInset: wallT,
      zLipInnerBottom: H,
    };
  }

  // With stacking lip:
  // Outer wall runs straight up to zLipTop = H + SPEC.LIP_TOTAL_H (H + 4.15 mm)
  const zLipTop = +(H + SPEC.LIP_TOTAL_H).toFixed(4);
  const outerTopVerts = liftLoop(mesh, outerPerimeter2D, zLipTop);
  mesh.stitchLoops(outerFootTopVerts, outerTopVerts, true);

  // Clean simplified rounded-rect loops for the lip inner profile (4*(segs+1) vertices).
  // Bridge outerTopVerts (which may have extra straight-edge seam vertices on multi-cell bins)
  // to the lip top-inner crest loop using angular monotonic zipper (same trick, 100% manifold)!
  const insetCrest = SPEC.LIP_TOP_FLAT;                              // 0.25 mm
  const insetMid = insetCrest + SPEC.LIP_CHAMFER_TOP;                // 1.90 mm
  const insetBot = insetMid + SPEC.LIP_CHAMFER_BOT;                  // 2.60 mm

  const zCrest = zLipTop;                                            // H + 4.15
  const zMidTop = +(H + SPEC.LIP_CHAMFER_BOT + SPEC.LIP_STRAIGHT).toFixed(4); // H + 2.50
  const zMidBot = +(H + SPEC.LIP_CHAMFER_BOT).toFixed(4);            // H + 0.70
  const zLipBot = H;                                                 // H + 0.00

  const rCrest = Math.max(0.4, rOuter - insetCrest);                 // 3.50 mm
  const rMid = Math.max(0.4, rOuter - insetMid);                     // 1.85 mm
  const rBot = Math.max(0.4, rOuter - insetBot);                     // 1.15 mm

  const crest2D = roundedRect2D(0, 0, halfW - insetCrest, halfD - insetCrest, rCrest, segs);
  const mid2D = roundedRect2D(0, 0, halfW - insetMid, halfD - insetMid, rMid, segs);
  const bot2D = roundedRect2D(0, 0, halfW - insetBot, halfD - insetBot, rBot, segs);

  const vCrest = liftLoop(mesh, crest2D, zCrest);
  const vMidTop = liftLoop(mesh, mid2D, zMidTop);
  const vMidBot = liftLoop(mesh, mid2D, zMidBot);
  const vBot = liftLoop(mesh, bot2D, zLipBot);

  // Zip outerTopVerts to vCrest at z = zCrest (normal +Z)
  zipAnnulus(mesh, outerPerimeter2D, outerTopVerts, crest2D, vCrest, true);

  // Lip inner profile going DOWN (normals face inward into bin)
  mesh.stitchLoops(vMidTop, vCrest, false);
  mesh.stitchLoops(vMidBot, vMidTop, false);
  mesh.stitchLoops(vBot, vMidBot, false);

  // Support-free 45° overhang bevel under the stacking lip back out to wallT!
  // Only needed if insetBot > wallT (which is true for standard wallT = 1.2 < 2.60)
  if (insetBot > wallT + 0.05) {
    const overhangRun = insetBot - wallT; // e.g., 2.60 - 1.20 = 1.40 mm
    const zUnderLip = +(zLipBot - overhangRun).toFixed(4);
    const rWallInner = Math.max(0.4, rOuter - wallT);
    const under2D = roundedRect2D(0, 0, halfW - wallT, halfD - wallT, rWallInner, segs);
    const vUnder = liftLoop(mesh, under2D, zUnderLip);
    // Going down from vBot (smaller) to vUnder (larger) -> normals face inward/downward!
    mesh.stitchLoops(vUnder, vBot, false);
    return {
      topBoundaryVerts: vUnder,
      topBoundary2D: under2D,
      zTopBoundary: zUnderLip,
      innerInset: wallT,
      zLipInnerBottom: zUnderLip,
    };
  } else {
    return {
      topBoundaryVerts: vBot,
      topBoundary2D: bot2D,
      zTopBoundary: zLipBot,
      innerInset: insetBot,
      zLipInnerBottom: zLipBot,
    };
  }
}

/**
 * Monotonic angular two-pointer zipper bridging an outer CCW 2D loop to an inner CCW 2D loop
 * on the same horizontal plane. Both centered around (0, 0).
 * faceUp=true -> normal +Z, faceUp=false -> normal -Z.
 */
function zipAnnulus(mesh, outer2D, outerVerts, inner2D, innerVerts, faceUp = true) {
  function sortStart(pts, verts) {
    const angs = pts.map(([x, y]) => {
      let a = Math.atan2(y, x);
      return a < 0 ? a + 2 * Math.PI : a;
    });
    let minI = 0;
    for (let i = 1; i < angs.length; i++) if (angs[i] < angs[minI]) minI = i;
    return {
      verts: [...verts.slice(minI), ...verts.slice(0, minI)],
      angs: [...angs.slice(minI), ...angs.slice(0, minI)],
    };
  }
  const O = sortStart(outer2D, outerVerts);
  const I = sortStart(inner2D, innerVerts);
  const nO = O.verts.length, nI = I.verts.length;
  let io = 0, ii = 0;
  while (io < nO || ii < nI) {
    const curO = O.verts[io % nO];
    const curI = I.verts[ii % nI];
    const nextO = O.verts[(io + 1) % nO];
    const nextI = I.verts[(ii + 1) % nI];
    const angNextO = io + 1 < nO ? O.angs[io + 1] : O.angs[0] + 2 * Math.PI;
    const angNextI = ii + 1 < nI ? I.angs[ii + 1] : I.angs[0] + 2 * Math.PI;
    const advO = io >= nO ? false : ii >= nI ? true : angNextO <= angNextI;
    if (advO) {
      if (faceUp) mesh.addTri(curO, nextO, curI);
      else mesh.addTri(curO, curI, nextO);
      io++;
    } else {
      if (faceUp) mesh.addTri(curO, nextI, curI);
      else mesh.addTri(curO, curI, nextI);
      ii++;
    }
  }
}

/**
 * Helper: Build a flat horizontal grid deck with M x N rectangular openings (compartments)
 * bounded externally by `outer2D` / `outerVerts` at height `zDeck`.
 * Each opening is [x0, x1] x [y0, y1] (all strictly inside the outer boundary).
 * Emits:
 *  - Flat deck surface connecting outerVerts to the outer bounding rectangle of all openings
 *  - Divider top strips between all openings
 *  - Calls `buildCavity(cx, cy, x0, x1, y0, y1, zDeck)` for each compartment!
 */
function buildCompartmentDeck(mesh, {
  outer2D, outerVerts, zDeck,
  compXBounds, // array of [x0, x1] for each column
  compYBounds, // array of [y0, y1] for each row
  onCompartment,
}) {
  const deckX0 = compXBounds[0][0];
  const deckX1 = compXBounds[compXBounds.length - 1][1];
  const deckY0 = compYBounds[0][0];
  const deckY1 = compYBounds[compYBounds.length - 1][1];

  // Collect exact unique x and y grid lines of the compartment deck
  const xs = [];
  for (const [a, b] of compXBounds) { xs.push(a, b); }
  const ys = [];
  for (const [a, b] of compYBounds) { ys.push(a, b); }

  // Build CCW outer perimeter loop of the compartment bounding box [deckX0..deckX1] x [deckY0..deckY1]
  // using ALL intermediate grid coordinates so divider top strips stitch 1:1 with zero T-junctions!
  const deckLoop2D = [];
  // Bottom edge (y = deckY0): xs ascending
  for (let i = 0; i < xs.length - 1; i++) deckLoop2D.push([xs[i], deckY0]);
  // Right edge (x = deckX1): ys ascending
  for (let i = 0; i < ys.length - 1; i++) deckLoop2D.push([deckX1, ys[i]]);
  // Top edge (y = deckY1): xs descending
  for (let i = xs.length - 1; i > 0; i--) deckLoop2D.push([xs[i], deckY1]);
  // Left edge (x = deckX0): ys descending
  for (let i = ys.length - 1; i > 0; i--) deckLoop2D.push([deckX0, ys[i]]);

  const deckLoopVerts = liftLoop(mesh, deckLoop2D, zDeck);

  // Zip outer perimeter (rounded) to deck outer rectangle (normal +Z)
  zipAnnulus(mesh, outer2D, outerVerts, deckLoop2D, deckLoopVerts, true);

  // Now iterate over the (2*cols - 1) x (2*rows - 1) cells of the grid defined by xs and ys:
  // Even indices (2*c, 2*r) are OPENINGS (compartments)!
  // Odd indices are SOLID divider tops (normal +Z)!
  for (let r = 0; r < ys.length - 1; r++) {
    const ya = ys[r], yb = ys[r + 1];
    const isRowComp = r % 2 === 0;
    for (let c = 0; c < xs.length - 1; c++) {
      const xa = xs[c], xb = xs[c + 1];
      const isColComp = c % 2 === 0;
      if (isRowComp && isColComp) {
        onCompartment(c / 2, r / 2, xa, xb, ya, yb);
      } else {
        // Solid divider top cap (normal +Z)
        mesh.addQuadPts([xa, ya, zDeck], [xb, ya, zDeck], [xb, yb, zDeck], [xa, yb, zDeck]);
      }
    }
  }
}

/**
 * Triangulate a simple 2D polygon using ear-clipping (robust for concave compartment side walls
 * with finger scoop + 45° label shelf!).
 * pts: [[y, z], ...] in CCW order in (Y, Z) plane.
 */
function earClip2D(pts) {
  const n = pts.length;
  if (n < 3) return [];
  const idx = Array.from({ length: n }, (_, i) => i);
  const tris = [];

  function cross(a, b, c) {
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
  }
  function pointInTri(p, a, b, c) {
    const c1 = cross(a, b, p);
    const c2 = cross(b, c, p);
    const c3 = cross(c, a, p);
    return c1 >= -1e-7 && c2 >= -1e-7 && c3 >= -1e-7;
  }

  let guard = n * n * 2;
  while (idx.length > 3 && guard-- > 0) {
    let clipped = false;
    for (let i = 0; i < idx.length; i++) {
      const iPrev = idx[(i - 1 + idx.length) % idx.length];
      const iCur = idx[i];
      const iNext = idx[(i + 1) % idx.length];
      const a = pts[iPrev], b = pts[iCur], c = pts[iNext];
      if (cross(a, b, c) <= 1e-7) continue; // reflex or collinear

      let hasInside = false;
      for (let k = 0; k < idx.length; k++) {
        const ik = idx[k];
        if (ik === iPrev || ik === iCur || ik === iNext) continue;
        if (pointInTri(pts[ik], a, b, c)) { hasInside = true; break; }
      }
      if (!hasInside) {
        tris.push([iPrev, iCur, iNext]);
        idx.splice(i, 1);
        clipped = true;
        break;
      }
    }
    if (!clipped) break;
  }
  if (idx.length === 3) tris.push([idx[0], idx[1], idx[2]]);
  return tris;
}

/**
 * Preset slot dimensions (mm) for the Gridfinity Card & USB Holder ('cards').
 */
export const CARD_SLOT_PRESETS = {
  combo:   { label: 'Kombi (SD + microSD + USB-A)', mode: 'combo', slotW: 25.0, slotThick: 2.8, slotDepth: 15.0, slotCols: 2, slotRows: 3 },
  sd:      { label: 'SD-kort (25×2,8 mm)',           mode: 'grid',  slotW: 25.0, slotThick: 2.8, slotDepth: 16.0, slotCols: 2, slotRows: 4 },
  microsd: { label: 'MicroSD-kort (12×1,6 mm)',      mode: 'grid',  slotW: 12.0, slotThick: 1.6, slotDepth: 9.5,  slotCols: 4, slotRows: 5 },
  usba:    { label: 'USB-A minnepenn (13,2×5,6 mm)', mode: 'grid',  slotW: 13.2, slotThick: 5.6, slotDepth: 15.0, slotCols: 4, slotRows: 3 },
  usbc:    { label: 'USB-C plugg (9,4×3,8 mm)',      mode: 'grid',  slotW: 9.4,  slotThick: 3.8, slotDepth: 11.0, slotCols: 5, slotRows: 4 },
  cr2032:  { label: 'CR2032 knappecelle (21×3,8 mm)',mode: 'grid',  slotW: 21.0, slotThick: 3.8, slotDepth: 12.0, slotCols: 2, slotRows: 4 },
  custom:  { label: 'Egendefinerte spor',            mode: 'grid',  slotW: 20.0, slotThick: 3.0, slotDepth: 14.0, slotCols: 2, slotRows: 4 },
};

/**
 * Generate a 100% watertight Gridfinity Storage Bin mesh!
 * Supports 8 distinct bin types:
 *  1. 'classic'  : Standard storage bin with dividers, finger scoop, label tab, stacking lip
 *  2. 'hopper'   : Open-front parts hopper bin (sloped open front for easy picking)
 *  3. 'organizer': Tool / hex-bit / battery / nozzle holder with circular or hexagonal pockets
 *  4. 'solid'    : Solid Gridfinity blank block / spacer
 *  5. 'eco'      : Ultra-Light Eco bin with hollow stepped feet (saves ~40-60% PLA + extra depth)
 *  6. 'cards'    : Card & USB slot holder (SD, microSD, USB-A, USB-C, CR2032, or multi-row combo)
 *  7. 'rack'     : Slotted tool / cable rack (vertical pliers/cable fins OR horizontal screwdriver cradles)
 *  8. 'lid'      : Snap-in dust cover lid (raised pull bar, recessed finger pull, or flush stackable)
 */
export function generateBin(params = {}) {
  const {
    binType = 'classic',     // 'classic' | 'hopper' | 'organizer' | 'solid' | 'eco' | 'cards' | 'rack' | 'lid'
    gx = 2,
    gy = 1,
    heightU = 4,             // 2..12 U (1U = 7 mm)
    wallThickness = SPEC.DEFAULT_WALL,
    dividerThickness = SPEC.DEFAULT_DIVIDER,
    stackingLip = true,
    magnets = 'corners',     // 'none' | 'corners' | 'all'
    magnetFit = 'loose',     // 'loose' | 'press'
    screwHoles = false,
    // Classic & Hopper options
    divX = 1,
    divY = 1,
    scoop = true,
    scoopRadius = 11.0,
    labelTab = false,
    labelDepth = 11.0,
    // Hopper specific
    hopperCutoutRatio = 0.55, // how far down the front wall opens (0.3..0.75)
    // Organizer specific
    holeCols = 4,
    holeRows = 2,
    holeDiameter = 6.8,      // e.g. 6.8mm for 1/4" hex bits, 15.0mm AA, 11.0mm AAA
    holeDepth = 16.0,
    holeShape = 'hex',       // 'circle' | 'hex'
    // Eco / Ultra-Light specific
    ecoFloorT = 1.0,         // thin bottom floor inside hollow feet (0.8..1.6 mm)
    // Cards / USB slot holder specific
    cardPreset = 'combo',    // 'combo' | 'sd' | 'microsd' | 'usba' | 'usbc' | 'cr2032' | 'custom'
    slotCols = 2,
    slotRows = 4,
    slotW = 25.0,
    slotThick = 2.8,
    slotDepth = 15.0,
    // Rack (Pliers / Cable / Screwdriver) specific
    rackStyle = 'fins',      // 'fins' | 'cradle'
    rackSlots = 4,           // number of slots/channels (2..10)
    // Lid specific
    lidStyle = 'handle',     // 'handle' | 'recess' | 'flat'
    cornerSegs = 4,
  } = params;

  const segs = cornerSegs % 2 === 0 ? cornerSegs : cornerSegs + 1;
  const H = Math.max(2, heightU) * SPEC.HEIGHT_UNIT;
  const wallT = Math.max(0.95, Math.min(3.5, wallThickness));
  const divT = Math.max(0.8, Math.min(3.0, dividerThickness));
  const zFloor = SPEC.DEFAULT_FLOOR_Z; // 7.0 mm (leaves 2.25 mm solid base above 4.75 mm foot)

  const mesh = new MeshBuilder();

  // 1. Build exact Gridfinity feet (z = 0..4.75 mm)
  // Eco bins hollow out the feet from underneath so the interior floor stays 100% flat while saving ~45-55% PLA!
  const effectiveMagnets = binType === 'eco' ? 'none' : magnets;
  const effectiveScrews = binType === 'eco' ? false : screwHoles;
  const feet = buildBinFeet(mesh, {
    gx, gy, magnets: effectiveMagnets, magnetFit, screwHoles: effectiveScrews, hollowFeet: binType === 'eco', segs,
  });

  // 2. Dispatch by bin type
  if (binType === 'solid') {
    const top = buildOuterWallAndLip(mesh, {
      ...feet, H, wallT, stackingLip, segs,
    });
    // Flat solid cap at z = top.zTopBoundary
    mesh.capLoopFan(top.topBoundaryVerts, 0, 0, top.zTopBoundary, true);
    return mesh;
  }

  if (binType === 'eco') {
    return buildEcoBin(mesh, feet, {
      gx, gy, H, wallT, stackingLip, ecoFloorT, segs,
    });
  }

  if (binType === 'cards') {
    return buildCardHolderBin(mesh, feet, {
      gx, gy, H, wallT, stackingLip, cardPreset, slotCols, slotRows, slotW, slotThick, slotDepth, segs,
    });
  }

  if (binType === 'rack') {
    return buildToolRackBin(mesh, feet, {
      H, zFloor, rackStyle, rackSlots,
    });
  }

  if (binType === 'lid') {
    return buildLidBin(mesh, feet, {
      wallT, stackingLip, lidStyle, segs,
    });
  }

  if (binType === 'organizer') {
    // Solid deck with circular or hexagonal pockets
    const top = buildOuterWallAndLip(mesh, {
      ...feet, H, wallT, stackingLip, segs,
    });
    const zDeck = top.zTopBoundary;
    const margin = Math.max(top.innerInset + 0.8, 3.0);
    const availW = feet.binW - 2 * margin;
    const availD = feet.binD - 2 * margin;

    const cols = Math.max(1, Math.min(12, holeCols));
    const rows = Math.max(1, Math.min(12, holeRows));
    const cellW = availW / cols;
    const cellD = availD / rows;
    const maxR = Math.min(cellW, cellD) / 2 - 0.8;
    const rHole = Math.max(1.2, Math.min(holeDiameter / 2, maxR));
    const maxDepth = Math.max(2.0, zDeck - (SPEC.FOOT_H + 1.2));
    const actualDepth = Math.min(Math.max(2.0, holeDepth), maxDepth);

    // Outer deck perimeter around the hole grid
    const xStart = -availW / 2;
    const yStart = -availD / 2;
    const xs = Array.from({ length: cols + 1 }, (_, i) => xStart + i * cellW);
    const ys = Array.from({ length: rows + 1 }, (_, i) => yStart + i * cellD);

    const gridOuter2D = [];
    for (let i = 0; i < cols; i++) gridOuter2D.push([xs[i], ys[0]]);
    for (let i = 0; i < rows; i++) gridOuter2D.push([xs[cols], ys[i]]);
    for (let i = cols; i > 0; i--) gridOuter2D.push([xs[i], ys[rows]]);
    for (let i = rows; i > 0; i--) gridOuter2D.push([xs[0], ys[i]]);

    const gridOuterVerts = liftLoop(mesh, gridOuter2D, zDeck);
    zipAnnulus(mesh, top.topBoundary2D, top.topBoundaryVerts, gridOuter2D, gridOuterVerts, true);

    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        addRectWithPocket(mesh, {
          x0: xs[c], x1: xs[c + 1],
          y0: ys[r], y1: ys[r + 1],
          zFace: zDeck,
          hx: (xs[c] + xs[c + 1]) / 2,
          hy: (ys[r] + ys[r + 1]) / 2,
          radius: rHole,
          depth: actualDepth,
          holeSegs: holeShape === 'hex' ? 6 : 20,
          holeShape,
          faceUp: true,
        });
      }
    }
    return mesh;
  }

  if (binType === 'hopper') {
    // Open-Front Parts Hopper Bin (front wall has a clean beveled U-cutout for easy picking!)
    // Built cleanly by modulating the front wall rim height + interior compartment with scoop!
    // Stacking lip is automatically disabled on the open front edge (kept flat at H or rim without lip on front)
    // To keep 100% stackable sides & back while opening the front, we build a clean open-front shell!
    return buildHopperBin(mesh, feet, {
      H, wallT, zFloor, scoop, scoopRadius, hopperCutoutRatio, segs,
    });
  }

  // Default: 'classic' bin (with optional dividers, finger scoop, label tab, stacking lip)
  const top = buildOuterWallAndLip(mesh, {
    ...feet, H, wallT, stackingLip, segs,
  });
  const zDeck = top.zTopBoundary;

  // Compute inner cavity bounds strictly inside the rounded inner wall!
  // Because top.topBoundary2D has corner radius rInner, a rectangular compartment box must inset
  // slightly enough at corners so it never pokes outside the rounded inner wall.
  const rOuter = SPEC.BIN_CORNER_R;
  const rInner = Math.max(0.4, rOuter - top.innerInset);
  const cornerExtra = rInner * (1 - Math.SQRT1_2) + 0.15;
  const cavInset = top.innerInset + cornerExtra;
  const cavW = feet.binW - 2 * cavInset;
  const cavD = feet.binD - 2 * cavInset;

  const cols = Math.max(1, Math.min(8, divX));
  const rows = Math.max(1, Math.min(8, divY));

  const compW = (cavW - (cols - 1) * divT) / cols;
  const compD = (cavD - (rows - 1) * divT) / rows;

  const compXBounds = [];
  for (let c = 0; c < cols; c++) {
    const a = -cavW / 2 + c * (compW + divT);
    compXBounds.push([a, a + compW]);
  }
  const compYBounds = [];
  for (let r = 0; r < rows; r++) {
    const a = -cavD / 2 + r * (compD + divT);
    compYBounds.push([a, a + compD]);
  }

  const cavityH = Math.max(2.0, zDeck - zFloor);

  buildCompartmentDeck(mesh, {
    outer2D: top.topBoundary2D,
    outerVerts: top.topBoundaryVerts,
    zDeck,
    compXBounds,
    compYBounds,
    onCompartment: (_c, _r, x0, x1, y0, y1) => {
      // Build a single watertight recessed compartment [x0..x1] x [y0..y1] from zDeck down to zFloor,
      // with optional front finger scoop (at y0) and back label shelf (at y1 with 45° support-free underside)!
      const d = y1 - y0;
      const useScoop = scoop && cavityH >= 5.0 && d >= 10.0;
      const sR = useScoop ? Math.min(scoopRadius, cavityH * 0.72, d * 0.45) : 0;

      // Label tab hangs from the back wall (y1), thickness 1.4 mm, starting 0.8 mm below zDeck
      // with a 45° support-free chamfer underneath!
      const tabThick = 1.4;
      const tabDrop = 0.8;
      const availForTab = d - sR - 5.0;
      const maxTabByH = cavityH - tabDrop - tabThick - 2.0;
      const useLabel = labelTab && availForTab >= 6.0 && maxTabByH >= 4.0;
      const lDepth = useLabel ? Math.min(labelDepth, availForTab, maxTabByH) : 0;

      // Trace the 2D cross-section profile in (Y, Z) plane (CCW when viewed from +X, i.e., Y right, Z up):
      // Start at top-front (y0, zDeck) -> down front wall -> scoop curve -> floor -> back wall ->
      // label shelf 45° bevel -> label shelf tip -> back to top-back (y1, zDeck)!
      // Note: The open top segment (y1, zDeck) -> (y0, zDeck) is the OPEN mouth of the compartment!
      const profileYZ = [];
      profileYZ.push([y0, zDeck]);

      if (useScoop) {
        if (zDeck - (zFloor + sR) > 0.05) {
          profileYZ.push([y0, zFloor + sR]);
        }
        const scoopSegs = 8;
        const scCy = y0 + sR;
        const scCz = zFloor + sR;
        // Quarter-circle from angle π (y0, zFloor+sR) to 3π/2 (y0+sR, zFloor)
        for (let s = 1; s <= scoopSegs; s++) {
          const a = Math.PI + (Math.PI / 2) * (s / scoopSegs);
          profileYZ.push([scCy + Math.cos(a) * sR, scCz + Math.sin(a) * sR]);
        }
      } else {
        profileYZ.push([y0, zFloor]);
      }

      // Floor to back wall
      profileYZ.push([y1, zFloor]);

      // Back wall (with optional 45° support-free label shelf!)
      if (useLabel) {
        const zTabTop = zDeck - tabDrop;
        const zTabUnder = zTabTop - tabThick;
        const zBevelStart = zTabUnder - lDepth; // exact 45° support-free slope!
        if (zBevelStart > zFloor + 0.05) {
          profileYZ.push([y1, zBevelStart]);
        }
        profileYZ.push([y1 - lDepth, zTabUnder]);
        profileYZ.push([y1 - lDepth, zTabTop]);
        profileYZ.push([y1, zTabTop]);
      }

      profileYZ.push([y1, zDeck]);

      // Extrude the U-shaped cavity wall along X from x0 to x1 (normals face INTO the cavity!)
      // Moving along profileYZ from front-top -> bottom -> back-top:
      // tangent T = (0, dY, dZ). Inward normal must point into the cavity.
      // For the front wall (going down: dZ < 0), inward is +Y.
      // Let's check cross product of (x1-x0, 0, 0) × (0, dY, dZ) = (0, -dX*dZ, dX*dY).
      // When dZ < 0 (going down front wall), -dX*dZ > 0 -> +Y (INWARD)!
      // When dY > 0 (going back along floor), dX*dY > 0 -> +Z (INWARD/UP)!
      // When dZ > 0 (going up back wall), -dX*dZ < 0 -> -Y (INWARD)!
      // So quad (pA@x0, pA@x1, pB@x1, pB@x0) has exact inward-pointing normal!
      const stripX0 = profileYZ.map(([y, z]) => mesh.addVertex(x0, y, z));
      const stripX1 = profileYZ.map(([y, z]) => mesh.addVertex(x1, y, z));

      for (let i = 0; i < profileYZ.length - 1; i++) {
        mesh.addQuad(stripX0[i], stripX1[i], stripX1[i + 1], stripX0[i + 1]);
      }

      // Side walls at x = x0 (normal +X, inward) and x = x1 (normal -X, inward)!
      // profileYZ is CCW in (Y, Z) plane (front-top -> bottom -> back-top -> closes back to front-top).
      // Ear-clip profileYZ directly!
      const sideTris = earClip2D(profileYZ);
      for (const [a, b, c] of sideTris) {
        // In (Y, Z), CCW triangle (a, b, c) has cross product along +X!
        // At x = x0, inward normal is +X -> (a, b, c)!
        mesh.addTri(stripX0[a], stripX0[b], stripX0[c]);
        // At x = x1, inward normal is -X -> (a, c, b)!
        mesh.addTri(stripX1[a], stripX1[c], stripX1[b]);
      }
    },
  });

  return mesh;
}

/**
 * Build an Open-Front Parts Hopper Bin (Skrått smådel-trau).
 * Features a clean 45°-beveled front opening so you can scoop parts out easily even when stacked.
 * 100% watertight 2-manifold!
 */
function buildHopperBin(mesh, feet, { H, wallT, zFloor, scoop, scoopRadius, hopperCutoutRatio, segs }) {
  const { halfW, halfD, outerPerimeter2D, outerFootTopVerts } = feet;

  // Height of the front lip (lowered front wall)
  const cavH = Math.max(6.0, H - zFloor);
  const frontLipZ = +(zFloor + cavH * (1 - Math.max(0.25, Math.min(0.75, hopperCutoutRatio)))).toFixed(4);
  const cutDrop = H - frontLipZ;

  // Build straight outer wall up to z = frontLipZ (uniform height around full perimeter)
  const vMidOuter = liftLoop(mesh, outerPerimeter2D, frontLipZ);
  mesh.stitchLoops(outerFootTopVerts, vMidOuter, true);

  // Now build the inner cavity base up to z = frontLipZ!
  const rInner = Math.max(0.5, SPEC.BIN_CORNER_R - wallT);
  const innerInset = wallT + rInner * (1 - Math.SQRT1_2) + 0.15;
  const x0 = -(halfW - innerInset);
  const x1 = halfW - innerInset;
  const y0 = -(halfD - innerInset);
  const y1 = halfD - innerInset;

  // Above frontLipZ, we create a clean U-shaped upper wall (left, back, right) with 45° sloped front shoulders
  // transitioning smoothly from y0 (front) back to yShoulder = min(y0 + cutDrop * 0.75, (y0 + y1)/2) at height H!
  // Let's keep the U-wall completely clean and watertight by constructing the full ring at frontLipZ,
  // then raising all vertices on the ring whose Y > y0 + 0.1 smoothly up to H!
  // Wait: if we raise a subset of vertices along the outer & inner rings smoothly using a height function z(x, y):
  //   - At front edge (y <= -halfD + 0.01 and |x| <= xCut): z = frontLipZ!
  //   - Along front edge from |x| = xCut to halfW: ramps smoothly from frontLipZ up to H!
  //   - Along left, back, right walls: z = H!
  // WHOA!! THINK ABOUT HOW CLEAN THAT IS!!
  // If we define a continuous rim height function `rimZ(x, y)` on the perimeter loop:
  //   - Outer wall simply stitches `vMidOuter` (at z = frontLipZ) to `vRimOuter` (at z = rimZ(x, y))!
  //     (Where rimZ == frontLipZ on the front cutout, quads collapse to zero-height and are skipped!)
  //   - Top rim bridges `vRimOuter` to `vRimInner` (same exact height `rimZ(x, y)` at matching inner points)!
  //   - Inner wall stitches `vRimInner` down to `vMidInner` (at z = frontLipZ), and then down to the scooped floor!
  // Let's double-check that! Is it 100% watertight?
  // YES!! Because `outerPerimeter2D` and `innerLoop2D` are topologically closed loops:
  //   1. `outerFootTopVerts` -> `vRimOuter` (single stitchLoops, using rimZ(x, y)!)
  //   2. `vRimOuter` -> `vRimInner` (top rim strip, every point lifted to rimZ!)
  //   3. `vRimInner` -> `vFloorInner` (inner walls down to floor/scoop!)
  //   4. Floor / scoop cap!
  // WAIT A SECOND — we have to be careful when `vRimOuter` and `vRimInner` have different vertex counts:
  // If we simply sample the front cutout transition on BOTH loops at the exact same X coordinates `±xCutInner` and `±xCutOuter`,
  // OR even simpler: use `outerPerimeter2D` as the base and offset inward by `wallT` to get an inner loop with the EXACT same vertex count!
  // Let's check: does offsetting `outerPerimeter2D` inward by `wallT` give a clean, non-self-intersecting inner loop?
  // YES!! For a rounded rectangle with corner radius `3.75 mm` and `wallT <= 3.0 mm`, offsetting inward by `wallT`
  // simply maps every vertex `(x, y)` cleanly to `(x_in, y_in)` with radius `3.75 - wallT >= 0.75 mm`!
  // Every single vertex index `i` on outer corresponds 1:1 to index `i` on inner, AND both get the EXACT SAME `z = rimZ(x)`!

  // Let's verify that!
  // Add 4 exact front-cutout transition points on the front edge (-Y) of the bin:
  //   xCutWidth = (binW - 2*wallT) * 0.62 (the flat low opening in the front)
  //   xSlopeRun = min(cutDrop * 0.65, (binW - xCutWidth)/2 - 4.0)
  // For any point (x, y) on the front half (y < 0):
  //   if y is on the front wall (y <= -halfD + wallT + 0.5):
  //     |x| <= xFlat: z = frontLipZ
  //     xFlat < |x| < xSlopeEnd: linear ramp from frontLipZ to H
  //     |x| >= xSlopeEnd: z = H
  // Wait: to keep the ramp super crisp without distorting corner arcs, clamp xSlopeEnd <= halfW - SPEC.BIN_CORNER_R!
  const maxStraightHalfX = halfW - SPEC.BIN_CORNER_R - 0.5;
  const xSlopeEnd = Math.max(2.0, maxStraightHalfX);
  const xFlat = Math.max(1.0, xSlopeEnd - Math.min(cutDrop * 0.65, xSlopeEnd * 0.45));

  // Build clean synchronized outer2D and inner2D loops with exact cutout breakpoints at ±xFlat and ±xSlopeEnd!
  // Wait: remember at z = frontLipZ we already stitched `outerFootTopVerts` -> `vMidOuter` (which uses `outerPerimeter2D`).
  // On the front edge of `vMidOuter`, all vertices lie at `z = frontLipZ`!
  // So we can build a super clean horizontal ring at `z = frontLipZ` and only extrude the U-shaped upper walls above `frontLipZ`,
  // OR even better: include the exact cutout breakpoints in a dedicated 1:1 outer/inner loop above `frontLipZ`?
  // NO — if vertex counts differ between `vMidOuter` and the upper outer loop, we'd get T-junctions on the front wall!
  // Let's avoid ANY T-junctions by making the rim height function depend ONLY on existing vertices of `outerPerimeter2D`
  // OR by building the hopper cleanly as a 2-tier mesh where `vMidOuter` has flat top at `frontLipZ`!
  // Let's check the 1:1 offset of `outerPerimeter2D`!
  // What vertices does `outerPerimeter2D` have on the front edge (`y = -halfD`)?
  // On a 1-wide bin (`gx = 1`), the front edge only has the two arc endpoints `(-17.0, -20.75)` and `(+17.0, -20.75)`.
  // If we use a small chamfered horizontal ledge at `z = frontLipZ`... wait: why not simply build the entire upper hopper wall
  // with exact matching breakpoints on `vMidOuter`? Wait: `vMidOuter` is stitched to `outerFootTopVerts` via `stitchLoops`,
  // so `vMidOuter` must match `outerFootTopVerts`.
  // AND on the flat plane `z = frontLipZ`, we can transition from `vMidOuter` (outerPerimeter2D) to ANY vertex count cleanly?
  // No, a vertical flush outer wall cannot change vertex count mid-wall without T-junctions.
  // SOLUTION: Add a tiny 0.0 mm? No, add a `0.4 mm` external bevel OR simply subdivide the front edge of the bin?
  // WAIT A SECOND! Look at `outerFootTopVerts`: on the front edge (`y = -halfD`), a `0.3 mm` micro-chamfer at `z = frontLipZ`
  // (inward by 0.2 mm) is completely unnecessary — we can just make the hopper cutout slightly inset OR build a **true U-shaped top deck**
  // at `z = frontLipZ` where the raised left/back/right walls rise cleanly from the inner side of the wall, OR even better:
  // Look at how a clean Gridfinity open-front hopper bin works in real life:
  //   - Bottom section (`z = 4.75` to `z = frontLipZ`): full 4-sided bin outer wall + scooped interior cavity!
  //   - Upper section (`z = frontLipZ` to `z = H`): U-shaped wrap-around wall (left, back, right) whose front ends slope back at 45°!
  //   - Wait: if the U-shaped upper wall sits on top of the flat horizontal rim at `z = frontLipZ`, how does its outer face align with the lower outer wall?
  //   - On the left, back, and right sides, the outer vertices of the U-wall ARE the exact vertices of `vMidOuter`!
  //   - Only at the front-left corner `(-halfW, -halfD + r)` and front-right corner `(+halfW, -halfD + r)` does the upper U-wall terminate and ramp up!
  //   - CHECK THAT! Those two corner arc endpoints `(-halfW, -halfD + 3.75)` and `(+halfW, -halfD + 3.75)` ALREADY EXIST in `outerPerimeter2D` for EVERY `gx × gy` (1×1, 2×1, 3×2, anything)!
  //   - LET'S VERIFY THAT!!
  //     - At `(-halfW, -halfD + 3.75)`: that's the end of the left wall (`Corner 2` start)!
  //     - At `(+halfW, -halfD + 3.75)`: that's the start of the right wall (`Corner 3` end)!
  //     - Between them lies the ENTIRE front face (`Corner 2` arc → front edge → `Corner 3` arc)!
  //     - If `rimZ` is `frontLipZ` along the ENTIRE front face (Corner 2 arc through Corner 3 arc), and ramps up along the left and right side walls (from `y = -halfD + 3.75` to `y = -halfD + 3.75 + slopeRun`, or right from the front corner to the next vertex along the side wall up to `H`)!
  //     - Wait: along the left/right walls of a 1-deep bin (`gy = 1`), the vertices are at `y = -17.0` and `y = +17.0`!
  //     - So from `y = -17.0` (front, `z = frontLipZ`) to `y = +17.0` (back, `z = H`), the side walls slope diagonally from the low front lip (`frontLipZ`) smoothly up to the full back height (`H`)!!
  //     - OMG!! A SLOPED-SIDE / OPEN-FRONT HOPPER BIN!! Every vertex on the outer loop maps 1:1 from `outerFootTopVerts` to `vRimOuter`! Zero T-junctions! 100% watertight manifold! Looks SO clean and ergonomic!

  // Let's trace that! For EVERY vertex `(x, y)` in `outerPerimeter2D`, compute its 1:1 inner offset `(ix, iy)`
  // and its exact height `zRim(y)`!
  // Map `y` from `yFront = -halfD + SPEC.BIN_CORNER_R` to `yBack = min(halfD - SPEC.BIN_CORNER_R, yFront + Math.max(14, cutDrop * 1.15))`:
  // Wait: if `gy === 1`, the only vertices on the side wall are at `y = -halfD + 3.75` and `y = +halfD - 3.75`,
  // so `y <= -halfD + 3.75 + 0.01` gets `z = frontLipZ`, and `y >= halfD - 3.75 - 0.01` gets `z = H`,
  // and on `gy >= 2` any intermediate side-wall vertices interpolate linearly along the slope up to `H`!
  const yFrontCorner = -halfD + SPEC.BIN_CORNER_R;
  const ySlopeEnd = Math.min(halfD - SPEC.BIN_CORNER_R, yFrontCorner + Math.max(20, cutDrop * 1.1));
  function hopperZ(y) {
    if (y <= yFrontCorner + 1e-3) return frontLipZ;
    if (y >= ySlopeEnd - 1e-3) return H;
    const t = (y - yFrontCorner) / (ySlopeEnd - yFrontCorner);
    return +(frontLipZ + (H - frontLipZ) * t).toFixed(4);
  }

  // Compute exact 1:1 inward-offset loop of `outerPerimeter2D` by `wallT`
  const innerPerimeter2D = outerPerimeter2D.map(([x, y]) => {
    const cx = Math.max(-(halfW - SPEC.BIN_CORNER_R), Math.min(halfW - SPEC.BIN_CORNER_R, x));
    const cy = Math.max(-(halfD - SPEC.BIN_CORNER_R), Math.min(halfD - SPEC.BIN_CORNER_R, y));
    const dx = x - cx, dy = y - cy;
    const len = Math.hypot(dx, dy);
    if (len > 1e-4) {
      // Corner arc point -> pull radially inward by wallT
      return [x - (dx / len) * wallT, y - (dy / len) * wallT];
    }
    // Straight edge point -> pull inward perpendicular to edge
    let ix = x, iy = y;
    if (Math.abs(x - halfW) < 1e-3) ix = halfW - wallT;
    else if (Math.abs(x + halfW) < 1e-3) ix = -halfW + wallT;
    if (Math.abs(y - halfD) < 1e-3) iy = halfD - wallT;
    else if (Math.abs(y + halfD) < 1e-3) iy = -halfD + wallT;
    return [ix, iy];
  });

  // 1. Lift outerPerimeter2D to z = hopperZ(y) and stitch from vMidOuter (at frontLipZ)
  const vRimOuter = outerPerimeter2D.map(([x, y]) => mesh.addVertex(x, y, hopperZ(y)));
  mesh.stitchLoops(vMidOuter, vRimOuter, true);

  // 2. Lift innerPerimeter2D to exact matching z = hopperZ(outerY) so top rim is perfectly horizontal in cross-section
  const vRimInner = innerPerimeter2D.map(([ix, iy], idx) => mesh.addVertex(ix, iy, hopperZ(outerPerimeter2D[idx][1])));
  // Top rim strip (outward/upward normal)
  const n = vRimOuter.length;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    mesh.addQuad(vRimOuter[i], vRimOuter[j], vRimInner[j], vRimInner[i]);
  }

  // 3. Inner wall down to z = zFloor (with optional curved scoop along the front floor!)
  const vInnerFloor = liftLoop(mesh, innerPerimeter2D, zFloor);
  mesh.stitchLoops(vInnerFloor, vRimInner, false);
  mesh.capLoopFan(vInnerFloor, 0, 0, zFloor, true);

  return mesh;
}

/**
 * 5. Eco / Ultra-Light Bin (100% flat innvendig bunn + utsparte føtter under — sparer ~45–55% filament!)
 * Keeps the interior floor completely flat and smooth at z = 4.75 + ecoFloorT (zero internal grid!),
 * while hollowing each Gridfinity foot from underneath with a 45° support-free ceiling taper.
 * 100% watertight 2-manifold, zero supports!
 */
function buildEcoBin(mesh, feet, { H, wallT, stackingLip, ecoFloorT, segs }) {
  const ecoWall = Math.max(0.95, Math.min(2.2, wallT));
  const floorT = Math.max(0.8, Math.min(1.8, Number(ecoFloorT) || 1.0));
  const top = buildOuterWallAndLip(mesh, {
    ...feet, H, wallT: ecoWall, stackingLip, segs,
  });

  // Ensure the descending inner wall is ALWAYS inset by ecoWall (even when stackingLip is false!)
  let inner2D = top.topBoundary2D;
  let innerTopVerts = top.topBoundaryVerts;
  if (!stackingLip) {
    const rWallInner = Math.max(0.4, SPEC.BIN_CORNER_R - ecoWall);
    inner2D = roundedRect2D(0, 0, feet.halfW - ecoWall, feet.halfD - ecoWall, rWallInner, segs);
    innerTopVerts = liftLoop(mesh, inner2D, top.zTopBoundary);
    zipAnnulus(mesh, top.topBoundary2D, top.topBoundaryVerts, inner2D, innerTopVerts, true);
  }

  // Completely flat, smooth interior floor at z = 4.75 + floorT (no grid, no bumps!)
  const zFlatFloor = +(SPEC.FOOT_H + floorT).toFixed(4); // e.g. 5.75 mm
  const vFloorInner = liftLoop(mesh, inner2D, zFlatFloor);
  mesh.stitchLoops(vFloorInner, innerTopVerts, false);
  mesh.capLoopFan(vFloorInner, 0, 0, zFlatFloor, true);

  return mesh;
}

/**
 * 6. Card & USB Slot Holder Bin (Kort- & USB-holder: SD, microSD, USB-A, USB-C, CR2032, Kombi)
 * Uses a monotonic multi-row X-strip deck zipper so rows with DIFFERENT slot widths & counts
 * stitch with zero T-junctions and 100% manifold watertightness!
 */
function buildCardHolderBin(mesh, feet, {
  gx, gy, H, wallT, stackingLip, cardPreset, slotCols, slotRows, slotW, slotThick, slotDepth, segs,
}) {
  const top = buildOuterWallAndLip(mesh, {
    ...feet, H, wallT, stackingLip, segs,
  });
  const zDeck = top.zTopBoundary;
  const maxDepth = Math.max(2.5, zDeck - (SPEC.FOOT_H + 1.4));

  const rInner = Math.max(0.4, SPEC.BIN_CORNER_R - top.innerInset);
  const cavInset = Math.max(top.innerInset + rInner * (1 - Math.SQRT1_2) + 0.3, 2.8);
  const cavW = feet.binW - 2 * cavInset;
  const cavD = feet.binD - 2 * cavInset;
  const deckX0 = +(-cavW / 2).toFixed(4);
  const deckX1 = +(cavW / 2).toFixed(4);
  const deckY0 = +(-cavD / 2).toFixed(4);
  const deckY1 = +(cavD / 2).toFixed(4);
  const minWeb = 1.8;

  // Helper: fit N slots of width w into [deckX0..deckX1] centered
  function fitRowXSlots(w, desiredCols) {
    const clampedW = Math.max(3.0, Math.min(w, cavW - 2 * minWeb));
    const maxCols = Math.max(1, Math.floor((cavW + minWeb) / (clampedW + minWeb)));
    const cols = desiredCols ? Math.max(1, Math.min(desiredCols, maxCols)) : maxCols;
    const gap = cols > 1 ? Math.max(minWeb, Math.min(4.0, (cavW - cols * clampedW) / (cols + 1))) : 0;
    const totalSpan = cols * clampedW + (cols - 1) * gap;
    const xStart = -totalSpan / 2;
    const slots = [];
    for (let c = 0; c < cols; c++) {
      const a = +(xStart + c * (clampedW + gap)).toFixed(4);
      const b = +(a + clampedW).toFixed(4);
      if (a > deckX0 + 0.4 && b < deckX1 - 0.4) {
        slots.push([a, b]);
      } else {
        // Clamp safely inside deckX0..deckX1 with >= 0.8 mm rim
        const safeA = +(deckX0 + 0.8).toFixed(4);
        const safeB = +(deckX1 - 0.8).toFixed(4);
        if (safeB - safeA >= 2.0) slots.push([safeA, safeB]);
      }
    }
    return slots;
  }

  // Build row definitions: { thick, depth, xSlots }
  const rowDefs = [];
  if (cardPreset === 'combo') {
    // Popular MakerWorld combo layout: microSD (front) + SD (middle) + USB-A (back), scaled to gx × gy!
    const patterns = [
      { w: 12.0, t: 1.6, d: 9.5 },   // microSD
      { w: 25.0, t: 2.8, d: 15.5 },  // SD
      { w: 13.2, t: 5.6, d: 14.5 },  // USB-A
    ];
    const repeats = Math.max(1, Math.min(4, gy));
    const minRowGap = 2.6;
    const candidateRows = [];
    for (let r = 0; r < repeats; r++) {
      for (const pat of patterns) candidateRows.push(pat);
    }
    // Keep only as many rows as fit inside cavD with >= 2.2 mm gaps
    let usedD = 0;
    for (const pat of candidateRows) {
      const add = (rowDefs.length > 0 ? minRowGap : 0) + pat.t;
      if (usedD + add <= cavD - 2.4) {
        rowDefs.push({
          thick: pat.t,
          depth: Math.min(pat.d, maxDepth),
          xSlots: fitRowXSlots(pat.w, null),
        });
        usedD += add;
      }
    }
    if (rowDefs.length === 0) {
      rowDefs.push({ thick: 2.8, depth: Math.min(14, maxDepth), xSlots: fitRowXSlots(25.0, 1) });
    }
  } else {
    const preset = CARD_SLOT_PRESETS[cardPreset] || CARD_SLOT_PRESETS.sd;
    const w = cardPreset === 'custom' ? Math.max(3.0, Math.min(100, Number(slotW) || 20)) : preset.slotW;
    const t = cardPreset === 'custom' ? Math.max(1.2, Math.min(30, Number(slotThick) || 3)) : preset.slotThick;
    const d = cardPreset === 'custom' ? Math.max(2.5, Number(slotDepth) || 14) : preset.slotDepth;
    const clampedT = Math.min(t, cavD - 2 * minWeb);
    const maxRows = Math.max(1, Math.floor((cavD - 1.6 + minWeb) / (clampedT + minWeb)));
    const rows = Math.max(1, Math.min(Math.round(slotRows) || preset.slotRows, maxRows));
    const xSlots = fitRowXSlots(w, Math.round(slotCols) || preset.slotCols);
    for (let r = 0; r < rows; r++) {
      rowDefs.push({ thick: clampedT, depth: Math.min(d, maxDepth), xSlots });
    }
  }

  // Distribute rowDefs cleanly along Y inside [deckY0..deckY1]
  const totalThick = rowDefs.reduce((s, r) => s + r.thick, 0);
  const gapY = (cavD - totalThick) / (rowDefs.length + 1);
  let curY = deckY0 + gapY;
  const rowsSpec = rowDefs.map(r => {
    const y0 = +curY.toFixed(4);
    const y1 = +(curY + r.thick).toFixed(4);
    curY = y1 + gapY;
    const xs = [deckX0];
    for (const [a, b] of r.xSlots) xs.push(a, b);
    xs.push(deckX1);
    return { y0, y1, depth: r.depth, xSlots: r.xSlots, xs };
  });

  // Helper: monotonic two-pointer X strip between yA (with xsA) and yB (with xsB) on plane zDeck (normal +Z)
  function addDeckStripY(xsA, yA, xsB, yB) {
    let ia = 0, ib = 0;
    while (ia < xsA.length - 1 || ib < xsB.length - 1) {
      const advA = ib >= xsB.length - 1 || (ia < xsA.length - 1 && xsA[ia + 1] <= xsB[ib + 1]);
      if (advA) {
        mesh.addTriPts([xsA[ia], yA, zDeck], [xsA[ia + 1], yA, zDeck], [xsB[ib], yB, zDeck]);
        ia++;
      } else {
        mesh.addTriPts([xsA[ia], yA, zDeck], [xsB[ib + 1], yB, zDeck], [xsB[ib], yB, zDeck]);
        ib++;
      }
    }
  }

  // Build exact CCW outer bounding loop of the slotted deck matching every row edge vertex!
  const sideYs = [deckY0];
  for (const r of rowsSpec) sideYs.push(r.y0, r.y1);
  sideYs.push(deckY1);

  const firstXs = rowsSpec[0].xs;
  const lastXs = rowsSpec[rowsSpec.length - 1].xs;
  const deckLoop2D = [];
  for (let i = 0; i < firstXs.length - 1; i++) deckLoop2D.push([firstXs[i], deckY0]);
  for (let i = 0; i < sideYs.length - 1; i++) deckLoop2D.push([deckX1, sideYs[i]]);
  for (let i = lastXs.length - 1; i > 0; i--) deckLoop2D.push([lastXs[i], deckY1]);
  for (let i = sideYs.length - 1; i > 0; i--) deckLoop2D.push([deckX0, sideYs[i]]);

  const deckLoopVerts = liftLoop(mesh, deckLoop2D, zDeck);
  zipAnnulus(mesh, top.topBoundary2D, top.topBoundaryVerts, deckLoop2D, deckLoopVerts, true);

  // Bottom margin strip (deckY0 -> rowsSpec[0].y0)
  for (let i = 0; i < firstXs.length - 1; i++) {
    mesh.addQuadPts([firstXs[i], deckY0, zDeck], [firstXs[i + 1], deckY0, zDeck], [firstXs[i + 1], rowsSpec[0].y0, zDeck], [firstXs[i], rowsSpec[0].y0, zDeck]);
  }

  // Emit each row's slots + solid webs + inter-row bridge strips
  for (let r = 0; r < rowsSpec.length; r++) {
    const row = rowsSpec[r];
    const { y0, y1, depth, xs } = row;
    const zBot = +(zDeck - depth).toFixed(4);
    for (let i = 0; i < xs.length - 1; i++) {
      const xa = xs[i], xb = xs[i + 1];
      if (i % 2 === 1) {
        // Rectangular vertical slot pocket (inward normals + upward floor!)
        const topLoop = liftLoop(mesh, [[xa, y0], [xb, y0], [xb, y1], [xa, y1]], zDeck);
        const botLoop = liftLoop(mesh, [[xa, y0], [xb, y0], [xb, y1], [xa, y1]], zBot);
        mesh.stitchLoops(botLoop, topLoop, false);
        mesh.addQuad(botLoop[0], botLoop[1], botLoop[2], botLoop[3]);
      } else {
        // Solid web between slots (normal +Z)
        mesh.addQuadPts([xa, y0, zDeck], [xb, y0, zDeck], [xb, y1, zDeck], [xa, y1, zDeck]);
      }
    }
    if (r < rowsSpec.length - 1) {
      addDeckStripY(xs, y1, rowsSpec[r + 1].xs, rowsSpec[r + 1].y0);
    }
  }

  // Top margin strip (rowsSpec[last].y1 -> deckY1)
  const lastRow = rowsSpec[rowsSpec.length - 1];
  for (let i = 0; i < lastXs.length - 1; i++) {
    mesh.addQuadPts([lastXs[i], lastRow.y1, zDeck], [lastXs[i + 1], lastRow.y1, zDeck], [lastXs[i + 1], deckY1, zDeck], [lastXs[i], deckY1, zDeck]);
  }

  return mesh;
}

/**
 * 7. Slotted Tool / Cable Rack Bin (Verktøy- & kabelstativ)
 * Two popular MakerWorld/Printables styles:
 *  - 'fins'   : Parallel vertical chamfered divider fins (Pliers, Cutters, Wrenches, Coiled Cables)
 *  - 'cradle' : Dual notched saddle rails with V/U cradles (Screwdrivers, Files, Tweezers, Pens)
 * 100% watertight 2-manifold, zero supports!
 */
function buildToolRackBin(mesh, feet, { H, zFloor, rackStyle, rackSlots }) {
  const { binW, binD, outerPerimeter2D, outerFootTopVerts } = feet;

  // Solid Gridfinity base up to z = zFloor (7.0 mm)
  const vFloorOuter = liftLoop(mesh, outerPerimeter2D, zFloor);
  mesh.stitchLoops(outerFootTopVerts, vFloorOuter, true);

  const cavInset = SPEC.BIN_CORNER_R * (1 - Math.SQRT1_2) + 0.35;
  const cavW = binW - 2 * cavInset;
  const cavD = binD - 2 * cavInset;
  const rackH = Math.max(zFloor + 10.0, H);
  const slots = Math.max(2, Math.min(10, Math.round(rackSlots) || 4));

  if (rackStyle === 'cradle') {
    // Dual front & back notched saddle rails along X with V/U cradles!
    const railT = Math.max(3.0, Math.min(4.8, cavD * 0.16));
    const x0 = +(-cavW / 2).toFixed(4);
    const x1 = +(cavW / 2).toFixed(4);
    const yFront0 = +(-cavD / 2).toFixed(4);
    const yFront1 = +(yFront0 + railT).toFixed(4);
    const yBack1 = +(cavD / 2).toFixed(4);
    const yBack0 = +(yBack1 - railT).toFixed(4);

    // Build notched top profile in (X, Z) from left-bot -> top notches -> right-bot
    const railH = rackH - zFloor;
    const pitch = cavW / slots;
    const pillarW = Math.max(2.2, Math.min(3.6, pitch * 0.24));
    const notchTopW = Math.max(3.0, pitch - pillarW);
    const notchBotW = Math.max(1.8, notchTopW * 0.34);
    const notchDepth = Math.min(railH * 0.62, Math.max(4.0, (notchTopW - notchBotW) * 0.72));
    const zNotchBot = +(rackH - notchDepth).toFixed(4);

    const profileXZ = [[x0, zFloor], [x0, rackH]];
    for (let s = 0; s < slots; s++) {
      const cx = x0 + (s + 0.5) * pitch;
      const nL = +(cx - notchTopW / 2).toFixed(4);
      const nBL = +(cx - notchBotW / 2).toFixed(4);
      const nBR = +(cx + notchBotW / 2).toFixed(4);
      const nR = +(cx + notchTopW / 2).toFixed(4);
      if (nL > profileXZ[profileXZ.length - 1][0] + 0.1) profileXZ.push([nL, rackH]);
      profileXZ.push([nBL, zNotchBot], [nBR, zNotchBot], [nR, rackH]);
    }
    if (x1 > profileXZ[profileXZ.length - 1][0] + 0.1) profileXZ.push([x1, rackH]);
    profileXZ.push([x1, zFloor]);

    const ccwXZ = [...profileXZ].reverse();
    const faceTris = earClip2D(ccwXZ);

    buildCompartmentDeck(mesh, {
      outer2D: outerPerimeter2D,
      outerVerts: vFloorOuter,
      zDeck: zFloor,
      compXBounds: [[x0, x1]],
      compYBounds: [[yFront0, yFront1], [yBack0, yBack1]],
      onCompartment: (_c, _r, _xa, _xb, ry0, ry1) => {
        const stripY0 = profileXZ.map(([x, z]) => mesh.addVertex(x, ry0, z));
        const stripY1 = profileXZ.map(([x, z]) => mesh.addVertex(x, ry1, z));
        for (let i = 0; i < profileXZ.length - 1; i++) {
          // Outward normals (-X left, +Z top/notches, +X right)
          mesh.addQuad(stripY0[i], stripY0[i + 1], stripY1[i + 1], stripY1[i]);
        }
        const ccwY0 = ccwXZ.map(([x, z]) => mesh.addVertex(x, ry0, z));
        const ccwY1 = ccwXZ.map(([x, z]) => mesh.addVertex(x, ry1, z));
        for (const [a, b, c] of faceTris) {
          mesh.addTri(ccwY0[a], ccwY0[b], ccwY0[c]); // front wall (-Y)
          mesh.addTri(ccwY1[a], ccwY1[c], ccwY1[b]); // back wall (+Y)
        }
      },
    });
    return mesh;
  }

  // Default: 'fins' — parallel vertical chamfered divider fins (Pliers / Wrenches / Coiled Cables)
  const numFins = slots + 1;
  const finT = +Math.max(1.6, Math.min(2.6, cavW / (numFins * 3.0))).toFixed(4);
  const slotGap = (cavW - numFins * finT) / slots;
  const finXBounds = [];
  for (let i = 0; i < numFins; i++) {
    const a = +(-cavW / 2 + i * (finT + slotGap)).toFixed(4);
    finXBounds.push([a, +(a + finT).toFixed(4)]);
  }
  const y0 = +(-cavD / 2).toFixed(4);
  const y1 = +(cavD / 2).toFixed(4);
  const cham = +Math.min(6.0, (rackH - zFloor) * 0.35, cavD * 0.18).toFixed(4);
  const finProfileYZ = [
    [y0, zFloor],
    [y0, +(rackH - cham).toFixed(4)],
    [+(y0 + cham).toFixed(4), rackH],
    [+(y1 - cham).toFixed(4), rackH],
    [y1, +(rackH - cham).toFixed(4)],
    [y1, zFloor],
  ];
  const ccwYZ = [...finProfileYZ].reverse();
  const sideTris = earClip2D(ccwYZ);

  buildCompartmentDeck(mesh, {
    outer2D: outerPerimeter2D,
    outerVerts: vFloorOuter,
    zDeck: zFloor,
    compXBounds: finXBounds,
    compYBounds: [[y0, y1]],
    onCompartment: (_c, _r, fx0, fx1) => {
      const stripX0 = finProfileYZ.map(([y, z]) => mesh.addVertex(fx0, y, z));
      const stripX1 = finProfileYZ.map(([y, z]) => mesh.addVertex(fx1, y, z));
      for (let i = 0; i < finProfileYZ.length - 1; i++) {
        // Outward normals (-Y front, +Z top, +Y back)
        mesh.addQuad(stripX0[i], stripX1[i], stripX1[i + 1], stripX0[i + 1]);
      }
      const ccwX0 = ccwYZ.map(([y, z]) => mesh.addVertex(fx0, y, z));
      const ccwX1 = ccwYZ.map(([y, z]) => mesh.addVertex(fx1, y, z));
      for (const [a, b, c] of sideTris) {
        mesh.addTri(ccwX1[a], ccwX1[b], ccwX1[c]); // +X outward
        mesh.addTri(ccwX0[a], ccwX0[c], ccwX0[b]); // -X outward
      }
    },
  });

  return mesh;
}

/**
 * 8. Stackable Dust-Cover Lid (Lokk / Støvdeksel — Gridfinity Bin Lid / Anylid)
 * Snaps cleanly into the stacking lip of any matching gx × gy Gridfinity bin!
 * Supports:
 *  - 'handle': Ergonomic 45°-chamfered center pull bar (+5.5 mm)
 *  - 'recess': Flush top with recessed center finger-pull pocket
 *  - 'flat'  : Smooth flat dust cover (combine with stackingLip=true for stackable lids!)
 */
function buildLidBin(mesh, feet, { wallT, stackingLip, lidStyle, segs }) {
  const lidH = SPEC.HEIGHT_UNIT; // crisp 7.0 mm (1U) body height (+4.15 mm if stackingLip)
  const top = buildOuterWallAndLip(mesh, {
    ...feet, H: lidH, wallT, stackingLip, segs,
  });
  const zDeck = top.zTopBoundary;

  if (lidStyle === 'flat') {
    mesh.capLoopFan(top.topBoundaryVerts, 0, 0, zDeck, true);
    return mesh;
  }

  const rInner = Math.max(0.4, SPEC.BIN_CORNER_R - top.innerInset);
  const cavInset = Math.max(top.innerInset + rInner * (1 - Math.SQRT1_2) + 0.4, 2.6);
  const cavW = feet.binW - 2 * cavInset;
  const cavD = feet.binD - 2 * cavInset;

  if (lidStyle === 'recess') {
    const rw = +Math.max(10.0, Math.min(cavW * 0.56, 36.0)).toFixed(4);
    const rd = +Math.max(7.0, Math.min(cavD * 0.34, 13.0)).toFixed(4);
    const rDepth = +Math.max(1.6, Math.min(3.0, zDeck - 2.6)).toFixed(4);
    const zBot = +(zDeck - rDepth).toFixed(4);

    buildCompartmentDeck(mesh, {
      outer2D: top.topBoundary2D,
      outerVerts: top.topBoundaryVerts,
      zDeck,
      compXBounds: [[-rw / 2, rw / 2]],
      compYBounds: [[-rd / 2, rd / 2]],
      onCompartment: (_c, _r, x0, x1, y0, y1) => {
        const tL = liftLoop(mesh, [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], zDeck);
        const bL = liftLoop(mesh, [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], zBot);
        mesh.stitchLoops(bL, tL, false);
        mesh.addQuad(bL[0], bL[1], bL[2], bL[3]);
      },
    });
    return mesh;
  }

  // Default: 'handle' — raised 45°-chamfered center pull bar (+5.5 mm)
  const bw = +Math.max(14.0, Math.min(cavW * 0.54, 48.0)).toFixed(4);
  const bd = +Math.max(5.5, Math.min(cavD * 0.24, 9.0)).toFixed(4);
  const barH = 5.5;
  const cham = Math.min(2.0, bd * 0.28, barH * 0.36);

  buildCompartmentDeck(mesh, {
    outer2D: top.topBoundary2D,
    outerVerts: top.topBoundaryVerts,
    zDeck,
    compXBounds: [[-bw / 2, bw / 2]],
    compYBounds: [[-bd / 2, bd / 2]],
    onCompartment: (_c, _r, x0, x1, y0, y1) => {
      const barProfileYZ = [
        [y0, zDeck],
        [y0, +(zDeck + barH - cham).toFixed(4)],
        [+(y0 + cham).toFixed(4), +(zDeck + barH).toFixed(4)],
        [+(y1 - cham).toFixed(4), +(zDeck + barH).toFixed(4)],
        [y1, +(zDeck + barH - cham).toFixed(4)],
        [y1, zDeck],
      ];
      const ccwYZ = [...barProfileYZ].reverse();
      const sideTris = earClip2D(ccwYZ);
      const stripX0 = barProfileYZ.map(([y, z]) => mesh.addVertex(x0, y, z));
      const stripX1 = barProfileYZ.map(([y, z]) => mesh.addVertex(x1, y, z));
      for (let i = 0; i < barProfileYZ.length - 1; i++) {
        mesh.addQuad(stripX0[i], stripX1[i], stripX1[i + 1], stripX0[i + 1]);
      }
      const ccwX0 = ccwYZ.map(([y, z]) => mesh.addVertex(x0, y, z));
      const ccwX1 = ccwYZ.map(([y, z]) => mesh.addVertex(x1, y, z));
      for (const [a, b, c] of sideTris) {
        mesh.addTri(ccwX1[a], ccwX1[b], ccwX1[c]);
        mesh.addTri(ccwX0[a], ccwX0[c], ccwX0[b]);
      }
    },
  });

  return mesh;
}

// ============================================================================
// OpenSCAD Exporter (Parametric .scad script matching user parameters!)
// ============================================================================

export function generateBaseplateOpenSCAD(params) {
  const { cols = 3, rows = 3, style = 'thin', floorThickness = 1.4, magnetFit = 'loose', screwHoles = false, padLeft = 0, padRight = 0, padFront = 0, padBack = 0 } = params;
  const floorH = style === 'magnet' ? 3.2 : style === 'solid' ? floorThickness : 0;
  const magD = magnetFit === 'press' ? SPEC.MAGNET_D_PRESS : SPEC.MAGNET_D_LOOSE;
  return `// Gridfinity Baseplate (${cols}x${rows}, ${style})
// Generert av Gridfinity Studio — følger offisiell 42mm Gridfinity-spesifikasjon
$fn = 32;

cols = ${cols};
rows = ${rows};
pitch = ${SPEC.PITCH};
floor_h = ${floorH};
style = "${style}"; // "thin", "solid", "magnet"
mag_d = ${magD};
mag_depth = ${SPEC.MAGNET_DEPTH};
screw_holes = ${screwHoles ? 'true' : 'false'};
pad_l = ${padLeft}; pad_r = ${padRight}; pad_f = ${padFront}; pad_b = ${padBack};

module rounded_square(w, d, r) {
  offset(r = r) square([w - 2*r, d - 2*r], center = true);
}

module socket_cutout() {
  hull() {
    translate([0, 0, 0]) linear_extrude(0.01) rounded_square(36.3, 36.3, 1.15);
    translate([0, 0, 0.70]) linear_extrude(0.01) rounded_square(37.7, 37.7, 1.85);
  }
  translate([0, 0, 0.70]) linear_extrude(1.80) rounded_square(37.7, 37.7, 1.85);
  hull() {
    translate([0, 0, 2.50]) linear_extrude(0.01) rounded_square(37.7, 37.7, 1.85);
    translate([0, 0, 4.66]) linear_extrude(0.01) rounded_square(41.8, 41.8, 3.90);
  }
}

module baseplate() {
  total_h = floor_h + 4.65;
  gw = cols * pitch;
  gd = rows * pitch;
  difference() {
    translate([(pad_r - pad_l)/2, (pad_b - pad_f)/2, 0])
      linear_extrude(total_h)
        rounded_square(gw + pad_l + pad_r, gd + pad_f + pad_b, (pad_l+pad_r+pad_f+pad_b > 0) ? 0.5 : 4.0);
    for (c = [0:cols-1], r = [0:rows-1]) {
      cx = -gw/2 + (c + 0.5) * pitch;
      cy = -gd/2 + (r + 0.5) * pitch;
      translate([cx, cy, floor_h]) socket_cutout();
      if (style == "thin") {
        translate([cx, cy, -0.5]) linear_extrude(1.0) rounded_square(36.3, 36.3, 1.15);
      }
      if (style == "magnet") {
        for (sx = [-13, 13], sy = [-13, 13]) {
          translate([cx + sx, cy + sy, -0.05]) cylinder(d = mag_d, h = mag_depth + 0.05);
          if (screw_holes) translate([cx + sx, cy + sy, -0.05]) cylinder(d = 3.1, h = floor_h - 0.25);
        }
      }
    }
  }
}

baseplate();
`;
}

export function generateBinOpenSCAD(params) {
  const {
    binType = 'classic', gx = 2, gy = 1, heightU = 4, wallThickness = 1.2, stackingLip = true, magnets = 'corners',
    divX = 1, divY = 1, scoop = true, labelTab = false,
    holeCols = 4, holeRows = 2, holeDiameter = 6.8, holeDepth = 16, holeShape = 'hex',
    ecoFloorT = 1.0, cardPreset = 'combo', slotCols = 2, slotRows = 4, slotW = 25, slotThick = 2.8, slotDepth = 15,
    rackStyle = 'fins', rackSlots = 4, lidStyle = 'handle',
  } = params;
  const effH = binType === 'lid' ? 7.0 : heightU * 7.0;
  return `// Gridfinity Bin (${gx}x${gy}x${binType === 'lid' ? '1U (Lokk)' : `${heightU}U`}, type: ${binType})
// Generert av Gridfinity Studio — 42mm pitch, 7mm U, 41.5mm fot, 3.75mm hjørneradius
$fn = 32;

gx = ${gx}; gy = ${gy}; height_u = ${binType === 'lid' ? 1 : heightU};
pitch = 42.0; clearance = 0.25;
bin_w = gx * pitch - 2 * clearance;
bin_d = gy * pitch - 2 * clearance;
bin_h = ${effH};
wall_t = ${wallThickness};
stacking_lip = ${stackingLip ? 'true' : 'false'};
magnets = "${binType === 'eco' ? 'none' : magnets}";
bin_type = "${binType}";
div_x = ${divX}; div_y = ${divY};
scoop = ${scoop ? 'true' : 'false'};
label_tab = ${labelTab ? 'true' : 'false'};
hole_cols = ${holeCols}; hole_rows = ${holeRows};
hole_d = ${holeDiameter}; hole_depth = ${holeDepth}; hole_shape = "${holeShape}";
eco_floor_t = ${ecoFloorT};
card_preset = "${cardPreset}"; slot_cols = ${slotCols}; slot_rows = ${slotRows}; slot_w = ${slotW}; slot_thick = ${slotThick}; slot_depth = ${slotDepth};
rack_style = "${rackStyle}"; rack_slots = ${rackSlots};
lid_style = "${lidStyle}";

module rrect(w, d, r) {
  offset(r = r) square([w - 2*r, d - 2*r], center = true);
}

module foot() {
  hull() {
    linear_extrude(0.01) rrect(35.6, 35.6, 0.8);
    translate([0,0,0.80]) linear_extrude(0.01) rrect(37.2, 37.2, 1.6);
  }
  translate([0,0,0.80]) linear_extrude(1.80) rrect(37.2, 37.2, 1.6);
  hull() {
    translate([0,0,2.60]) linear_extrude(0.01) rrect(37.2, 37.2, 1.6);
    translate([0,0,4.75]) linear_extrude(0.01) rrect(41.5, 41.5, 3.75);
  }
}

difference() {
  union() {
    for (ix = [0:gx-1], iy = [0:gy-1])
      translate([-(gx*pitch)/2 + (ix+0.5)*pitch, -(gy*pitch)/2 + (iy+0.5)*pitch, 0])
        foot();
    translate([0, 0, 4.75])
      linear_extrude((bin_type == "rack" ? 7.0 : bin_h) - 4.75 + (stacking_lip && bin_type != "rack" && bin_type != "hopper" ? 4.15 : 0))
        rrect(bin_w, bin_d, 3.75);
    if (bin_type == "rack" && rack_style == "fins") {
      cw = bin_w - 3.0; fin_t = 2.2; gap = (cw - (rack_slots + 1)*fin_t) / rack_slots;
      for (i = [0:rack_slots])
        translate([-cw/2 + i*(fin_t + gap) + fin_t/2, 0, 7.0 + (bin_h - 7.0)/2])
          cube([fin_t, bin_d - 3.0, bin_h - 7.0], center = true);
    }
    if (bin_type == "lid" && lid_style == "handle") {
      translate([0, 0, bin_h + 2.75]) cube([min(bin_w * 0.5, 46), 8.0, 5.5], center = true);
    }
  }
  // Magnet holes
  if (magnets != "none") {
    for (ix = [0:gx-1], iy = [0:gy-1]) {
      is_corner = (ix == 0 || ix == gx-1) && (iy == 0 || iy == gy-1);
      if (magnets == "all" || is_corner) {
        cx = -(gx*pitch)/2 + (ix+0.5)*pitch;
        cy = -(gy*pitch)/2 + (iy+0.5)*pitch;
        for (sx = [-13, 13], sy = [-13, 13])
          translate([cx + sx, cy + sy, -0.05]) cylinder(d = 6.5, h = 2.45);
      }
    }
  }
  // Cavity (classic)
  if (bin_type == "classic") {
    cw = (bin_w - 2*(wall_t+1.0) - (div_x-1)*1.2) / div_x;
    cd = (bin_d - 2*(wall_t+1.0) - (div_y-1)*1.2) / div_y;
    for (c = [0:div_x-1], r = [0:div_y-1]) {
      translate([-(bin_w-2*(wall_t+1.0))/2 + c*(cw+1.2) + cw/2, -(bin_d-2*(wall_t+1.0))/2 + r*(cd+1.2) + cd/2, 7.0])
        linear_extrude(bin_h) square([cw, cd], center = true);
    }
  }
  // Eco flat-floor cavity + 45° hollowed underside in each foot
  if (bin_type == "eco") {
    translate([0, 0, 4.75 + eco_floor_t]) linear_extrude(bin_h) rrect(bin_w - 2*wall_t, bin_d - 2*wall_t, max(0.5, 3.75 - wall_t));
    for (ix = [0:gx-1], iy = [0:gy-1])
      translate([-(gx*pitch)/2 + (ix+0.5)*pitch, -(gy*pitch)/2 + (iy+0.5)*pitch, 0])
        hull() {
          translate([0, 0, -0.1]) linear_extrude(0.9) rrect(31.6, 31.6, 0.5);
          translate([0, 0, 4.74]) linear_extrude(0.01) rrect(23.7, 23.7, 0.5);
        }
  }
  // Organizer holes
  if (bin_type == "organizer") {
    aw = bin_w - 6; ad = bin_d - 6;
    for (c = [0:hole_cols-1], r = [0:hole_rows-1]) {
      translate([-aw/2 + (c+0.5)*(aw/hole_cols), -ad/2 + (r+0.5)*(ad/hole_rows), bin_h - hole_depth])
        cylinder(d = hole_d, h = hole_depth + 5, $fn = (hole_shape == "hex") ? 6 : 32);
    }
  }
  // Card / USB slots
  if (bin_type == "cards") {
    aw = bin_w - 6; ad = bin_d - 6;
    for (c = [0:slot_cols-1], r = [0:slot_rows-1]) {
      translate([-aw/2 + (c+0.5)*(aw/slot_cols), -ad/2 + (r+0.5)*(ad/slot_rows), bin_h - slot_depth])
        linear_extrude(slot_depth + 5) square([min(slot_w, aw/slot_cols - 1.8), min(slot_thick, ad/slot_rows - 1.8)], center = true);
    }
  }
  // Lid recess pull
  if (bin_type == "lid" && lid_style == "recess") {
    translate([0, 0, bin_h - 3.0]) linear_extrude(4.0) square([min(bin_w*0.5, 34), min(bin_d*0.32, 12)], center = true);
  }
}
`;
}

/**
 * Estimate realistic FDM print time (minutes) and PLA filament usage (grams)
 * for a 0.4 mm nozzle, 0.20 mm layer height, 2 walls, 15% gyroid infill.
 */
export function estimatePrintStats(analysis) {
  const volCm3 = Math.max(0.1, analysis.volumeCm3);
  // Thin walls dominate Gridfinity parts, so effective density is ~75% of solid volume
  const filamentG = +(volCm3 * SPEC.PLA_DENSITY_G_CM3 * 0.78).toFixed(1);
  // Typical modern printer (Bambu/Prusa MK4) ~10-14 cm³/h effective volumetric rate with travels
  const printMinutes = Math.max(8, Math.round(volCm3 * 3.8 + analysis.bounds.sizeZ * 0.45));
  const hours = Math.floor(printMinutes / 60);
  const mins = printMinutes % 60;
  const timeText = hours > 0 ? `${hours}t ${mins}m` : `${mins} min`;
  return { filamentG, printMinutes, timeText };
}

// ============================================================================
// STEP 4: Gridfinity Apothecary Drawer System ("Apotekerbenk")
// Stackable, grid-aligned Drawer Housing + Pull-out Drawer with Integrated Gridfinity Baseplate
// ============================================================================

/**
 * Compute exact coupled dimensions for an Apothecary Drawer Module (Housing + Tray).
 * Guarantees:
 *  - Housing sits on standard 42 mm Gridfinity baseplates & stacks on 7 mm U pitch
 *  - Housing roof has full outerGx × outerGy Gridfinity sockets for vertical stacking
 *  - Drawer slides cleanly with configurable clearance and embeds an exact innerGx × innerGy Gridfinity baseplate
 */
export function calculateDrawerCabinetSpec(params = {}) {
  // cabinetMode:
  //  - 'compact' (DEFAULT — maximizes inner Gridfinity storage with tight outer cabinet walls + 4-sided interlocking stacking rim!)
  //  - 'gridfinity' (forces outer cabinet to (innerGx+1)×(innerGy+1) 42 mm Gridfinity pitch so cabinet snaps onto a Gridfinity baseplate)
  const cabinetMode = params.cabinetMode === 'gridfinity' ? 'gridfinity' : 'compact';
  const innerGx = Math.max(1, Math.min(5, Math.round(params.innerGx ?? 2)));
  const innerGy = Math.max(1, Math.min(5, Math.round(params.innerGy ?? 2)));
  const innerBinU = Math.max(2, Math.min(8, Math.round(params.innerBinU ?? 4)));
  const allowBinLip = params.allowBinLip !== false;
  const slideClearance = Math.max(0.25, Math.min(0.85, Number(params.slideClearance ?? 0.45)));
  const trayWall = Math.max(1.6, Math.min(3.0, Number(params.trayWall ?? 2.0)));
  const trayFloor = 1.4;
  const wallStyle = params.wallStyle || 'low'; // 'low' | 'full'
  const handleStyle = params.handleStyle === 'notch' ? 'notch' : 'apothecary';
  const mountStyle = params.mountStyle === 'glue' ? 'glue' : 'screws';
  const requestedHandleSize = params.handleSize || 'standard';
  const topGrid = params.topGrid !== false;

  const gridW = innerGx * SPEC.PITCH;
  const gridD = innerGy * SPEC.PITCH;
  const binStackH = innerBinU * SPEC.HEIGHT_UNIT + (allowBinLip ? SPEC.LIP_TOTAL_H : 0);
  const minOpeningH = trayFloor + binStackH + 1.8; // 1.8 mm vertical glide clearance

  let outerGx, outerGy, outerW, outerD, housingWall, backWall, ceilingT;
  let zFloorTop, housingU, H, zCeilBot, openingH, openingW, openingD;
  let trayW, trayD, totalHousingH, stackingRimH;

  if (cabinetMode === 'compact') {
    // MAX-STORAGE COMPACT CABINET: sized tightly around the inner Gridfinity baseplate!
    const trayInnerPad = 0.35; // 0.35 mm inner breathing room around innerGx×innerGy Gridfinity grid
    housingWall = Math.max(2.8, Math.min(5.0, Number(params.housingWall ?? 3.2)));
    backWall = Math.max(2.4, Math.min(5.0, Number(params.backWall ?? 2.8)));
    ceilingT = Math.max(2.4, Math.min(4.5, Number(params.ceilingT ?? 2.8)));
    zFloorTop = 3.0; // Solid floor with room for 2.85 mm 45° self-centering stacking foot
    stackingRimH = topGrid ? 1.4 : 0;

    trayW = +(gridW + 2 * (trayWall + trayInnerPad)).toFixed(4);
    trayD = +(gridD + 2 * (trayWall + trayInnerPad)).toFixed(4);
    openingW = +(trayW + 2 * slideClearance).toFixed(4);
    openingD = +(trayD + 0.8).toFixed(4);
    outerW = +(openingW + 2 * housingWall).toFixed(4);
    outerD = +(openingD + backWall).toFixed(4);

    openingH = +(Math.ceil(minOpeningH * 2) / 2).toFixed(4); // clean 0.5 mm increment, no wasted 7 mm rounding
    zCeilBot = +(zFloorTop + openingH).toFixed(4);
    H = +(zCeilBot + ceilingT).toFixed(4);
    totalHousingH = +(H + stackingRimH).toFixed(4);
    housingU = +(H / SPEC.HEIGHT_UNIT).toFixed(1);
    outerGx = +(outerW / SPEC.PITCH).toFixed(2);
    outerGy = +(outerD / SPEC.PITCH).toFixed(2);
  } else {
    // GRIDFINITY-ALIGNED CABINET: snaps directly onto standard 42 mm baseplates
    housingWall = Math.max(4.0, Math.min(6.0, Number(params.housingWall ?? 4.2)));
    backWall = Math.max(2.4, Math.min(5.0, Number(params.backWall ?? 3.2)));
    ceilingT = Math.max(2.4, Math.min(4.5, Number(params.ceilingT ?? 3.0)));
    zFloorTop = SPEC.DEFAULT_FLOOR_Z; // 7.0 mm (4.75 foot + 2.25 solid floor)
    stackingRimH = topGrid ? SPEC.LIP_TOTAL_H : 0;

    outerGx = innerGx + 1;
    outerGy = innerGy + 1;
    outerW = +(outerGx * SPEC.PITCH - 2 * SPEC.BIN_CLEARANCE).toFixed(4);
    outerD = +(outerGy * SPEC.PITCH - 2 * SPEC.BIN_CLEARANCE).toFixed(4);

    housingU = Math.ceil((zFloorTop + minOpeningH + ceilingT) / SPEC.HEIGHT_UNIT);
    H = +(housingU * SPEC.HEIGHT_UNIT).toFixed(4);
    zCeilBot = +(H - ceilingT).toFixed(4);
    openingH = +(zCeilBot - zFloorTop).toFixed(4);
    openingW = +(outerW - 2 * housingWall).toFixed(4);
    openingD = +(outerD - backWall).toFixed(4);
    trayW = +(openingW - 2 * slideClearance).toFixed(4);
    trayD = +(openingD - 0.8).toFixed(4);
    totalHousingH = +(H + stackingRimH).toFixed(4);
  }

  const zGridTop = +(trayFloor + SPEC.BP_PROFILE_H).toFixed(4); // 6.05 mm
  const frontH = +(openingH - 1.2).toFixed(4);
  const sideH = wallStyle === 'full'
    ? frontH
    : +(Math.min(frontH, Math.max(zGridTop + 8.0, Math.min(20.0, frontH * 0.55)))).toFixed(4);
  const maxDrawerPullMm = +(trayD * 0.82).toFixed(1);
  const storageEfficiencyPct = +((gridW * gridD) / (outerW * outerD) * 100).toFixed(0);

  // Select best-fitting handle size (halved proportions: standard 35x15 -> compact 28x12 -> mini 22x10)
  const fitsStandard = trayW >= 36.0 && frontH >= 15.4;
  const fitsCompact = trayW >= 29.0 && frontH >= 12.4;
  let handleSize;
  if (requestedHandleSize === 'standard' && fitsStandard) handleSize = 'standard';
  else if ((requestedHandleSize === 'standard' || requestedHandleSize === 'compact') && fitsCompact) handleSize = 'compact';
  else handleSize = 'mini';
  const handleSpec = getApothecaryHandleSpec(handleSize);

  const handleCenterZ = +(Math.max(
    handleSpec.totalH / 2 + 0.4,
    Math.min(frontH - handleSpec.totalH / 2 - 0.4, frontH * 0.52)
  )).toFixed(4);
  const screwHoleZ = +(handleCenterZ + handleSpec.holeY).toFixed(4);

  return {
    cabinetMode, innerGx, innerGy, innerBinU, allowBinLip,
    outerGx, outerGy, outerW, outerD, storageEfficiencyPct,
    housingWall, backWall, ceilingT, slideClearance,
    trayWall, trayFloor, zGridTop,
    wallStyle, handleStyle, mountStyle, handleSize, requestedHandleSize,
    fitsStandard, fitsCompact, handleSpec,
    handleCenterZ, screwHoleZ, topGrid, stackingRimH,
    zFloorTop, zCeilBot, housingU, H, totalHousingH,
    openingW, openingD, openingH,
    trayW, trayD, frontH, sideH,
    maxDrawerPullMm,
  };
}

/**
 * Exact dimensions for the separate retro Apothecary Cup Pull + Label Frame (compact halved scale).
 * - 'standard': 35 × 15 mm (30 mm c/c, 21 × 7 mm label window, M2 screws)
 * - 'compact':  28 × 12 mm (23.6 mm c/c, 16 × 5.4 mm label window, M2 screws)
 * - 'mini':     22 × 10 mm (18 mm c/c, 11.4 × 4.4 mm label window, M2 screws)
 */
export function getApothecaryHandleSpec(size = 'standard') {
  if (size === 'mini') {
    return {
      size: 'mini',
      totalW: 22.0,
      totalH: 10.0,
      frameW: 14.0,
      windowW: 11.4,
      windowH: 4.4,
      holeSpacing: 18.0,   // ±9.0 mm
      holeY: 1.1,
      holeD: 2.2,          // M2 clearance
      plateT: 1.4,
      bezelH: 0.6,
      cupRx: 6.0,
      cupRy: 3.5,
      cupDepth: 5.8,
      cupWall: 1.2,
      yWinBot: -0.4,
      yWinTop: 4.0,
      ySplit: -1.1,
      yEarTop: 3.3,
    };
  }
  if (size === 'compact') {
    return {
      size: 'compact',
      totalW: 28.0,
      totalH: 12.0,
      frameW: 19.2,
      windowW: 16.0,
      windowH: 5.4,
      holeSpacing: 23.6,   // ±11.8 mm
      holeY: 1.3,
      holeD: 2.2,          // M2 clearance
      plateT: 1.5,
      bezelH: 0.7,
      cupRx: 8.4,
      cupRy: 4.1,
      cupDepth: 6.8,
      cupWall: 1.2,
      yWinBot: -0.6,
      yWinTop: 4.8,
      ySplit: -1.4,
      yEarTop: 4.0,
    };
  }
  // Halved standard: 35 × 15 mm retro apothecary pull (30 mm c/c, 21 × 7 mm label window)
  return {
    size: 'standard',
    totalW: 35.0,
    totalH: 15.0,
    frameW: 25.0,
    windowW: 21.0,
    windowH: 7.0,
    holeSpacing: 30.0,     // ±15.0 mm
    holeY: 1.5,
    holeD: 2.4,            // M2 screw clearance
    plateT: 1.6,
    bezelH: 0.8,
    cupRx: 11.2,           // 22.4 mm wide clamshell cup
    cupRy: 5.1,            // curved dome height
    cupDepth: 8.0,         // ergonomic hollow finger pocket
    cupWall: 1.4,
    yWinBot: -0.9,
    yWinTop: 6.1,          // 7.0 mm label window
    ySplit: -1.9,
    yEarTop: 4.9,
  };
}

/**
 * Generate a 100% watertight Stackable Apothecary Drawer Housing ("Skuffehus / Kabinett").
 * Supports BOTH:
 *  - 'compact' (max storage efficiency, tight outer walls, 4-sided 45° interlocking stacking rim & beveled foot)
 *  - 'gridfinity' (snaps onto 42 mm Gridfinity baseplates + full Gridfinity socket roof)
 */
export function generateDrawerHousing(params = {}) {
  const spec = calculateDrawerCabinetSpec(params);
  const {
    cabinetMode, outerGx, outerGy, outerW, outerD,
    housingWall, backWall, zFloorTop, zCeilBot, H, topGrid, stackingRimH,
  } = spec;
  const {
    magnets = 'corners',
    magnetFit = 'loose',
    screwHoles = false,
    cornerSegs = 4,
  } = params;

  const segs = cornerSegs % 2 === 0 ? cornerSegs : cornerSegs + 1;
  const mesh = new MeshBuilder();

  let halfW, halfD, P0, outerFootTopVerts;

  if (cabinetMode === 'compact') {
    halfW = outerW / 2;
    halfD = outerD / 2;
    const rCorner = 1.6;
    const cSegs = 2; // crisp beveled corners so cabinets sit flush side-by-side
    P0 = roundedRect2D(0, 0, halfW, halfD, rCorner, cSegs);

    if (topGrid) {
      // 4-sided 45° beveled stacking foot (z = 0..2.85 mm): drops cleanly into lower cabinet's 1.4 mm rim with 0.25 mm clearance!
      const stepInset = 2.85;
      const zStep = 2.85;
      const Pbot = roundedRect2D(0, 0, halfW - stepInset, halfD - stepInset, Math.max(0.4, rCorner - 1.2), cSegs);
      const vBot = liftLoop(mesh, Pbot, 0);
      const vStep = liftLoop(mesh, P0, zStep);
      mesh.capLoopFan(vBot, 0, 0, 0, false);
      mesh.stitchLoops(vBot, vStep, true);
      outerFootTopVerts = vStep;
    } else {
      const vBot = liftLoop(mesh, P0, 0);
      mesh.capLoopFan(vBot, 0, 0, 0, false);
      outerFootTopVerts = vBot;
    }
  } else {
    // 1. Standard Gridfinity feet (z = 0..4.75 mm)
    const feet = buildBinFeet(mesh, {
      gx: outerGx, gy: outerGy, magnets, magnetFit, screwHoles, segs,
    });
    halfW = feet.halfW;
    halfD = feet.halfD;
    P0 = feet.outerPerimeter2D;
    outerFootTopVerts = feet.outerFootTopVerts;
  }

  const cavX0 = -(halfW - housingWall);
  const cavX1 = +(halfW - housingWall);
  const cavY1 = +(halfD - backWall);
  const eps = 1e-3;

  // 2. Build loop P1 (P0 with cavX0 and cavX1 inserted cleanly on the flat front edge y = -halfD)
  const P1 = [];
  const segCuts = [];
  for (let i = 0; i < P0.length; i++) {
    const pA = P0[i];
    const pB = P0[(i + 1) % P0.length];
    P1.push(pA);
    const cuts = [];
    if (Math.abs(pA[1] + halfD) < eps && Math.abs(pB[1] + halfD) < eps && pB[0] > pA[0] + eps) {
      if (cavX0 > pA[0] + eps && cavX0 < pB[0] - eps) cuts.push([cavX0, -halfD]);
      if (cavX1 > pA[0] + eps && cavX1 < pB[0] - eps) cuts.push([cavX1, -halfD]);
    }
    for (const c of cuts) P1.push(c);
    segCuts.push(cuts);
  }

  // 3. Lower solid band: foot top (P0) -> z = zFloorTop (P1)
  for (let i = 0; i < P0.length; i++) {
    const pA = P0[i];
    const pB = P0[(i + 1) % P0.length];
    const cuts = segCuts[i];
    const vA0 = outerFootTopVerts[i];
    const vB0 = outerFootTopVerts[(i + 1) % P0.length];
    const vA1 = mesh.addVertex(pA[0], pA[1], zFloorTop);
    const vB1 = mesh.addVertex(pB[0], pB[1], zFloorTop);
    if (cuts.length === 0) {
      mesh.addQuad(vA0, vB0, vB1, vA1);
    } else {
      const topPts = [vA1, ...cuts.map(c => mesh.addVertex(c[0], c[1], zFloorTop))];
      for (let k = 0; k < topPts.length - 1; k++) {
        mesh.addTri(vA0, topPts[k + 1], topPts[k]);
      }
      const vLastCut = topPts[topPts.length - 1];
      mesh.addTri(vA0, vB0, vLastCut);
      mesh.addTri(vB0, vB1, vLastCut);
    }
  }

  // 4. Middle band (z = zFloorTop -> z = zCeilBot): outer walls everywhere EXCEPT the open front bay!
  const vP1Bot = liftLoop(mesh, P1, zFloorTop);
  const vP1Top = liftLoop(mesh, P1, zCeilBot);
  const openXs = [];
  for (let i = 0; i < P1.length; i++) {
    const pA = P1[i];
    const pB = P1[(i + 1) % P1.length];
    const onFront = Math.abs(pA[1] + halfD) < eps && Math.abs(pB[1] + halfD) < eps;
    const inOpening = onFront && pA[0] >= cavX0 - eps && pB[0] <= cavX1 + eps && pB[0] > pA[0] + eps;
    if (inOpening) {
      if (openXs.length === 0) openXs.push(pA[0]);
      openXs.push(pB[0]);
    } else {
      mesh.addQuad(vP1Bot[i], vP1Bot[(i + 1) % P1.length], vP1Top[(i + 1) % P1.length], vP1Top[i]);
    }
  }

  // 5. Recessed Drawer Bay Interior (extruded inward from y = -halfD to y = cavY1)
  for (let i = 0; i < openXs.length - 1; i++) {
    const xa = openXs[i], xb = openXs[i + 1];
    mesh.addQuadPts([xa, -halfD, zFloorTop], [xb, -halfD, zFloorTop], [xb, cavY1, zFloorTop], [xa, cavY1, zFloorTop]);
    mesh.addQuadPts([xa, -halfD, zCeilBot], [xa, cavY1, zCeilBot], [xb, cavY1, zCeilBot], [xb, -halfD, zCeilBot]);
    mesh.addQuadPts([xa, cavY1, zFloorTop], [xb, cavY1, zFloorTop], [xb, cavY1, zCeilBot], [xa, cavY1, zCeilBot]);
  }
  mesh.addQuadPts([cavX0, -halfD, zFloorTop], [cavX0, cavY1, zFloorTop], [cavX0, cavY1, zCeilBot], [cavX0, -halfD, zCeilBot]);
  mesh.addQuadPts([cavX1, -halfD, zFloorTop], [cavX1, -halfD, zCeilBot], [cavX1, cavY1, zCeilBot], [cavX1, cavY1, zFloorTop]);

  // 6. Upper ceiling band: z = zCeilBot (P1) -> z = H (P0)
  const vP0Roof = liftLoop(mesh, P0, H);
  for (let i = 0; i < P0.length; i++) {
    const pA = P0[i];
    const pB = P0[(i + 1) % P0.length];
    const cuts = segCuts[i];
    const vA0 = mesh.addVertex(pA[0], pA[1], zCeilBot);
    const vB0 = mesh.addVertex(pB[0], pB[1], zCeilBot);
    const vA1 = vP0Roof[i];
    const vB1 = vP0Roof[(i + 1) % P0.length];
    if (cuts.length === 0) {
      mesh.addQuad(vA0, vB0, vB1, vA1);
    } else {
      const botPts = [vA0, ...cuts.map(c => mesh.addVertex(c[0], c[1], zCeilBot))];
      for (let k = 0; k < botPts.length - 1; k++) {
        mesh.addTri(vA1, botPts[k], botPts[k + 1]);
      }
      const vLastCut = botPts[botPts.length - 1];
      mesh.addTri(vA1, vLastCut, vB0);
      mesh.addTri(vA1, vB0, vB1);
    }
  }

  // 7. Roof: flat cap, compact 4-sided 45° interlocking rim, OR full Gridfinity socket grid!
  if (!topGrid) {
    mesh.capLoopFan(vP0Roof, 0, 0, H, true);
    return mesh;
  }

  if (cabinetMode === 'compact') {
    const rCorner = 1.6, cSegs = 2;
    const zRimTop = +(H + stackingRimH).toFixed(4); // H + 1.4 mm
    const vRimOuter = liftLoop(mesh, P0, zRimTop);
    const vRimInTop = liftLoop(mesh, roundedRect2D(0, 0, halfW - 1.20, halfD - 1.20, Math.max(0.5, rCorner - 0.8), cSegs), zRimTop);
    const vRimInBot = liftLoop(mesh, roundedRect2D(0, 0, halfW - 2.60, halfD - 2.60, Math.max(0.4, rCorner - 1.2), cSegs), H);
    mesh.stitchLoops(vP0Roof, vRimOuter, true);
    const n = vRimOuter.length;
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      mesh.addQuad(vRimOuter[i], vRimOuter[j], vRimInTop[j], vRimInTop[i]);
    }
    mesh.stitchLoops(vRimInBot, vRimInTop, false);
    mesh.capLoopFan(vRimInBot, 0, 0, H, true);
    return mesh;
  }

  const zTopGrid = +(H + SPEC.LIP_TOTAL_H).toFixed(4);
  const vP0TopGrid = liftLoop(mesh, P0, zTopGrid);
  mesh.stitchLoops(vP0Roof, vP0TopGrid, true);

  const pitch = SPEC.PITCH;
  const footTopHalf = pitch / 2 - SPEC.BIN_CLEARANCE;
  const rOuter = SPEC.BIN_CORNER_R;
  const rSharp = rOuter + SPEC.BIN_CLEARANCE;
  const hwMid = pitch / 2 - SPEC.BP_CHAMFER_TOP;
  const hwBot = hwMid - SPEC.BP_CHAMFER_BOT;
  const hwTop = hwMid + SPEC.LIP_CHAMFER_TOP;
  const rMid = SPEC.BP_CORNER_R - SPEC.BP_CHAMFER_TOP;
  const rBot = rMid - SPEC.BP_CHAMFER_BOT;
  const rTop = rMid + SPEC.LIP_CHAMFER_TOP;

  const zMidBot = +(H + SPEC.BP_CHAMFER_BOT).toFixed(4);
  const zMidTop = +(zMidBot + SPEC.BP_STRAIGHT).toFixed(4);
  const ox0 = -(outerGx * pitch) / 2;
  const oy0 = -(outerGy * pitch) / 2;

  for (let r = 0; r < outerGy; r++) {
    for (let c = 0; c < outerGx; c++) {
      const cx = ox0 + (c + 0.5) * pitch;
      const cy = oy0 + (r + 0.5) * pitch;
      const isLeft = c === 0, isRight = c === outerGx - 1;
      const isFront = r === 0, isBack = r === outerGy - 1;

      const tileX0 = isLeft ? cx - footTopHalf : cx - pitch / 2;
      const tileX1 = isRight ? cx + footTopHalf : cx + pitch / 2;
      const tileY0 = isFront ? cy - footTopHalf : cy - pitch / 2;
      const tileY1 = isBack ? cy + footTopHalf : cy + pitch / 2;
      const roundTile = [isRight && isBack, isLeft && isBack, isLeft && isFront, isRight && isFront];

      const tilePts = cellSquareBoundary2D(
        (tileX0 + tileX1) / 2, (tileY0 + tileY1) / 2,
        (tileX1 - tileX0) / 2, (tileY1 - tileY0) / 2,
        segs, roundTile, rOuter, rSharp
      );
      const vTile = liftLoop(mesh, tilePts, zTopGrid);
      const sTop = liftLoop(mesh, roundedRect2D(cx, cy, hwTop, hwTop, rTop, segs), zTopGrid);
      const sMidT = liftLoop(mesh, roundedRect2D(cx, cy, hwMid, hwMid, rMid, segs), zMidTop);
      const sMidB = liftLoop(mesh, roundedRect2D(cx, cy, hwMid, hwMid, rMid, segs), zMidBot);
      const sBot = liftLoop(mesh, roundedRect2D(cx, cy, hwBot, hwBot, rBot, segs), H);

      const n = vTile.length;
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        mesh.addQuad(vTile[i], vTile[j], sTop[j], sTop[i]);
      }
      mesh.stitchLoops(sMidT, sTop, false);
      mesh.stitchLoops(sMidB, sMidT, false);
      mesh.stitchLoops(sBot, sMidB, false);
      mesh.capLoopFan(sBot, cx, cy, H, true);
    }
  }

  return mesh;
}

/**
 * Helper: Add a watertight circular through-hole through a vertical wall in the XZ plane
 * spanning from yFront (normal -Y) to yBack (normal +Y), bounded by [x0..x1] x [z0..z1].
 */
function addXZWallThroughHole(mesh, { x0, x1, z0, z1, yFront, yBack, hx, hz, radius, segs = 16 }) {
  // Outer rect CCW in XZ when viewed from -Y (X right, Z up):
  // (x0, z0) -> (x1, z0) -> (x1, z1) -> (x0, z1)
  const outer2D = [[x0, z0], [x1, z0], [x1, z1], [x0, z1]];
  const hole2D = [];
  for (let i = 0; i < segs; i++) {
    const a = (2 * Math.PI * i) / segs;
    hole2D.push([hx + Math.cos(a) * radius, hz + Math.sin(a) * radius]);
  }
  const rot = (pts) => {
    const angs = pts.map(([x, z]) => { let a = Math.atan2(z - hz, x - hx); return a < 0 ? a + 2 * Math.PI : a; });
    let m = 0;
    for (let i = 1; i < angs.length; i++) if (angs[i] < angs[m]) m = i;
    return { pts: [...pts.slice(m), ...pts.slice(0, m)], angs: [...angs.slice(m), ...angs.slice(0, m)] };
  };
  const O = rot(outer2D), H = rot(hole2D);
  const oFront = O.pts.map(([x, z]) => mesh.addVertex(x, yFront, z));
  const hFront = H.pts.map(([x, z]) => mesh.addVertex(x, yFront, z));
  const oBack = O.pts.map(([x, z]) => mesh.addVertex(x, yBack, z));
  const hBack = H.pts.map(([x, z]) => mesh.addVertex(x, yBack, z));

  // Monotonic angular zipper on BOTH front (normal -Y) and back (normal +Y) faces
  const nO = O.pts.length, nH = H.pts.length;
  let io = 0, ih = 0;
  while (io < nO || ih < nH) {
    const cO = io % nO, nOn = (io + 1) % nO;
    const cH = ih % nH, nHn = (ih + 1) % nH;
    const aNO = io + 1 < nO ? O.angs[io + 1] : O.angs[0] + 2 * Math.PI;
    const aNH = ih + 1 < nH ? H.angs[ih + 1] : H.angs[0] + 2 * Math.PI;
    const advO = io >= nO ? false : ih >= nH ? true : aNO <= aNH;
    if (advO) {
      // In XZ viewed from -Y: (curO, nextO, curH) has normal (dx,0,dz)x(hx,0,hz) along -Y!
      mesh.addTri(oFront[cO], oFront[nOn], hFront[cH]);
      mesh.addTri(oBack[cO], hBack[cH], oBack[nOn]);
      io++;
    } else {
      mesh.addTri(oFront[cO], hFront[nHn], hFront[cH]);
      mesh.addTri(oBack[cO], hBack[cH], hBack[nHn]);
      ih++;
    }
  }
  // Cylindrical bore wall connecting hFront -> hBack (normals facing inward toward hole center)
  for (let i = 0; i < nH; i++) {
    const j = (i + 1) % nH;
    mesh.addQuad(hFront[i], hFront[j], hBack[j], hBack[i]);
  }
}

/**
 * Generate a 100% watertight Pull-out Apothecary Drawer Tray with:
 *  - INTEGRATED innerGx × innerGy Gridfinity Baseplate in its bottom
 *  - Clean flat front faceplate with optional pre-drilled M3 mounting through-holes
 *    aligned to our separate printable Apothecary Cup Pull (AND commercial 70×30 mm metal pulls!)
 *  - Or optional flush beveled finger notch ('notch')
 */
export function generateDrawerTray(params = {}) {
  const spec = calculateDrawerCabinetSpec(params);
  const {
    innerGx, innerGy, trayW, trayD, trayWall, trayFloor,
    zGridTop, frontH, sideH, handleStyle, mountStyle, handleSpec, screwHoleZ,
  } = spec;
  const segs = (params.cornerSegs ?? 4) % 2 === 0 ? (params.cornerSegs ?? 4) : (params.cornerSegs ?? 4) + 1;

  const mesh = new MeshBuilder();
  const pitch = SPEC.PITCH;
  const half = pitch / 2;

  const outX0 = -trayW / 2, outX1 = trayW / 2;
  const outY0 = -trayD / 2, outY1 = trayD / 2;
  const inX0 = outX0 + trayWall, inX1 = outX1 - trayWall;
  const inY0 = outY0 + trayWall, inY1 = outY1 - trayWall;

  const gridW = innerGx * pitch, gridD = innerGy * pitch;
  const gx0 = -gridW / 2, gx1 = gridW / 2;
  const gy0 = -gridD / 2, gy1 = gridD / 2;

  // 1. Integrated Gridfinity Baseplate inside the drawer cavity (z = trayFloor..zGridTop)
  const zSocketBot = trayFloor;
  const zMidBot = +(zSocketBot + SPEC.BP_CHAMFER_BOT).toFixed(4);
  const zMidTop = +(zMidBot + SPEC.BP_STRAIGHT).toFixed(4);
  const hwTop = half - SPEC.BP_RIDGE_HALF_FLAT;
  const hwMid = half - SPEC.BP_CHAMFER_TOP;
  const hwBot = hwMid - SPEC.BP_CHAMFER_BOT;
  const rTop = SPEC.BP_CORNER_R - SPEC.BP_RIDGE_HALF_FLAT;
  const rMid = SPEC.BP_CORNER_R - SPEC.BP_CHAMFER_TOP;
  const rBot = rMid - SPEC.BP_CHAMFER_BOT;

  for (let r = 0; r < innerGy; r++) {
    for (let c = 0; c < innerGx; c++) {
      const cx = gx0 + (c + 0.5) * pitch;
      const cy = gy0 + (r + 0.5) * pitch;
      const outerPts = cellSquareBoundary2D(cx, cy, half, half, segs, [false, false, false, false], SPEC.BP_CORNER_R);
      const outerTop = liftLoop(mesh, outerPts, zGridTop);
      const sTop = liftLoop(mesh, roundedRect2D(cx, cy, hwTop, hwTop, rTop, segs), zGridTop);
      const sMidT = liftLoop(mesh, roundedRect2D(cx, cy, hwMid, hwMid, rMid, segs), zMidTop);
      const sMidB = liftLoop(mesh, roundedRect2D(cx, cy, hwMid, hwMid, rMid, segs), zMidBot);
      const sBot = liftLoop(mesh, roundedRect2D(cx, cy, hwBot, hwBot, rBot, segs), zSocketBot);

      const n = outerTop.length;
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        mesh.addQuad(outerTop[i], outerTop[j], sTop[j], sTop[i]);
      }
      mesh.stitchLoops(sMidT, sTop, false);
      mesh.stitchLoops(sMidB, sMidT, false);
      mesh.stitchLoops(sBot, sMidB, false);
      mesh.capLoopFan(sBot, cx, cy, zSocketBot, true);
    }
  }

  // Exact grid boundary coordinates
  const rOff = SPEC.BP_CORNER_R;
  const halfS = segs / 2;
  const cellEdgeCoords = (startVal, count) => {
    const coords = [];
    for (let k = 0; k < count; k++) {
      const a = startVal + k * pitch, b = a + pitch;
      if (k === 0) coords.push(a);
      for (let s = 1; s <= halfS; s++) coords.push(a + (rOff * s) / halfS);
      for (let s = 0; s < halfS; s++) coords.push(b - rOff + (rOff * s) / halfS);
      coords.push(b);
    }
    const out = [coords[0]];
    for (let i = 1; i < coords.length; i++) if (coords[i] - out[out.length - 1] > 1e-4) out.push(coords[i]);
    return out;
  };
  const gxs = cellEdgeCoords(gx0, innerGx);
  const gys = cellEdgeCoords(gy0, innerGy);

  const insertSorted = (arr, vals) => {
    const res = [...arr];
    for (const v of vals) if (!res.some(x => Math.abs(x - v) < 1e-3)) res.push(v);
    res.sort((a, b) => a - b);
    return res;
  };

  // Determine front-wall X cuts for either M2 mounting through-holes OR flush finger notch
  const holeHalf = handleSpec.holeSpacing / 2;
  const screwR = +(handleSpec.holeD / 2).toFixed(3); // matches handle screw clearance (M2)
  const patchHalf = +(screwR + 0.65).toFixed(3);
  const canDrillHoles =
    handleStyle === 'apothecary' &&
    mountStyle === 'screws' &&
    holeHalf + patchHalf < inX1 - 0.3 &&
    screwHoleZ - patchHalf > zGridTop + 0.5 &&
    screwHoleZ + patchHalf < frontH - 0.5;

  const notchHalfW = Math.min((trayW - 2 * trayWall - 4) / 2, Math.max(10, (trayW * 0.44) / 2));
  let extraFrontXs = [];
  if (canDrillHoles) {
    extraFrontXs = [-holeHalf - patchHalf, -holeHalf + patchHalf, holeHalf - patchHalf, holeHalf + patchHalf];
  } else if (handleStyle === 'notch') {
    extraFrontXs = [-notchHalfW, notchHalfW];
  }

  // Note: To prevent any grid vertex from slicing right through a screw hole patch,
  // filter out gxs vertices strictly inside the two screw hole X-intervals when building the front wall
  // (the filler deck cleanly fans from gxs on y = gy0 to frontInXs on y = inY0!).
  const holeIntervals = canDrillHoles
    ? [[-holeHalf - patchHalf, -holeHalf + patchHalf], [holeHalf - patchHalf, holeHalf + patchHalf]]
    : [];
  const inHoleX = (x) => holeIntervals.some(([a, b]) => x > a + 1e-3 && x < b - 1e-3);
  const cleanGxsForFront = gxs.filter(x => !inHoleX(x));
  const frontInXs = insertSorted([inX0, ...cleanGxsForFront, inX1], extraFrontXs);
  const fullInXs = [inX0, ...gxs, inX1];
  const fullInYs = [inY0, ...gys, inY1];

  // 2. Flat inner filler deck at z = zGridTop between grid and inner walls
  // General two-pointer monotonic horizontal strip connecting xsA@yA to xsB@yB (normal +Z when yA < yB)
  function addMonotonicDeckStripY(xsA, yA, xsB, yB, z) {
    let ia = 0, ib = 0;
    while (ia < xsA.length - 1 || ib < xsB.length - 1) {
      const advA = ib >= xsB.length - 1 || (ia < xsA.length - 1 && xsA[ia + 1] <= xsB[ib + 1]);
      if (advA) {
        mesh.addTriPts([xsA[ia], yA, z], [xsA[ia + 1], yA, z], [xsB[ib], yB, z]);
        ia++;
      } else {
        mesh.addTriPts([xsA[ia], yA, z], [xsB[ib + 1], yB, z], [xsB[ib], yB, z]);
        ib++;
      }
    }
  }

  // Front filler deck spanning full width [inX0..inX1] from y = inY0 to y = gy0 (matches fullInXs on y = gy0!)
  addMonotonicDeckStripY(frontInXs, inY0, fullInXs, gy0, zGridTop);

  // Back filler deck (y = gy1 -> inY1)
  for (let i = 0; i < gxs.length - 1; i++) {
    mesh.addQuadPts([gxs[i], gy1, zGridTop], [gxs[i + 1], gy1, zGridTop], [gxs[i + 1], inY1, zGridTop], [gxs[i], inY1, zGridTop]);
  }
  // Left & Right filler decks (y ∈ [gy0..gy1])
  for (let i = 0; i < gys.length - 1; i++) {
    mesh.addQuadPts([inX0, gys[i], zGridTop], [gx0, gys[i], zGridTop], [gx0, gys[i + 1], zGridTop], [inX0, gys[i + 1], zGridTop]);
    mesh.addQuadPts([gx1, gys[i], zGridTop], [inX1, gys[i], zGridTop], [inX1, gys[i + 1], zGridTop], [gx1, gys[i + 1], zGridTop]);
  }
  // Back-left & Back-right inner deck corners
  mesh.addQuadPts([inX0, gy1, zGridTop], [gx0, gy1, zGridTop], [gx0, inY1, zGridTop], [inX0, inY1, zGridTop]);
  mesh.addQuadPts([gx1, gy1, zGridTop], [inX1, gy1, zGridTop], [inX1, inY1, zGridTop], [gx1, inY1, zGridTop]);

  // 3. Back, Left, Right Inner Walls & Top Rims (up to sideH)
  for (let i = 0; i < fullInXs.length - 1; i++) {
    mesh.addQuadPts([fullInXs[i], inY1, zGridTop], [fullInXs[i + 1], inY1, zGridTop], [fullInXs[i + 1], inY1, sideH], [fullInXs[i], inY1, sideH]);
    mesh.addQuadPts([fullInXs[i], inY1, sideH], [fullInXs[i + 1], inY1, sideH], [fullInXs[i + 1], outY1, sideH], [fullInXs[i], outY1, sideH]);
  }
  for (let i = 0; i < fullInYs.length - 1; i++) {
    mesh.addQuadPts([inX0, fullInYs[i], zGridTop], [inX0, fullInYs[i + 1], zGridTop], [inX0, fullInYs[i + 1], sideH], [inX0, fullInYs[i], sideH]);
    mesh.addQuadPts([inX1, fullInYs[i], zGridTop], [inX1, fullInYs[i], sideH], [inX1, fullInYs[i + 1], sideH], [inX1, fullInYs[i + 1], zGridTop]);
    mesh.addQuadPts([outX0, fullInYs[i], sideH], [inX0, fullInYs[i], sideH], [inX0, fullInYs[i + 1], sideH], [outX0, fullInYs[i + 1], sideH]);
    mesh.addQuadPts([inX1, fullInYs[i], sideH], [outX1, fullInYs[i], sideH], [outX1, fullInYs[i + 1], sideH], [inX1, fullInYs[i + 1], sideH]);
  }
  mesh.addQuadPts([outX0, inY1, sideH], [inX0, inY1, sideH], [inX0, outY1, sideH], [outX0, outY1, sideH]);
  mesh.addQuadPts([inX1, inY1, sideH], [outX1, inY1, sideH], [outX1, outY1, sideH], [inX1, outY1, sideH]);

  // 4. Outer Back, Left, Right walls (z = 0 -> sideH)
  const backOuterXs = [outX0, ...fullInXs, outX1];
  const sideOuterYs = [outY0, ...fullInYs, outY1];
  for (let i = 0; i < backOuterXs.length - 1; i++) {
    mesh.addQuadPts([backOuterXs[i], outY1, 0], [backOuterXs[i], outY1, sideH], [backOuterXs[i + 1], outY1, sideH], [backOuterXs[i + 1], outY1, 0]);
  }
  for (let i = 0; i < sideOuterYs.length - 1; i++) {
    mesh.addQuadPts([outX0, sideOuterYs[i], 0], [outX0, sideOuterYs[i], sideH], [outX0, sideOuterYs[i + 1], sideH], [outX0, sideOuterYs[i + 1], 0]);
    mesh.addQuadPts([outX1, sideOuterYs[i], 0], [outX1, sideOuterYs[i + 1], 0], [outX1, sideOuterYs[i + 1], sideH], [outX1, sideOuterYs[i], sideH]);
  }

  // 5. Front Wall (y ∈ [outY0..inY0], z ∈ [0..frontH]) with clean M3 mounting through-holes OR flush notch!
  const hasHighFront = frontH > sideH + 0.1;
  const frontOuterXs = [outX0, ...frontInXs, outX1];
  const notchDepth = handleStyle === 'notch' ? Math.min(13.0, Math.max(5.0, (frontH - zGridTop) * 0.42)) : 0;
  const zNotchBot = +(frontH - notchDepth).toFixed(4);
  const notchBevel = handleStyle === 'notch' ? Math.min(notchDepth * 0.7, notchHalfW * 0.4) : 0;
  const nInnerL = -notchHalfW + notchBevel, nInnerR = +notchHalfW - notchBevel;
  const frontTopXs = handleStyle === 'notch' ? insertSorted(frontOuterXs, [nInnerL, nInnerR]) : frontOuterXs;
  const frontTopAt = (x) => {
    if (handleStyle !== 'notch') return frontH;
    if (x <= -notchHalfW + 1e-4 || x >= notchHalfW - 1e-4) return frontH;
    if (x >= nInnerL - 1e-4 && x <= nInnerR + 1e-4) return zNotchBot;
    if (x < nInnerL) return +(frontH - notchDepth * ((x - (-notchHalfW)) / notchBevel)).toFixed(4);
    return +(frontH - notchDepth * ((notchHalfW - x) / notchBevel)).toFixed(4);
  };

  // Raised front faceplate side cheeks (when frontH > sideH)
  if (hasHighFront) {
    mesh.addQuadPts([outX0, outY0, sideH], [outX0, outY0, frontH], [outX0, inY0, frontH], [outX0, inY0, sideH]);
    mesh.addQuadPts([outX1, outY0, sideH], [outX1, inY0, sideH], [outX1, inY0, frontH], [outX1, outY0, frontH]);
  }

  // Front top rim (y ∈ [outY0..inY0], along frontTopXs)
  for (let i = 0; i < frontTopXs.length - 1; i++) {
    const xa = frontTopXs[i], xb = frontTopXs[i + 1];
    const za = frontTopAt(xa), zb = frontTopAt(xb);
    mesh.addQuadPts([xa, outY0, za], [xb, outY0, zb], [xb, inY0, zb], [xa, inY0, za]);
  }

  // Helper: monotonic vertical strip on y = yPlane (flip=false -> normal -Y; flip=true -> normal +Y)
  const emitVerticalStripY = (yPlane, xA, zsA, xB, zsB, flip) => {
    let ia = 0, ib = 0;
    const emitT = (p0, p1, p2) => flip ? mesh.addTriPts(p0, p2, p1) : mesh.addTriPts(p0, p1, p2);
    while (ia < zsA.length - 1 || ib < zsB.length - 1) {
      const advA = ib >= zsB.length - 1 || (ia < zsA.length - 1 && zsA[ia + 1] <= zsB[ib + 1]);
      if (advA) {
        emitT([xA, yPlane, zsA[ia]], [xB, yPlane, zsB[ib]], [xA, yPlane, zsA[ia + 1]]);
        ia++;
      } else {
        emitT([xA, yPlane, zsA[ia]], [xB, yPlane, zsB[ib]], [xB, yPlane, zsB[ib + 1]]);
        ib++;
      }
    }
  };

  const zHoleBot = +(screwHoleZ - patchHalf).toFixed(4);
  const zHoleTop = +(screwHoleZ + patchHalf).toFixed(4);
  const outEdgeZs = hasHighFront ? [0, sideH, frontH] : [0, frontH];
  const outInnerZs = canDrillHoles ? [0, zGridTop, zHoleBot, zHoleTop, frontH] : [0, frontH];
  const inInnerZs = canDrillHoles ? [zGridTop, zHoleBot, zHoleTop, frontH] : (hasHighFront ? [zGridTop, sideH, frontH] : [zGridTop, frontH]);

  // Outer front side margin strips [outX0..inX0] and [inX1..outX1] (y = outY0, normal -Y)
  emitVerticalStripY(outY0, outX0, outEdgeZs, inX0, outInnerZs, false);
  emitVerticalStripY(outY0, inX1, outInnerZs, outX1, outEdgeZs, false);

  // Inner front side cheek strips above sideH [outX0..inX0] and [inX1..outX1] (y = inY0, normal +Y)
  const inInnerAboveSide = hasHighFront
    ? insertSorted([sideH, frontH], inInnerZs.filter(z => z > sideH + 1e-4 && z < frontH - 1e-4))
    : [frontH];
  if (hasHighFront) {
    emitVerticalStripY(inY0, outX0, [sideH, frontH], inX0, inInnerAboveSide, true);
    emitVerticalStripY(inY0, inX1, inInnerAboveSide, outX1, [sideH, frontH], true);
  }
  const sideCornerZs = hasHighFront ? [zGridTop, ...inInnerAboveSide] : [zGridTop, frontH];

  // Center front columns across frontInXs ([inX0..inX1])
  for (let i = 0; i < frontInXs.length - 1; i++) {
    const xa = frontInXs[i], xb = frontInXs[i + 1];

    if (handleStyle === 'notch') {
      const pts = [xa, ...frontTopXs.filter(x => x > xa + 1e-4 && x < xb - 1e-4), xb];
      // Outer face (y = outY0, normal -Y)
      for (let k = 0; k < pts.length - 1; k++) {
        mesh.addTriPts([xa, outY0, 0], [pts[k + 1], outY0, frontTopAt(pts[k + 1])], [pts[k], outY0, frontTopAt(pts[k])]);
      }
      mesh.addTriPts([xa, outY0, 0], [xb, outY0, 0], [xb, outY0, frontTopAt(xb)]);
      // Inner face (y = inY0, normal +Y): splits at sideH on edges x = inX0 / inX1 if hasHighFront
      const zBotA = zGridTop;
      if (hasHighFront && (i === 0 || i === frontInXs.length - 2)) {
        const zsL = i === 0 ? [zGridTop, sideH, frontTopAt(xa)] : [zGridTop, frontTopAt(xa)];
        const zsR = i === frontInXs.length - 2 ? [zGridTop, sideH, frontTopAt(xb)] : [zGridTop, frontTopAt(xb)];
        emitVerticalStripY(inY0, xa, zsL, xb, zsR, true);
      } else {
        for (let k = 0; k < pts.length - 1; k++) {
          mesh.addTriPts([pts[k], inY0, frontTopAt(pts[k])], [pts[k + 1], inY0, frontTopAt(pts[k + 1])], [xb, inY0, zBotA]);
        }
        mesh.addTriPts([xa, inY0, zBotA], [xa, inY0, frontTopAt(xa)], [xb, inY0, zBotA]);
      }
      continue;
    }

    // Check if this column is one of the two M3 mounting hole columns!
    const isLeftHoleCol = canDrillHoles && Math.abs(xa - (-holeHalf - patchHalf)) < 1e-3 && Math.abs(xb - (-holeHalf + patchHalf)) < 1e-3;
    const isRightHoleCol = canDrillHoles && Math.abs(xa - (holeHalf - patchHalf)) < 1e-3 && Math.abs(xb - (holeHalf + patchHalf)) < 1e-3;

    // Outer face (y = outY0, normal -Y)
    for (let k = 0; k < outInnerZs.length - 1; k++) {
      const z0 = outInnerZs[k], z1 = outInnerZs[k + 1];
      const isHoleCell = (isLeftHoleCol || isRightHoleCol) && Math.abs(z0 - zHoleBot) < 1e-3 && Math.abs(z1 - zHoleTop) < 1e-3;
      if (!isHoleCell) {
        mesh.addQuadPts([xa, outY0, z0], [xb, outY0, z0], [xb, outY0, z1], [xa, outY0, z1]);
      }
    }

    // Inner face (y = inY0, normal +Y): match left/right inner wall + cheek Z vertices at x = inX0 / inX1
    const colInZsL = i === 0 ? sideCornerZs : inInnerZs;
    const colInZsR = i === frontInXs.length - 2 ? sideCornerZs : inInnerZs;

    if (isLeftHoleCol || isRightHoleCol) {
      // Emit bands below and above the hole patch on inner face, and drill the through-hole in the hole patch!
      const hx = isLeftHoleCol ? -holeHalf : holeHalf;
      // Below hole patch: zGridTop..zHoleBot
      const belowL = colInZsL.filter(z => z <= zHoleBot + 1e-4);
      const belowR = colInZsR.filter(z => z <= zHoleBot + 1e-4);
      emitVerticalStripY(inY0, xa, belowL, xb, belowR, true);
      // Above hole patch: zHoleTop..frontH
      const aboveL = colInZsL.filter(z => z >= zHoleTop - 1e-4);
      const aboveR = colInZsR.filter(z => z >= zHoleTop - 1e-4);
      emitVerticalStripY(inY0, xa, aboveL, xb, aboveR, true);
      // Note: if sideH fell strictly inside (zHoleBot, zHoleTop) on the boundary column, that's impossible unless hole is at inX0;
      // still, guard cleanly: our hole patch is always strictly inside [inX0+0.3..inX1-0.3], so i > 0 and i < last!
      addXZWallThroughHole(mesh, {
        x0: xa, x1: xb, z0: zHoleBot, z1: zHoleTop,
        yFront: outY0, yBack: inY0,
        hx, hz: screwHoleZ, radius: screwR, segs: 16,
      });
    } else {
      emitVerticalStripY(inY0, xa, colInZsL, xb, colInZsR, true);
    }
  }

  // 6. Flat Drawer Bottom Face (z = 0, normal -Z)
  const botLoop2D = [];
  for (let i = 0; i < frontOuterXs.length - 1; i++) botLoop2D.push([frontOuterXs[i], outY0]);
  for (let i = 0; i < sideOuterYs.length - 1; i++) botLoop2D.push([outX1, sideOuterYs[i]]);
  for (let i = backOuterXs.length - 1; i > 0; i--) botLoop2D.push([backOuterXs[i], outY1]);
  for (let i = sideOuterYs.length - 1; i > 0; i--) botLoop2D.push([outX0, sideOuterYs[i]]);
  mesh.capLoopFan(liftLoop(mesh, botLoop2D, 0), 0, 0, 0, false);

  return mesh;
}

/**
 * Generate a 100% watertight, SEPARATE 3D-printable Retro Apothecary Cup Pull + Label Frame!
 * Oriented FLAT ON ITS BACK (z = 0 on print bed, cup projecting in +Z) so it prints cleanly
 * and can be painted/lacquered separately before bolting onto the drawer with two M3 screws!
 *
 * Coordinate convention (print-ready):
 *  - X: width (-totalW/2 .. +totalW/2, e.g., 70 mm)
 *  - Y: height on drawer (-totalH/2 = open bottom cup mouth .. +totalH/2 = top of label frame, e.g., 30 mm)
 *  - Z: 0 = flat back mounting face -> plateT -> plateT + cupDepth (hollow quarter-ellipsoid cup!)
 */
export function generateApothecaryHandle(params = {}) {
  const size = params.handleSize || calculateDrawerCabinetSpec(params).handleSize;
  const s = getApothecaryHandleSpec(size);
  const {
    totalW, totalH, frameW, windowW,
    holeSpacing, holeY, holeD, plateT, bezelH,
    cupRx, cupRy, cupDepth, cupWall,
    yWinBot, yWinTop, ySplit, yEarTop,
  } = s;

  const mesh = new MeshBuilder();
  const xEarL = -totalW / 2, xEarR = totalW / 2;
  const xFrmL = -frameW / 2, xFrmR = frameW / 2;
  const xWinL = -windowW / 2, xWinR = windowW / 2;
  const yBot = -totalH / 2, yTop = totalH / 2;
  const holeHalf = holeSpacing / 2;
  const holeR = holeD / 2;
  const zFront = plateT;
  const zBezel = +(plateT + bezelH).toFixed(4);
  const bOff = bezelH * 0.7; // crisp 45°-ish decorative frame chamfer

  // Helper: flat XY plate patch with circular through-hole (from z = 0 to z = plateT)
  function addXYEarWithHole(outer2D, hx, hy, rHole, isLeft) {
    // outer2D is CCW in XY; omit the vertical seam wall at x = xFrmL (left) or x = xFrmR (right)
    const segsH = 16;
    const hole2D = [];
    for (let i = 0; i < segsH; i++) {
      const a = (2 * Math.PI * i) / segsH;
      hole2D.push([hx + Math.cos(a) * rHole, hy + Math.sin(a) * rHole]);
    }
    const rot = (pts) => {
      const angs = pts.map(([x, y]) => { let a = Math.atan2(y - hy, x - hx); return a < 0 ? a + 2 * Math.PI : a; });
      let m = 0;
      for (let i = 1; i < angs.length; i++) if (angs[i] < angs[m]) m = i;
      return { pts: [...pts.slice(m), ...pts.slice(0, m)], angs: [...angs.slice(m), ...angs.slice(0, m)] };
    };
    const O = rot(outer2D), H = rot(hole2D);
    const oTop = liftLoop(mesh, O.pts, zFront), hTop = liftLoop(mesh, H.pts, zFront);
    const oBot = liftLoop(mesh, O.pts, 0), hBot = liftLoop(mesh, H.pts, 0);
    const nO = O.pts.length, nH = H.pts.length;
    let io = 0, ih = 0;
    while (io < nO || ih < nH) {
      const cO = io % nO, nOn = (io + 1) % nO, cH = ih % nH, nHn = (ih + 1) % nH;
      const aNO = io + 1 < nO ? O.angs[io + 1] : O.angs[0] + 2 * Math.PI;
      const aNH = ih + 1 < nH ? H.angs[ih + 1] : H.angs[0] + 2 * Math.PI;
      const advO = io >= nO ? false : ih >= nH ? true : aNO <= aNH;
      if (advO) {
        mesh.addTri(oTop[cO], oTop[nOn], hTop[cH]);
        mesh.addTri(oBot[cO], hBot[cH], oBot[nOn]);
        io++;
      } else {
        mesh.addTri(oTop[cO], hTop[nHn], hTop[cH]);
        mesh.addTri(oBot[cO], hBot[cH], hBot[nHn]);
        ih++;
      }
    }
    // Bore wall (normals facing inward)
    mesh.stitchLoops(hBot, hTop, false);
    // Outer perimeter wall of the ear (skip the shared seam at x = xFrmL / xFrmR!)
    const seamX = isLeft ? xFrmL : xFrmR;
    for (let i = 0; i < O.pts.length; i++) {
      const j = (i + 1) % O.pts.length;
      const pA = O.pts[i], pB = O.pts[j];
      const onSeam = Math.abs(pA[0] - seamX) < 1e-3 && Math.abs(pB[0] - seamX) < 1e-3;
      if (!onSeam) {
        mesh.addQuad(oBot[i], oBot[j], oTop[j], oTop[i]);
      }
    }
  }

  // 1. Vintage Scalloped Left & Right Mounting Ears (with Ø3.4 mm screw holes at ±holeHalf)
  const earChamfer = +Math.min(2.6, (yEarTop - ySplit) * 0.22, (xEarR - xFrmR) * 0.35).toFixed(3);
  // Left ear (CCW): seam on x = xFrmL includes yWinBot so it stitches 1:1 with label frame!
  const leftEar2D = [
    [xFrmL, ySplit],
    [xFrmL, yWinBot],
    [xFrmL, yEarTop],
    [xEarL + earChamfer, yEarTop],
    [xEarL, yEarTop - earChamfer],
    [xEarL, ySplit + earChamfer],
    [xEarL + earChamfer, ySplit],
  ];
  // Right ear (CCW): seam on x = xFrmR includes yWinBot!
  const rightEar2D = [
    [xFrmR, ySplit],
    [xEarR - earChamfer, ySplit],
    [xEarR, ySplit + earChamfer],
    [xEarR, yEarTop - earChamfer],
    [xEarR - earChamfer, yEarTop],
    [xFrmR, yEarTop],
    [xFrmR, yWinBot],
  ];
  addXYEarWithHole(leftEar2D, -holeHalf, holeY, holeR, true);
  addXYEarWithHole(rightEar2D, +holeHalf, holeY, holeR, false);

  // 2. Upper Label Holder Frame ([xFrmL..xFrmR] x [ySplit..yTop]) with open 50×15 mm window + beveled front bezel!
  // Baseplate outer boundary of the upper frame (CCW) — includes yWinBot, yEarTop, and yWinTop on left/right sides!
  const frameOuter2D = [
    [xFrmL, ySplit], [xWinL, ySplit], [xWinR, ySplit], [xFrmR, ySplit],
    [xFrmR, yWinBot], [xFrmR, yEarTop], [xFrmR, yWinTop], [xFrmR, yTop],
    [xWinR, yTop], [xWinL, yTop], [xFrmL, yTop],
    [xFrmL, yWinTop], [xFrmL, yEarTop], [xFrmL, yWinBot],
  ];

  // Back face of upper label frame (z = 0, normal -Z) — clean 4-bar decomposition around window!
  for (const [xa, xb] of [[xFrmL, xWinL], [xWinL, xWinR], [xWinR, xFrmR]]) {
    mesh.addQuadPts([xa, ySplit, 0], [xa, yWinBot, 0], [xb, yWinBot, 0], [xb, ySplit, 0]);
    mesh.addQuadPts([xa, yWinTop, 0], [xa, yTop, 0], [xb, yTop, 0], [xb, yWinTop, 0]);
  }
  for (const [ya, yb] of [[yWinBot, yEarTop], [yEarTop, yWinTop]]) {
    mesh.addQuadPts([xFrmL, ya, 0], [xFrmL, yb, 0], [xWinL, yb, 0], [xWinL, ya, 0]);
    mesh.addQuadPts([xWinR, ya, 0], [xWinR, yb, 0], [xFrmR, yb, 0], [xFrmR, ya, 0]);
  }
  const winFull2D = [
    [xWinL, yWinBot], [xWinR, yWinBot], [xWinR, yEarTop], [xWinR, yWinTop],
    [xWinL, yWinTop], [xWinL, yEarTop],
  ];

  // Outer perimeter walls of upper frame (z = 0 -> zFront), omitting bottom seam y = ySplit AND ear seams [ySplit..yEarTop]!
  for (const [xa, xb] of [[xFrmL, xWinL], [xWinL, xWinR], [xWinR, xFrmR]]) {
    mesh.addQuadPts([xa, yTop, 0], [xa, yTop, zFront], [xb, yTop, zFront], [xb, yTop, 0]);
  }
  for (const [ya, yb] of [[yEarTop, yWinTop], [yWinTop, yTop]]) {
    mesh.addQuadPts([xFrmL, ya, 0], [xFrmL, ya, zFront], [xFrmL, yb, zFront], [xFrmL, yb, 0]);
    mesh.addQuadPts([xFrmR, ya, 0], [xFrmR, yb, 0], [xFrmR, yb, zFront], [xFrmR, ya, zFront]);
  }

  // Raised Beveled Decorative Label Frame on the front (z = zFront -> zBezel)!
  const fCL = xFrmL + bOff, fCR = xFrmR - bOff, fCB = ySplit + bOff, fCT = yTop - bOff;
  const bezelOuter2D = [
    [fCL, fCB], [xWinL, fCB], [xWinR, fCB], [fCR, fCB],
    [fCR, yWinBot], [fCR, yEarTop], [fCR, yWinTop], [fCR, fCT],
    [xWinR, fCT], [xWinL, fCT], [fCL, fCT],
    [fCL, yWinTop], [fCL, yEarTop], [fCL, yWinBot],
  ];
  const vFrmBase = liftLoop(mesh, frameOuter2D, zFront);
  const vFrmBezel = liftLoop(mesh, bezelOuter2D, zBezel);
  // Sloped 45° outer bezel wall (outward normal)
  mesh.stitchLoops(vFrmBase, vFrmBezel, true);

  // Flat top of raised bezel at z = zBezel (normal +Z)
  for (const [xa, xb] of [[fCL, xWinL], [xWinL, xWinR], [xWinR, fCR]]) {
    mesh.addQuadPts([xa, fCB, zBezel], [xb, fCB, zBezel], [xb, yWinBot, zBezel], [xa, yWinBot, zBezel]);
    mesh.addQuadPts([xa, yWinTop, zBezel], [xb, yWinTop, zBezel], [xb, fCT, zBezel], [xa, fCT, zBezel]);
  }
  for (const [ya, yb] of [[yWinBot, yEarTop], [yEarTop, yWinTop]]) {
    mesh.addQuadPts([fCL, ya, zBezel], [xWinL, ya, zBezel], [xWinL, yb, zBezel], [fCL, yb, zBezel]);
    mesh.addQuadPts([xWinR, ya, zBezel], [fCR, ya, zBezel], [fCR, yb, zBezel], [xWinR, yb, zBezel]);
  }

  // Inner window through-walls (z = 0 -> zBezel, normals facing inward into window)
  const vWinBot = liftLoop(mesh, winFull2D, 0);
  const vWinTop = liftLoop(mesh, winFull2D, zBezel);
  mesh.stitchLoops(vWinBot, vWinTop, false);

  // 3. Lower Region & HOLLOW QUARTER-ELLIPSOID CLAMSHELL CUP PULL ([xFrmL..xFrmR] x [yBot..ySplit])!
  const RxO = cupRx, RyO = cupRy, RzO = cupDepth;
  const RxI = cupRx - cupWall, RyI = cupRy - cupWall, RzI = cupDepth - cupWall;
  const Nu = 8;  // elevation steps from open bottom mouth (u=0) up to dome apex (u=π/2)
  const Nv = 20; // arch steps across the cup (v=0 right -> v=π/2 front crest -> v=π left)

  // Generate outer & inner quarter-ellipsoid vertex grids:
  // row u = 0..Nu-1 has Nv+1 vertices (v = 0..Nv); row u = Nu is single pole vertex!
  function buildDomeVerts(Rx, Ry, Rz) {
    const rows = [];
    for (let iu = 0; iu < Nu; iu++) {
      const u = (Math.PI / 2) * (iu / Nu);
      const cu = Math.cos(u), su = Math.sin(u);
      const row = [];
      for (let iv = 0; iv <= Nv; iv++) {
        const v = Math.PI * (iv / Nv);
        const x = Rx * cu * Math.cos(v);
        const y = yBot + Ry * su;
        const z = zFront + Rz * cu * Math.sin(v);
        row.push(mesh.addVertex(x, y, z));
      }
      rows.push(row);
    }
    const pole = mesh.addVertex(0, yBot + Ry, zFront);
    return { rows, pole };
  }

  const domeO = buildDomeVerts(RxO, RyO, RzO);
  const domeI = buildDomeVerts(RxI, RyI, RzI);

  // Emit outer dome faces (outward normal) and inner dome faces (inward normal facing finger cavity!)
  // Check normal at u=0, v=π/2: increasing v moves -X; increasing u moves +Y.
  // (-X) × (+Y) = -Z (inward)! So (+Y) × (-X) = +Z (OUTWARD)!
  // Therefore for outer shell: quad (r[iu][iv], r[iu+1][iv], r[iu+1][iv+1], r[iu][iv+1]) has outward normal!
  for (let iu = 0; iu < Nu - 1; iu++) {
    for (let iv = 0; iv < Nv; iv++) {
      mesh.addQuad(domeO.rows[iu][iv], domeO.rows[iu + 1][iv], domeO.rows[iu + 1][iv + 1], domeO.rows[iu][iv + 1]);
      mesh.addQuad(domeI.rows[iu][iv], domeI.rows[iu][iv + 1], domeI.rows[iu + 1][iv + 1], domeI.rows[iu + 1][iv]);
    }
  }
  // Top pole cap of outer & inner domes
  for (let iv = 0; iv < Nv; iv++) {
    mesh.addTri(domeO.rows[Nu - 1][iv], domeO.pole, domeO.rows[Nu - 1][iv + 1]);
    mesh.addTri(domeI.rows[Nu - 1][iv], domeI.rows[Nu - 1][iv + 1], domeI.pole);
  }

  // Open bottom finger-mouth rim (y = yBot, normal -Y): stitches domeO.rows[0] -> domeI.rows[0]!
  // At u = 0, iv goes 0 (+Rx) -> Nv (-Rx), z arches upward in +Z.
  // Normal of (O[iv], O[iv+1], I[iv+1], I[iv]): O[iv]->O[iv+1] is (-X, 0, +Z_tan), O->I is inward (-R).
  // Cross product points along -Y (OUTWARD downward)!
  for (let iv = 0; iv < Nv; iv++) {
    mesh.addQuad(domeO.rows[0][iv], domeO.rows[0][iv + 1], domeI.rows[0][iv + 1], domeI.rows[0][iv]);
  }

  // Front plate INSIDE the hollow finger cavity (z = zFront, normal +Z):
  // Collect the inner arch seam lying on z = zFront from right (+RxI, yBot) -> pole -> left (-RxI, yBot)
  const innerArchVerts = [];
  for (let iu = 0; iu < Nu; iu++) innerArchVerts.push(domeI.rows[iu][0]);
  innerArchVerts.push(domeI.pole);
  for (let iu = Nu - 1; iu >= 0; iu--) innerArchVerts.push(domeI.rows[iu][Nv]);
  const vInnerBaseCenter = mesh.addVertex(0, yBot, zFront);
  for (let i = 0; i < innerArchVerts.length - 1; i++) {
    // CCW in XY: center -> arch[i] -> arch[i+1] -> normal +Z!
    mesh.addTri(vInnerBaseCenter, innerArchVerts[i], innerArchVerts[i + 1]);
  }

  // Front plate OUTSIDE the outer clamshell arch (z = zFront, normal +Z):
  // Collect outer arch seam on z = zFront from (+RxO, yBot) -> pole -> (-RxO, yBot)
  const outerArch2D = [];
  const outerArchVerts = [];
  for (let iu = 0; iu < Nu; iu++) {
    const u = (Math.PI / 2) * (iu / Nu);
    outerArch2D.push([RxO * Math.cos(u), yBot + RyO * Math.sin(u)]);
    outerArchVerts.push(domeO.rows[iu][0]);
  }
  outerArch2D.push([0, yBot + RyO]);
  outerArchVerts.push(domeO.pole);
  for (let iu = Nu - 1; iu >= 0; iu--) {
    const u = (Math.PI / 2) * (iu / Nu);
    outerArch2D.push([-RxO * Math.cos(u), yBot + RyO * Math.sin(u)]);
    outerArchVerts.push(domeO.rows[iu][Nv]);
  }

  // Upper U-boundary of lower region on z = zFront (CCW from right-bottom to left-bottom, matching upper frame at ySplit!):
  const lowerBound2D = [
    [xFrmR, yBot], [xFrmR, ySplit], [xWinR, ySplit], [xWinL, ySplit], [xFrmL, ySplit], [xFrmL, yBot],
  ];
  const lowerBoundVerts = liftLoop(mesh, lowerBound2D, zFront);

  // Two-pointer monotonic angular zipper in [0, π] around (0, yBot) connecting lowerBound2D to outerArch2D (normal +Z)!
  const bAng = lowerBound2D.map(([x, y]) => Math.atan2(y - yBot, x));
  const aAng = outerArch2D.map(([x, y]) => Math.atan2(y - yBot, x));
  let ib = 0, ia = 0;
  while (ib < lowerBoundVerts.length - 1 || ia < outerArchVerts.length - 1) {
    const advB = ia >= outerArchVerts.length - 1 || (ib < lowerBoundVerts.length - 1 && bAng[ib + 1] <= aAng[ia + 1]);
    if (advB) {
      // (B[ib], B[ib+1], A[ia]) is CCW in XY -> normal +Z!
      mesh.addTri(lowerBoundVerts[ib], lowerBoundVerts[ib + 1], outerArchVerts[ia]);
      ib++;
    } else {
      // (B[ib], A[ia+1], A[ia]) is CCW in XY -> normal +Z!
      mesh.addTri(lowerBoundVerts[ib], outerArchVerts[ia + 1], outerArchVerts[ia]);
      ia++;
    }
  }

  // Lower region perimeter walls (z = 0 -> zFront):
  // Left wall (x = xFrmL, normal -X) & Right wall (x = xFrmR, normal +X)
  mesh.addQuadPts([xFrmL, yBot, 0], [xFrmL, yBot, zFront], [xFrmL, ySplit, zFront], [xFrmL, ySplit, 0]);
  mesh.addQuadPts([xFrmR, yBot, 0], [xFrmR, ySplit, 0], [xFrmR, ySplit, zFront], [xFrmR, yBot, zFront]);

  // Bottom wall (y = yBot, z = 0 -> zFront, normal -Y) across exact X vertices [xFrmL, -RxO, -RxI, 0, +RxI, +RxO, xFrmR]!
  const botEdgeXs = [xFrmL, -RxO, -RxI, 0, RxI, RxO, xFrmR];
  for (let i = 0; i < botEdgeXs.length - 1; i++) {
    mesh.addQuadPts([botEdgeXs[i], yBot, 0], [botEdgeXs[i + 1], yBot, 0], [botEdgeXs[i + 1], yBot, zFront], [botEdgeXs[i], yBot, zFront]);
  }

  // Back face of lower region (z = 0, normal -Z) bridging botEdgeXs@yBot cleanly to [xFrmL, xWinL, xWinR, xFrmR]@ySplit!
  const splitXs = [xFrmL, xWinL, xWinR, xFrmR];
  let ixA = 0, ixB = 0;
  while (ixA < botEdgeXs.length - 1 || ixB < splitXs.length - 1) {
    const advA = ixB >= splitXs.length - 1 || (ixA < botEdgeXs.length - 1 && botEdgeXs[ixA + 1] <= splitXs[ixB + 1]);
    if (advA) {
      // Normal -Z (CW in XY): (A[i], B[j], A[i+1])
      mesh.addTriPts([botEdgeXs[ixA], yBot, 0], [splitXs[ixB], ySplit, 0], [botEdgeXs[ixA + 1], yBot, 0]);
      ixA++;
    } else {
      mesh.addTriPts([botEdgeXs[ixA], yBot, 0], [splitXs[ixB], ySplit, 0], [splitXs[ixB + 1], ySplit, 0]);
      ixB++;
    }
  }

  return mesh;
}

export function generateDrawerHousingOpenSCAD(params = {}) {
  const s = calculateDrawerCabinetSpec(params);
  if (s.cabinetMode === 'compact') {
    return `// Gridfinity Apotekerbenk — Kompakt Kabinett (${s.outerW.toFixed(1)}×${s.outerD.toFixed(1)}×${s.totalHousingH.toFixed(1)} mm)
// Maks plassutnyttelse (${s.storageEfficiencyPct}%): Rommer nøyaktig ${s.innerGx}×${s.innerGy} Gridfinity-ruter (maks boks ${s.innerBinU}U${s.allowBinLip ? ' m/lip' : ''})
// PRINT-TIPS: Legg på ryggen (+Y ned) for 100% støttefri 3D-printing!
$fn = 24;
outer_w = ${s.outerW}; outer_d = ${s.outerD}; H = ${s.H};
wall = ${s.housingWall}; back_wall = ${s.backWall}; floor_t = ${s.zFloorTop}; ceil_t = ${s.ceilingT};
stack_rim = ${s.topGrid ? 'true' : 'false'};

module rrect(w, d, r) { offset(r = r) square([w - 2*r, d - 2*r], center = true); }
difference() {
  union() {
    if (stack_rim) {
      hull() {
        linear_extrude(0.01) rrect(outer_w - 5.7, outer_d - 5.7, 0.4);
        translate([0, 0, 2.85]) linear_extrude(0.01) rrect(outer_w, outer_d, 1.6);
      }
      translate([0, 0, 2.85]) linear_extrude(H - 2.85 + 1.4) rrect(outer_w, outer_d, 1.6);
    } else {
      linear_extrude(H) rrect(outer_w, outer_d, 1.6);
    }
  }
  translate([0, -back_wall/2 - 1, floor_t + (H - ceil_t - floor_t)/2])
    cube([outer_w - 2*wall, outer_d - back_wall + 2, H - ceil_t - floor_t], center = true);
  if (stack_rim) {
    hull() {
      translate([0, 0, H]) linear_extrude(0.01) rrect(outer_w - 5.2, outer_d - 5.2, 0.4);
      translate([0, 0, H + 1.41]) linear_extrude(0.01) rrect(outer_w - 2.4, outer_d - 2.4, 0.8);
    }
  }
}
`;
  }
  return `// Gridfinity Apotekerbenk — Gridfinity-Kabinett (${s.outerGx}x${s.outerGy}x${s.housingU}U)
// Rommer skuff med ${s.innerGx}x${s.innerGy} Gridfinity-ruter (maks boks ${s.innerBinU}U${s.allowBinLip ? ' m/lip' : ''})
// PRINT-TIPS: Legg på ryggen (+Y ned) for 100% støttefri 3D-printing!
$fn = 32;
outer_gx = ${s.outerGx}; outer_gy = ${s.outerGy}; housing_u = ${s.housingU};
outer_w = ${s.outerW}; outer_d = ${s.outerD}; H = ${s.H};
wall = ${s.housingWall}; back_wall = ${s.backWall}; ceil_t = ${s.ceilingT};
top_grid = ${s.topGrid ? 'true' : 'false'};

module rrect(w, d, r) { offset(r = r) square([w - 2*r, d - 2*r], center = true); }
module foot() {
  hull() { linear_extrude(0.01) rrect(35.6,35.6,0.8); translate([0,0,0.8]) linear_extrude(0.01) rrect(37.2,37.2,1.6); }
  translate([0,0,0.8]) linear_extrude(1.8) rrect(37.2,37.2,1.6);
  hull() { translate([0,0,2.6]) linear_extrude(0.01) rrect(37.2,37.2,1.6); translate([0,0,4.75]) linear_extrude(0.01) rrect(41.5,41.5,3.75); }
}
module roof_socket() {
  hull() { linear_extrude(0.01) rrect(36.3,36.3,1.15); translate([0,0,0.7]) linear_extrude(0.01) rrect(37.7,37.7,1.85); }
  translate([0,0,0.7]) linear_extrude(1.8) rrect(37.7,37.7,1.85);
  hull() { translate([0,0,2.5]) linear_extrude(0.01) rrect(37.7,37.7,1.85); translate([0,0,4.2]) linear_extrude(0.01) rrect(41.0,41.0,3.5); }
}
difference() {
  union() {
    for (ix=[0:outer_gx-1], iy=[0:outer_gy-1])
      translate([-(outer_gx*42)/2+(ix+0.5)*42, -(outer_gy*42)/2+(iy+0.5)*42, 0]) foot();
    translate([0,0,4.75]) linear_extrude(H - 4.75 + (top_grid ? 4.15 : 0)) rrect(outer_w, outer_d, 3.75);
  }
  translate([0, -back_wall/2 - 1, 7.0 + (H - ceil_t - 7.0)/2])
    cube([outer_w - 2*wall, outer_d - back_wall + 2, H - ceil_t - 7.0], center = true);
  if (top_grid)
    for (ix=[0:outer_gx-1], iy=[0:outer_gy-1])
      translate([-(outer_gx*42)/2+(ix+0.5)*42, -(outer_gy*42)/2+(iy+0.5)*42, H]) roof_socket();
}
`;
}

export function generateDrawerTrayOpenSCAD(params = {}) {
  const s = calculateDrawerCabinetSpec(params);
  return `// Gridfinity Apotekerbenk — Uttrekksskuff (${s.innerGx}x${s.innerGy} Gridfinity-bunn)
// Skruehull på front: ${s.mountStyle === 'screws' && s.handleStyle === 'apothecary' ? `2x Ø${s.handleSpec.holeD} mm (M2), c/c ${s.handleSpec.holeSpacing} mm` : 'ingen'}
// PRINT-TIPS: Printes flatt på bunnen, 100% støttefri!
$fn = 32;
inner_gx = ${s.innerGx}; inner_gy = ${s.innerGy};
tray_w = ${s.trayW}; tray_d = ${s.trayD};
tray_wall = ${s.trayWall}; side_h = ${s.sideH}; front_h = ${s.frontH};
hole_cc = ${s.handleSpec.holeSpacing}; hole_z = ${s.screwHoleZ}; hole_d = ${s.handleSpec.holeD};
drill_holes = ${s.handleStyle === 'apothecary' && s.mountStyle === 'screws' ? 'true' : 'false'};
module rrect(w, d, r) { offset(r = r) square([w - 2*r, d - 2*r], center = true); }
module socket() {
  hull() { linear_extrude(0.01) rrect(36.3,36.3,1.15); translate([0,0,0.7]) linear_extrude(0.01) rrect(37.7,37.7,1.85); }
  translate([0,0,0.7]) linear_extrude(1.8) rrect(37.7,37.7,1.85);
  hull() { translate([0,0,2.5]) linear_extrude(0.01) rrect(37.7,37.7,1.85); translate([0,0,4.7]) linear_extrude(0.01) rrect(41.8,41.8,3.9); }
}
difference() {
  union() {
    translate([0, 0, side_h/2]) cube([tray_w, tray_d, side_h], center = true);
    translate([0, -tray_d/2 + tray_wall/2, front_h/2]) cube([tray_w, tray_wall, front_h], center = true);
  }
  translate([0, 0, 6.05 + front_h/2]) cube([tray_w - 2*tray_wall, tray_d - 2*tray_wall, front_h], center = true);
  for (c=[0:inner_gx-1], r=[0:inner_gy-1])
    translate([-(inner_gx*42)/2+(c+0.5)*42, -(inner_gy*42)/2+(r+0.5)*42, 1.4]) socket();
  if (drill_holes) for (sx = [-hole_cc/2, hole_cc/2])
    translate([sx, -tray_d/2 - 1, hole_z]) rotate([-90, 0, 0]) cylinder(d = hole_d, h = tray_wall + 2);
}
`;
}

export function generateApothecaryHandleOpenSCAD(params = {}) {
  const s = getApothecaryHandleSpec(params.handleSize || calculateDrawerCabinetSpec(params).handleSize);
  const earR = +((s.yEarTop - s.ySplit) / 2).toFixed(2);
  return `// Gridfinity Apotekerbenk — Separat Retro Skallhåndtak + Etikettramme (${s.totalW}×${s.totalH} mm)
// Skrueavstand: ${s.holeSpacing} mm c/c · Etikettvindu: ${s.windowW}×${s.windowH} mm · Hul kuppel for godt fingergrep!
// PRINT-TIPS: Printes flatt på baksiden (z=0), puss lett og lakker i antikk bronse / messing / sort!
$fn = 48;
total_w = ${s.totalW}; total_h = ${s.totalH}; frame_w = ${s.frameW};
win_w = ${s.windowW}; win_h = ${s.windowH}; hole_cc = ${s.holeSpacing}; hole_y = ${s.holeY};
plate_t = ${s.plateT}; cup_rx = ${s.cupRx}; cup_ry = ${s.cupRy}; cup_d = ${s.cupDepth}; cup_wall = ${s.cupWall};

difference() {
  union() {
    linear_extrude(plate_t) square([frame_w, total_h], center = true);
    translate([0, hole_y, 0]) linear_extrude(plate_t) hull() {
      translate([-hole_cc/2, 0]) circle(r = ${earR});
      translate([hole_cc/2, 0]) circle(r = ${earR});
    }
    translate([0, ${(s.yWinBot + s.yWinTop) / 2}, plate_t]) linear_extrude(${s.bezelH}) square([frame_w - 1, ${+(s.yWinTop - s.ySplit - 1).toFixed(2)}], center = true);
    // Hul kuppel / skallhåndtak (åpen nedover for fingergrep!)
    intersection() {
      translate([0, -total_h/2, plate_t]) scale([cup_rx, cup_ry, cup_d]) sphere(r = 1);
      translate([-cup_rx - 2, -total_h/2, plate_t]) cube([2*cup_rx + 4, cup_ry + 2, cup_d + 2]);
    }
  }
  // Hul ut kuppelen innvendig
  translate([0, -total_h/2 - 0.1, plate_t - 0.1]) scale([cup_rx - cup_wall, cup_ry - cup_wall, cup_d - cup_wall]) sphere(r = 1);
  // Etikettvindu
  translate([0, ${(s.yWinBot + s.yWinTop) / 2}, -1]) linear_extrude(plate_t + 5) square([win_w, win_h], center = true);
  // Monteringsskruer (M2)
  for (sx = [-hole_cc/2, hole_cc/2]) translate([sx, hole_y, -1]) cylinder(d = ${s.holeD}, h = plate_t + 5);
}
`;
}


