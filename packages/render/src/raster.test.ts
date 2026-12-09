import { describe, it } from 'node:test';
import assert from 'node:assert/strict';
import { encodePng } from './png.js';
import {
  cameraAt, cameraFor, ISO_ELEVATION_DEG, renderTriangles, turntableFit, type RGB, type ViewName,
} from './raster.js';
import type { MeshData } from './mesh.js';

function pngDims(png: Buffer): { w: number; h: number } {
  assert.deepEqual([...png.subarray(0, 8)], [137, 80, 78, 71, 13, 10, 26, 10]);
  return { w: png.readUInt32BE(16), h: png.readUInt32BE(20) };
}

describe('png', () => {
  it('encodes signature and dimensions', () => {
    const rgb = new Uint8Array([255, 0, 0, 0, 255, 0]);
    const png = encodePng(2, 1, rgb);
    assert.deepEqual(pngDims(png), { w: 2, h: 1 });
  });
});

describe('raster', () => {
  // One triangle in z=0 covering the centre of a front view (XY plane).
  const mesh: MeshData = {
    positions: new Float32Array([-2, -2, 0, 2, -2, 0, 0, 2, 0]),
    normals: new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
    triFace: new Int32Array([0]),
    faceIds: ['F1.C0'],
  };

  it('paints the triangle over the background', () => {
    const red: RGB = [255, 0, 0];
    const f = renderTriangles(mesh, 'front', 100, 100, new Map([[0, red]]));
    const at = (x: number, y: number) => [f.rgb[(y * 100 + x) * 3], f.rgb[(y * 100 + x) * 3 + 1], f.rgb[(y * 100 + x) * 3 + 2]];
    assert.deepEqual(at(50, 50), [255, 0, 0]); // centre of the triangle
    assert.deepEqual(at(2, 2), [16, 22, 30]); // background corner
  });

  it('shades unhighlighted faces grey, not background', () => {
    const f = renderTriangles(mesh, 'front', 100, 100, new Map());
    const px = [f.rgb[(50 * 100 + 50) * 3], f.rgb[(50 * 100 + 50) * 3 + 1], f.rgb[(50 * 100 + 50) * 3 + 2]];
    assert.ok(px[0] > 60 && px[0] === px[1] && px[1] === px[2]);
  });

  it('fitBox frames the box instead of the mesh (close-up)', () => {
    const red: RGB = [255, 0, 0];
    const at = (f: { rgb: Uint8Array }, x: number, y: number) =>
      [f.rgb[(y * 100 + x) * 3], f.rgb[(y * 100 + x) * 3 + 1], f.rgb[(y * 100 + x) * 3 + 2]];
    // Without fitBox the triangle spans -2..2, so its top-left pixel is background.
    const wide = renderTriangles(mesh, 'front', 100, 100, new Map([[0, red]]));
    assert.deepEqual(at(wide, 3, 3), [16, 22, 30]);
    // Framing the middle 1 x 1 of it zooms in: the same pixel is now the triangle.
    const close = renderTriangles(mesh, 'front', 100, 100, new Map([[0, red]]),
      { min: [-0.5, -0.5, -1], max: [0.5, 0.5, 1] });
    assert.deepEqual(at(close, 3, 3), [255, 0, 0]);
    assert.deepEqual(at(close, 50, 50), [255, 0, 0]);
  });
});

describe('cameraAt', () => {
  const close = (a: number[], b: number[], msg: string) =>
    a.forEach((x, i) => assert.ok(Math.abs(x - b[i]) < 1e-12, `${msg}: ${a} vs ${b}`));
  const same = (view: ViewName, azimuthDeg: number, elevationDeg: number) => {
    const a = cameraAt({ azimuthDeg, elevationDeg }), b = cameraFor(view);
    close(a.right, b.right, `${view} right`);
    close(a.up, b.up, `${view} up`);
    close(a.dir, b.dir, `${view} dir`);
  };

  it('reproduces the four named views', () => {
    same('iso', 45, ISO_ELEVATION_DEG);
    same('right', 0, 0);
    same('top', 90, 0);
    same('front', -90, 90);
    same('front', 270, 90);
  });

  it('gives a right-handed orthonormal basis with a horizontal right axis', () => {
    for (let az = -720; az <= 720; az += 17.5) {
      for (const el of [-90, -60, -10, 0, 1e-9, 35, 89.999, 90]) {
        const { right, up, dir } = cameraAt({ azimuthDeg: az, elevationDeg: el });
        const d = (a: number[], b: number[]) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        for (const v of [right, up, dir]) assert.ok(Math.abs(d(v, v) - 1) < 1e-12);
        assert.ok(Math.abs(d(right, up)) < 1e-12 && Math.abs(d(right, dir)) < 1e-12 && Math.abs(d(up, dir)) < 1e-12);
        assert.equal(right[2], 0);
        // right x up == dir (unmirrored image)
        close([right[1] * up[2] - right[2] * up[1], right[2] * up[0] - right[0] * up[2], right[0] * up[1] - right[1] * up[0]], dir, 'handedness');
        // up never points down (Z-up world)
        assert.ok(up[2] >= -1e-12);
      }
    }
  });

  it('is periodic in azimuth (a pose 360 degrees on is the same pose)', () => {
    for (const az of [0, 45, 123.4, -30]) {
      const a = cameraAt({ azimuthDeg: az, elevationDeg: 20 });
      const b = cameraAt({ azimuthDeg: az + 360, elevationDeg: 20 });
      close(a.dir, b.dir, 'dir'); close(a.right, b.right, 'right'); close(a.up, b.up, 'up');
    }
  });

  it('refuses invalid input', () => {
    for (const bad of [
      { azimuthDeg: NaN, elevationDeg: 0 },
      { azimuthDeg: Infinity, elevationDeg: 0 },
      { azimuthDeg: 0, elevationDeg: NaN },
      { azimuthDeg: 0, elevationDeg: -Infinity },
      { azimuthDeg: 0, elevationDeg: 90.0001 },
      { azimuthDeg: 0, elevationDeg: -91 },
      { azimuthDeg: '45', elevationDeg: 0 },
      {},
    ]) {
      assert.throws(() => cameraAt(bad as never), RangeError, JSON.stringify(bad));
    }
    assert.throws(() => cameraAt({ azimuthDeg: 0, elevationDeg: 120 }), /-90\.\.90/);
  });
});

describe('turntableFit', () => {
  // A lopsided point cloud well off the origin.
  const pts = [[100, 50, 5], [140, 50, 5], [140, 70, 5], [100, 70, 5], [100, 50, 15], [140, 70, 15], [120, 80, 9], [95, 45, 2]];
  const mesh = {
    positions: new Float32Array(pts.flat()),
    normals: new Float32Array(pts.length * 3),
    triFace: new Int32Array(0),
    faceIds: [],
  };

  it('holds every point inside the span at every azimuth', () => {
    for (const el of [-90, -45, 0, 20, ISO_ELEVATION_DEG, 70, 90]) {
      const fit = turntableFit(mesh, el);
      for (let az = 0; az < 360; az += 5) {
        const { right, up } = cameraAt({ azimuthDeg: az, elevationDeg: el });
        for (const p of pts) {
          const q = [p[0] - fit.center[0], p[1] - fit.center[1], p[2] - fit.center[2]];
          const x = q[0] * right[0] + q[1] * right[1] + q[2] * right[2];
          const y = q[0] * up[0] + q[1] * up[1] + q[2] * up[2];
          assert.ok(Math.abs(x) <= fit.span / 2 + 1e-9 && Math.abs(y) <= fit.span / 2 + 1e-9, `el ${el} az ${az}`);
        }
      }
    }
  });

  it('uses fitBox instead of the mesh when given, and refuses bad elevation', () => {
    const fit = turntableFit(mesh, 0, { min: [-1, -1, -1], max: [1, 1, 1] });
    assert.deepEqual(fit.center, [0, 0, 0]);
    assert.ok(Math.abs(fit.span - 2 * Math.SQRT2) < 1e-12);
    assert.throws(() => turntableFit(mesh, 95), RangeError);
  });
});
