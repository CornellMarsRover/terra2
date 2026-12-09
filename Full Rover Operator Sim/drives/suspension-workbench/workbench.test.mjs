import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import test from 'node:test';
import { loadDriveReference, parseSuspensionObj } from './mesh.mjs';
import { SuspensionMath as math } from './suspension-math.mjs';

const near = (actual, expected, tolerance = 1e-6) => {
  assert(Math.abs(actual - expected) < tolerance, `${actual} differs from ${expected}`);
};

test('baseline agrees with the corrected notebook geometry', () => {
  const baseline = math.solve(math.stock);
  near(baseline.start.theta / math.deg, 69.7941548579);
  near(baseline.end.theta / math.deg, 116.5078086448);
  near(baseline.end.hubZ - baseline.start.hubZ, 140.7666986895);
  near(math.atHeight(baseline, 0).force, 107.4282254867);
  near(baseline.end.energy, 18.288);
  near(baseline.ride.force, 120);
  assert.equal(math.atHeight(baseline, baseline.end.hubZ + 1), null);
  assert.equal(math.solve({ ...math.stock, load: 900 }).ride, null);
  assert(math.solve({ ...math.stock, compressed: 200 }).error);
});

test('mount change preserves the work balance and raises stiffness at ride height', () => {
  const baseline = math.solve(math.stock);
  const variant = math.solve({ ...math.stock, lowerAlong: math.stock.lowerAlong + 10 });
  near(variant.ride.hubZ - baseline.start.hubZ, 78.3048121132);
  assert(variant.ride.stiffness > baseline.ride.stiffness);
  for (const model of [baseline, variant]) {
    let work = 0;
    for (let i = 1; i < model.samples.length; i++) {
      const a = model.samples[i - 1];
      const b = model.samples[i];
      work += (a.force + b.force) / 2 * (b.hubZ - a.hubZ) / 1000;
    }
    near(work, model.end.energy, 0.001);
    const z = model.ride.hubZ;
    const low = math.atHeight(model, z - 0.0001);
    const high = math.atHeight(model, z + 0.0001);
    near((high.force - low.force) / 0.0002, model.ride.stiffness);
  }
});

test('the viewer reads the drive simulator OBJ and bearing locations', async () => {
  const reference = await loadDriveReference(async url => {
    const source = await readFile(url, 'utf8');
    return { ok: true, text: () => source, json: () => JSON.parse(source) };
  });
  assert.equal(reference.positions.length / 3, 163155);
  assert.equal(reference.faces.length / 3, 328960);
  assert.deepEqual(reference.bearings.fl, ['Front left', [0.37975, 0.3382, 0.3388]]);
  assert.throws(() => parseSuspensionObj('v 0 0 0\nf 1 2 3\n'), /incomplete/);
});
