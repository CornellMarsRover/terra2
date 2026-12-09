export const SuspensionMath = (() => {
  const deg = Math.PI / 180;
  const stock = Object.freeze({
    arm: 177.8, upperX: -5.08, upperZ: 114.3, lowerAlong: 106.68, lowerOffset: 0,
    extended: 184.15, compressed: 120.65, preload: 25.4, rate: 128 / 25.4, load: 120,
  });
  const angleRange = [20 * deg, 160 * deg];
  function bisect(f, low, high) {
    const first = f(low), last = f(high);
    if (Math.abs(first) < 1e-8) return low;
    if (Math.abs(last) < 1e-8) return high;
    if (Math.sign(first) === Math.sign(last)) return null;
    for (let i = 0; i < 48; i++) {
      const mid = (low + high) / 2;
      if (Math.sign(f(mid)) === Math.sign(first)) low = mid;
      else high = mid;
    }
    return (low + high) / 2;
  }
  function geometry(p, theta) {
    const sn = Math.sin(theta), cs = Math.cos(theta);
    const x = p.lowerAlong * sn + p.lowerOffset * cs;
    const y = -p.lowerAlong * cs + p.lowerOffset * sn;
    const dx = x - p.upperX, dy = y - p.upperZ;
    const ell = Math.hypot(dx, dy);
    const lengthSlope = (-dx * y + dy * x) / ell;
    const lengthCurvature = (x*x + y*y - dx*x - dy*y - lengthSlope*lengthSlope) / ell;
    return { x, y, ell, lengthSlope, lengthCurvature, hubX: p.arm * sn, hubZ: -p.arm * cs };
  }
  function pose(p, theta) {
    const g = geometry(p, theta);
    const dz = g.hubX, d2z = -g.hubZ;
    const compression = p.extended - g.ell;
    const ratio = -g.lengthSlope / dz;
    const ratioSlope = (-g.lengthCurvature - ratio * d2z) / (dz * dz);
    const spring = p.rate * (p.preload + compression);
    return {
      ...g, theta, compression, ratio, spring,
      force: spring * ratio,
      stiffness: p.rate * ratio * ratio + spring * ratioSlope,
      energy: p.rate * (p.preload * compression + compression * compression / 2) / 1000,
    };
  }
  function solve(p) {
    if (p.extended <= p.compressed) return { error: 'Extended shock length must exceed compressed length.' };
    if (p.lowerAlong >= p.arm) return { error: 'Place the lower shock eye within the arm length.' };
    const [low, high] = angleRange;
    const length = theta => geometry(p, theta).ell;
    const count = 360;
    const runs = [];
    let first = null;
    for (let i = 0; i <= count; i++) {
      const q = low + (high - low) * i / count;
      if (geometry(p, q).lengthSlope < -1e-7) {
        if (first === null) first = q;
      } else if (first !== null) {
        runs.push([first, q - (high - low) / count]);
        first = null;
      }
    }
    if (first !== null) runs.push([first, high]);
    const candidates = runs.map(([a,b]) => [
      bisect(t => length(t) - p.extended, a,b),
      bisect(t => length(t) - p.compressed, a,b),
    ]).filter(([a,b]) => a !== null && b !== null && a < b);
    if (candidates.length !== 1) return {
      error:'These mounts do not give one continuous compression sweep between both shock limits (20°–160°).',
    };
    const [droop, bump] = candidates[0];
    const start = pose(p, droop), end = pose(p, bump);
    const samples = Array.from({length:241}, (_,i) => pose(p,droop+(bump-droop)*i/240));
    const roots = [];
    for (let i = 1; i < samples.length; i++) {
      const a = samples[i-1], b = samples[i];
      if ((a.force-p.load)*(b.force-p.load)>0) continue;
      const theta = bisect(t => pose(p,t).force-p.load,a.theta,b.theta);
      if (theta !== null && !roots.some(t => Math.abs(theta-t)<1e-6)) roots.push(theta);
    }
    if (p.rate === 0 && p.load === 0) roots.length = 0;
    const equilibria = roots.map(theta => pose(p,theta));
    const stable = equilibria.filter(q => q.stiffness > 1e-8);
    return { p, start, end, samples, equilibria, stable, ride: stable.length === 1 ? stable[0] : null };
  }
  function atHeight(model, z) {
    if (!model || model.error || z < model.start.hubZ - 1e-7 || z > model.end.hubZ + 1e-7) return null;
    return pose(model.p, Math.acos(Math.max(-1, Math.min(1, -z/model.p.arm))));
  }
  return { stock, geometry, pose, solve, atHeight, deg };
})();
