// Runs every engine through a start, an idle and full throttle, and checks the results.
// The same test, with the same limits, as `firing-order --test` in the C++ project.
//
//   node test/self-test.mjs         all of them
//   node test/self-test.mjs 1/4     the first quarter, to split the work over several machines
import { engines, Engine, Studio } from '../firing-order.js';

export function check(spec) {
  const e = new Engine(spec), studio = new Studio();
  e.start();
  const left = new Float32Array(512), right = new Float32Array(512);
  const perSecond = Math.trunc(48000 / 512), began = performance.now();
  let idle = 0, idleBlocks = 0, top = 0, power = 0, finite = true;
  for (let b = 0; b < 15 * perSecond; ++b) {
    if (b === 11 * perSecond) e.setThrottle(1);
    studio.render(e, left, right);
    if (b >= 7 * perSecond && b < 11 * perSecond) { idle += e.rpm(); ++idleBlocks; }
    top = Math.max(top, e.rpm());
    for (const channel of [left, right]) for (const x of channel) {
      if (b >= 11 * perSecond) power += x * x;
      if (!Number.isFinite(x) || Math.abs(x) > 1) finite = false;
    }
  }
  idle /= idleBlocks;
  const loudness = Math.sqrt(power / (4 * perSecond * 512 * 2));
  const ok = finite && Math.abs(idle - spec.idle) < 0.12 * spec.idle && loudness > 0.03
             && top > spec.redline * (spec.propeller ? 0.80 : 0.95) && top < spec.redline * 1.05;
  return { name: spec.name, ok, finite, idle, top, loudness, load: (performance.now() - began) / 15000 };
}

/** The engines in one share of the work: "2/4" is the second of four. */
export function share(part = '1/1') {
  const [mine, all] = part.split('/').map(Number);
  if (!(mine >= 1 && mine <= all)) throw new RangeError(`Expected something like 1/4, not ${part}`);
  return [...engines.entries()].filter(([i]) => i % all === mine - 1);
}

export function line(r, spec) {
  const n = (x, w) => x.toFixed(0).padStart(w);
  return `${r.ok ? 'ok  ' : 'FAIL'} ${r.name.padEnd(22)} idle ${n(r.idle, 5)} (target ${n(spec.idle, 5)})   top ${n(r.top, 6)} (redline ${n(spec.redline, 6)})`
       + `   loudness ${r.loudness.toFixed(2)}   ${(100 * r.load).toFixed(0)}% of real time`;
}

if (typeof process !== 'undefined' && process.argv?.[1]?.endsWith('self-test.mjs')) {
  let failed = 0;
  for (const [, spec] of share(process.argv[2])) { const r = check(spec); failed += !r.ok; console.log(line(r, spec)); }
  console.log(failed ? `${failed} engines failed.` : 'All passed.');
  process.exit(failed ? 1 : 0);
}
