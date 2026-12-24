// Is this still the same engine? Renders every engine with the original C++ program and with
// this port, over the same 14-second drive, and compares what the car did and how it sounded.
//
//   node test/compare.mjs path/to/firing-order [1/4]
//
// The two can't match to the last bit for long: sin() and exp() round differently from one maths
// library to the next, and sooner or later that tips a random misfire the other way. So this
// compares the revs, the loudness and the balance of each octave, and reports how long the two
// recordings stay the same. The limits leave room for that drift: start this port's own engines
// a billionth of a radian per second faster, and they end up as far as 7.5% and 1.6 dB apart.
import { execFileSync } from 'node:child_process';
import { mkdtempSync, readFileSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { render, encodeWav } from '../firing-order.js';
import { share } from './self-test.mjs';

const SECONDS = 14, LIMITS = { rpm: 9, loudness: 1, octave: 3 };       // % of redline (typical), dB, dB
const binary = process.argv[2];
if (!binary) { console.error('usage: node test/compare.mjs path/to/firing-order'); process.exit(2); }

const samples = (bytes) => {                                            // a WAV file's left channel, -1..1
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength), out = new Float64Array((bytes.byteLength - 44) / 4);
  for (let i = 0; i < out.length; ++i) out[i] = view.getInt16(44 + 4 * i, true) / 32768;
  return out;
};
const dB = (power) => 10 * Math.log10(power + 1e-20);
const meanSquare = (x) => x.reduce((sum, v) => sum + v * v, 0) / x.length;

function fft(re, im) {
  const n = re.length;
  for (let i = 1, j = 0; i < n; ++i) {
    let bit = n >> 1; for (; j & bit; bit >>= 1) j ^= bit; j ^= bit;
    if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; }
  }
  for (let len = 2; len <= n; len *= 2) for (let i = 0; i < n; i += len) for (let k = 0; k < len / 2; ++k) {
    const a = -2 * Math.PI * k / len, c = Math.cos(a), s = Math.sin(a), p = i + k, q = p + len / 2;
    const x = re[q] * c - im[q] * s, y = re[q] * s + im[q] * c;
    re[q] = re[p] - x; im[q] = im[p] - y; re[p] += x; im[p] += y;
  }
}
function octaves(x) {                                                   // power around 63, 125, 250 ... 8000 Hz
  const N = 4096, bands = new Float64Array(8);
  for (let at = 0; at + N <= x.length; at += N) {
    const re = Float64Array.from({ length: N }, (_, i) => x[at + i] * (0.5 - 0.5 * Math.cos(2 * Math.PI * i / N))), im = new Float64Array(N);
    fft(re, im);
    for (let k = 1; k < N / 2; ++k) {
      const b = Math.round(Math.log2(k * 48000 / N / 62.5));
      if (b >= 0 && b < 8) bands[b] += re[k] ** 2 + im[k] ** 2;
    }
  }
  return [...bands].map(dB);
}

const folder = mkdtempSync(join(tmpdir(), 'firing-order-'));
let failed = 0, cppTime = 0, jsTime = 0;
console.log('engine                 rpm apart    loudness   worst octave   identical for   C++ load   JS load');
for (const [i, spec] of share(process.argv[3])) {
  const file = join(folder, 'cpp.wav');
  let t0 = performance.now();
  const log = execFileSync(binary, ['--trace', String(i + 1), file, String(SECONDS)], { encoding: 'utf8' });
  const cppTook = performance.now() - t0;
  const wasRpm = [...log.matchAll(/rpm\s+(\d+) gear/g)].map((m) => +m[1]);

  const isRpm = []; let block = 0;
  t0 = performance.now();
  const r = render(i, SECONDS, { onBlock: (t) => { if (block++ % 19 === 0) isRpm.push(t.rpm); } });
  const jsTook = performance.now() - t0;
  const was = samples(readFileSync(file)), is = samples(new Uint8Array(encodeWav(r.left, r.right)));
  if (was.length !== is.length || wasRpm.length !== isRpm.length) throw new Error(`${spec.name}: lengths differ, ${was.length} and ${is.length}`);

  const rpm = 100 * Math.sqrt(meanSquare(wasRpm.map((x, k) => x - isRpm[k]))) / spec.redline;
  const loudness = dB(meanSquare(is)) - dB(meanSquare(was));
  const a = octaves(was), b = octaves(is), loudest = Math.max(...a);
  const octave = Math.max(...a.map((x, k) => (x > loudest - 40 ? Math.abs(x - b[k]) : 0)));
  let same = 0; while (same < was.length && Math.abs(was[same] - is[same]) < 1.5 / 32768) ++same;   // within one step of a 16-bit file

  const ok = rpm < LIMITS.rpm && Math.abs(loudness) < LIMITS.loudness && octave < LIMITS.octave;
  failed += !ok; cppTime += cppTook; jsTime += jsTook;
  const load = (ms) => `${(ms / (SECONDS + 0.85) / 10).toFixed(0)}%`.padStart(8);
  console.log(`${spec.name.padEnd(22)} ${`${rpm.toFixed(2)}%`.padStart(9)} ${`${loudness.toFixed(2)} dB`.padStart(11)} ${`${octave.toFixed(2)} dB`.padStart(14)} ${`${(same / 48000).toFixed(2)} s`.padStart(15)}  ${load(cppTook)}  ${load(jsTook)}${ok ? '' : '   TOO FAR'}`);
}
rmSync(folder, { recursive: true });
console.log(`\nJavaScript took ${(jsTime / cppTime).toFixed(1)} times as long as C++.`);
console.log(failed ? `${failed} engines have drifted from the original.` : 'Every engine matches the original.');
process.exit(failed ? 1 : 0);
