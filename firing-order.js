// =============================================================================
//  FIRING ORDER WEB  -  a physically based engine sound simulator for browsers
//  SPDX-License-Identifier: MIT
// =============================================================================
//
//  A JavaScript port of Firing Order by Meenic, https://github.com/Meenic/firing-order
//  (C++17, MIT). Ported from commit 5a431e8, version 1.1.1.
//
//  There are no audio samples and no dependencies in here. Every sound is the
//  by-product of a small engine simulation that runs 96,000 times a second:
//
//    * each cylinder has a real volume, pressure, temperature and gas mass
//    * valves / ports open by crank angle and let gas flow through them
//    * fuel burns over a range of crank angle, which pushes the piston
//    * pressure waves travel along headers, collectors, mufflers and tailpipes,
//      reflect at every joint, and steepen into the "rasp" of a loud exhaust
//    * the crankshaft, clutch, gearbox and car are what set the RPM
//
//  This one file is loaded twice: by your page, as a library, and by the browser's
//  audio thread, as an AudioWorklet module (see section 10). That is why it has no
//  imports and touches nothing browser-specific while it loads.
//
//  Sections 1 to 8 follow the C++ file closely, with the same names in the same
//  order, so a change over there is easy to carry over here.
//
//  ADD YOUR OWN ENGINE: see section 5, or pass an object to setEngine().
// =============================================================================

// =============================================================================
//  1. CONSTANTS AND SMALL HELPERS
// =============================================================================

const PI   = Math.PI;
const RATE = 48000;               // output sample rate
const SR   = RATE * 2;            // simulation rate (2x oversampled)
const DT   = 1 / SR;

const PATM = 101325;              // Pa
const RGAS = 287;                 // J/(kg K)
const GAM  = 1.33;                // heat capacity ratio (hot-gas average)

const clampd   = (x, lo, hi) => x < lo ? lo : (x > hi ? hi : x);
const smooth01 = (x) => { x = clampd(x, 0, 1); return x * x * (3 - 2 * x); };
const lpCoef   = (fc, sr = SR) => 1 - Math.exp(-2 * PI * fc / sr);

// Very small numbers make CPUs crawl. C++ can tell the CPU to round them to zero;
// here the filters are swept once per block instead, see flushTiny().
const TINY = 1e-30;
const flush = (x) => x < TINY && x > -TINY ? 0 : x;

class Rng {
  s = 0x9E3779B9 | 0;
  uni() {                                                           // 0..1
    let s = this.s;
    s ^= s << 13; s ^= s >>> 17; s ^= s << 5;
    this.s = s;
    return (s >>> 0) * (1 / 4294967296);
  }
  bi()    { return this.uni() * 2 - 1; }                            // -1..1
  gauss() { return (this.uni() + this.uni() + this.uni() + this.uni() - 2) * 1.732; }
}

class OnePole {                                                     // 6 dB/oct low-pass
  a = 1; z = 0;
  set(fc, sr = SR) { this.a = lpCoef(fc, sr); }
  lp(x) { return this.z += this.a * (x - this.z); }
  hp(x) { this.z += this.a * (x - this.z); return x - this.z; }
  flushTiny() { this.z = flush(this.z); }
}

class Biquad {
  b0 = 1; b1 = 0; b2 = 0; a1 = 0; a2 = 0; z1 = 0; z2 = 0;
  bandpass(f, q, sr) {
    const w = 2 * PI * f / sr, al = Math.sin(w) / (2 * q), a0 = 1 + al;
    this.b0 = al / a0; this.b1 = 0; this.b2 = -this.b0; this.a1 = -2 * Math.cos(w) / a0; this.a2 = (1 - al) / a0;
  }
  lowpass(f, q, sr) {
    const w = 2 * PI * f / sr, al = Math.sin(w) / (2 * q), a0 = 1 + al, c = Math.cos(w);
    this.b1 = (1 - c) / a0; this.b0 = this.b2 = this.b1 / 2; this.a1 = -2 * c / a0; this.a2 = (1 - al) / a0;
  }
  run(x) {
    const y = this.b0 * x + this.z1;
    this.z1 = this.b1 * x - this.a1 * y + this.z2;
    this.z2 = this.b2 * x - this.a2 * y;
    return y;
  }
  flushTiny() { this.z1 = flush(this.z1); this.z2 = flush(this.z2); }
}

// A power of two, so that a position wraps around with a single "and".
const delaySize = (maxSamples) => { let n = 16; while (n < Math.floor(maxSamples) + 8) n *= 2; return n; };

class Delay {
  buf = null; mask = 0; w = 0;
  init(maxSamples) { const n = delaySize(maxSamples); this.buf = new Float32Array(n); this.mask = n - 1; }
  write(x) { this.buf[this.w] = flush(x); this.w = (this.w + 1) & this.mask; }
  read(d) {                                                         // d >= 1
    const i = d | 0, f = d - i, at = this.w - i;
    return this.buf[at & this.mask] * (1 - f) + this.buf[(at - 1) & this.mask] * f;
  }
}

// =============================================================================
//  2. PIPES: one-dimensional pressure waves running in both directions
// =============================================================================

// The busiest code in the file: a V12 runs over thirty of these at every step. So the two
// delay lines and the two low-pass filters of the C++ version are written out in place here.
class Pipe {
  fwd = null; bwd = null; mask = 0; w = 0;      // fwd runs away from the engine, bwd runs back
  loss = 1; zF = 0; zB = 0;                     // wall friction eats the high frequencies
  D = 10;                                       // travel time in samples
  Z = 1; Y = 1;                                 // impedance, admittance
  g = 1;                                        // broadband loss
  steep = 0; shF = 0;                           // wave steepening (loud peaks travel faster)
  outF = 0; outB = 0;                           // what arrives at the far end / the engine end

  init(len, area, c, rho, lossHz, gain, steepness) {
    this.Z = rho * c / area; this.Y = 1 / this.Z;
    this.D = Math.max(3, len / c * SR);
    const size = delaySize(this.D * 1.5 + 8);
    this.fwd = new Float32Array(size); this.bwd = new Float32Array(size); this.mask = size - 1;
    this.loss = lpCoef(lossHz);
    this.g = gain; this.steep = steepness;
    return this;
  }
  arrive(speed) {                               // speed: relative speed of sound (hot gas is faster)
    const { fwd, bwd, mask, w, loss, g } = this, d = this.D / speed;
    // Finite-amplitude waves: crests catch up with troughs and form shock fronts.
    const k = clampd(this.outF * 8.9e-6 * this.steep, -0.14, 0.14);
    const shF = this.shF += 0.25 * (k - this.shF);
    const dF = Math.max(1, d * (1 - shF)), iF = dF | 0, fF = dF - iF;
    const dB = Math.max(1, d),             iB = dB | 0, fB = dB - iB;
    const xF = fwd[(w - iF) & mask] * (1 - fF) + fwd[(w - iF - 1) & mask] * fF;
    const xB = bwd[(w - iB) & mask] * (1 - fB) + bwd[(w - iB - 1) & mask] * fB;
    this.outF = (this.zF += loss * (xF - this.zF)) * g;
    this.outB = (this.zB += loss * (xB - this.zB)) * g;
  }
  send(inF, inB) {
    const { w } = this;
    this.fwd[w] = flush(inF); this.bwd[w] = flush(inB);
    this.w = (w + 1) & this.mask;
  }
  flushTiny() {
    this.zF = flush(this.zF); this.zB = flush(this.zB);
    this.shF = flush(this.shF); this.outF = flush(this.outF); this.outB = flush(this.outB);
  }
}

// Gas flow through a valve between a volume (cylinder) and the end of a pipe.
// Solved implicitly, so it stays stable no matter how far the valve is open.
// Returns mass flow out of the volume in kg/s; Upipe[0] is the flow entering the pipe.
const Upipe = new Float64Array(1);
function valveFlow(Pc, Tc, V, Pp, Tp, Z, A) {
  if (Pp < 0.1 * PATM) Pp = 0.1 * PATM;
  const d    = Pc - Pp;
  const out  = d >= 0;
  const Pu   = out ? Pc : Pp, Pd = out ? Pp : Pc, Tu = out ? Tc : Tp;
  const rho  = Pu / (RGAS * Tu);
  // Volume change on the way through: the gas expands, and takes on the pipe's temperature.
  const rat  = Math.min(6, Pu / Pd) * (out ? Tp / Tc : 1);
  const comp = GAM * Pc * DT / V;
  const Zt   = out ? Z * rat + comp : Z + comp * rat;
  const k    = 2 * A * A / rho;
  let U = 0.5 * (-k * Zt + Math.sqrt(k * k * Zt * Zt + 4 * k * Math.abs(d)));
  U = Math.min(U, 0.67 * A * Math.sqrt(RGAS * Tu));                 // choked at sonic speed
  if (!out) {                                                       // density at the actual port pressure
    Upipe[0] = -U;
    return -U * Math.max(0.1 * PATM, Pp - Z * U) / (RGAS * Tp);
  }
  Upipe[0] = U * rat;
  return U * rho;
}

// =============================================================================
//  3. ENGINE DESCRIPTION
// =============================================================================

// Everything an engine can set, with its default. Only cyl and exhaust are required.
const DEFAULTS = {
  name: 'Custom engine', blurb: '',
  kind: 'fourStroke',                    // 'fourStroke', 'twoStroke' or 'rotary'
  diesel: false,
  cyl: [],                               // { fireDeg, bank, headerLen (m), header }, header -1 = its own

  litres: 2, boreStroke: 1.0, compression: 10.5, rodRatio: 1.7,
  idle: 850, redline: 6500, inertia: 0.12,
  breath: 1.0,                           // valve area multiplier
  evo: 128, evc: 374, ivo: 346, ivc: 588, // valve timing, deg after firing TDC
  friction: 1.0,
  burnVar: 0.03,                         // how much each combustion differs
  burnDur: 52,
  flap: false,                           // the sound comes from a loose flap, see flapSound()

  headerDia: 0.042,
  exhaust: [],                           // per bank, collector to tip: [length m, diameter m, loss Hz, gain 0..1]
  crossAfter: -1,                        // X-pipe after this exhaust section
  crossMix: 0,
  steep: 1.0,                            // exhaust rasp
  exNoise: 1.0,                          // turbulence hiss
  airHz: 11000,                          // distance to the listener dulls the exhaust

  runnerLen: 0.32, plenum: 3.0,          // metres, litres
  ductLen: 0.45,

  blown: 'none',                         // 'none', 'turbo' or 'roots'
  boostBar: 0, spool: 1.0, whistle: 1.0,
  bov: 'none',                           // 'none', 'blowOff' or 'flutter'

  crackle: 0.0,                          // pops on the overrun, 0..1
  exLevel: 1, inLevel: 0.35, mechLevel: 0.18, gearWhine: 0,
  block: [850, 1900, 3600],              // structure resonances, Hz

  mass: 1400, vmax: 260,                 // vehicle
  gears: 6,
  spread: 4.2, shiftTime: 0.22,          // first-to-top ratio spread; under 0.1 s = quick-shift
  grip: 0.9,                             // tyre grip through the driven wheels, in g
  squeal: 1.0,                           // tyre noise (0 on dirt)
  pedalTime: 0.20,                       // seconds for the foot to push the gas right down
  propeller: false,                      // propeller load instead of a car
  propGear: 1.0, propBlades: 3, propLevel: 0.5,
};

const CHOICES = {
  kind: ['fourStroke', 'twoStroke', 'rotary'],
  blown: ['none', 'turbo', 'roots'],
  bov: ['none', 'blowOff', 'flutter'],
};

/** Fills in the defaults and checks a description, so mistakes fail here and not as silence. */
function defineEngine(given) {
  const bad = (why) => { throw new TypeError(`Engine "${given?.name ?? 'unnamed'}": ${why}`); };
  if (!given || typeof given !== 'object') bad('expected an object');
  for (const key of Object.keys(given)) if (!(key in DEFAULTS)) bad(`unknown setting "${key}"`);
  const s = { ...DEFAULTS, ...given };
  for (const [key, fallback] of Object.entries(DEFAULTS)) {
    if (typeof fallback === 'number' && !Number.isFinite(s[key])) bad(`${key} must be a number`);
  }
  for (const [key, allowed] of Object.entries(CHOICES)) {
    if (!allowed.includes(s[key])) bad(`${key} must be one of: ${allowed.join(', ')}`);
  }
  if (!s.cyl.length) bad('cyl needs at least one cylinder');
  if (!s.exhaust.length) bad('exhaust needs at least one pipe');
  if (s.kind === 'rotary' && s.cyl.length % 3) bad('a rotary needs three cyl entries per rotor, one for each face');
  s.cyl = s.cyl.map((c) => ({ bank: 0, headerLen: 0.5, header: -1, ...c }));
  const banks = new Set(s.cyl.map((c) => c.bank));
  for (let b = 0; b < banks.size; ++b) if (!banks.has(b)) bad('banks must be numbered 0, 1, 2 with no gaps');
  return s;
}

// =============================================================================
//  4. THE ENGINE SIMULATION
// =============================================================================

class Cylinder {
  fireDeg = 0; sin = 0; cos = 1; bank = 0; header = null; bit = 0;
  V = 0; P = PATM; T = 400; m = 0; mf = 0;      // volume, pressure, temp, mass, fresh mass
  back = 0;                                     // burnt gas pushed back into the intake
  Q = 0; xb = 0; burnStart = 0; burnDur = 50;   // heat release
  burning = false;
  Ux = 0;                                       // last exhaust flow
  trim = 1;                                     // each cylinder is a little different
  Pcc = PATM;                                   // crankcase pressure (two-stroke)
  lastPh = 0;
  runner = new Pipe();
}

class Header { pipe = new Pipe(); bank = 0; U = 0; Ulast = 0; }

class Bank {
  pipes = []; heads = [];
  tip = new OnePole(); n1 = new OnePole(); n2 = new OnePole(); air = new OnePole();
  fuel = 0; popEnv = 0; popTail = 0; popAmp = 0; popRise = 0; popTau = 0.002; panL = 0.7; panR = 0.7;
  pj = 0; fIn = 0;
}

// Values that fade towards zero and would otherwise linger as very small numbers.
const FADING = ['clunk', 'tick', 'sqEnv', 'accel', 'slip', 'exFlow', 'throttleFlow', 'thrLP', 'lastThr', 'rateLP', 'torqueLP',
                'showT', 'alpha', 'turbo', 'heat', 'boost', 'wob', 'push', 'gut', 'flapV', 'flowWas', 'twist', 'shaftT'];

class Engine {
  // What step() leaves behind: exhaust (stereo), intake, mechanical and road noise.
  exL = 0; exR = 0; inlet = 0; mech = 0; road = 0;
  fired = 0;                                    // one bit per cylinder that has lit since you last cleared it

  // Sums over the cylinders within one step.
  torque = 0; knock = 0; runnerFlow = 0;

  rng = new Rng();
  cyls = []; headers = []; banks = [];
  duct = new Pipe(); ductTip = new OnePole(); inNoise = new OnePole();

  cycle = 720; norm = 1;                        // shaft degrees per cycle; scale to 4-stroke degrees
  Vd = 0; Vc = 0; crankR = 0; rodL = 0; pistonA = 0;
  Aex = 0; Ain = 0; Athr = 0; Vpl = 0;

  omega = 0; thetaDeg = 0; sinCrank = 0; cosCrank = 1;
  pedal = 0; thr = 0; thrLP = 0; idleTrim = 0.02; idleAir = 0; idleSpark = 1; rateLP = 0; lastRpm = 0; brake = 0;
  gasTarget = 0; brakeTarget = 0; clutchTarget = 0; clutchPedal = 0; want = 0; alpha = 0; lastOmega = 0;
  pPlenum = PATM; boost = 0; turbo = 0; exFlow = 0; exFlowRef = 1; throttleFlow = 0;
  heat = 0.4; torqueLP = 0; peakTorque = 100;
  ignition = false; spark = false;
  catchT = 0; starter = 0; fuelCut = 0; limitHold = 0;
  limiting = false; overrun = false; cutSpark = false;
  holdRpm = false; muteExtras = false;
  kOpen = 0; kClose = 0;                        // throttle plate speed
  // gearbox and clutch
  ratios = [0];
  gear = 0; shiftFrom = 0; shiftTo = 0; queued = 0;
  shifting = false; swapped = false; quick = false; locked = false; automatic = false; launchHold = false;
  shiftT = 0; bite = 1; twist = 0; shaftT = 0; autoWait = 0; userHold = 0; matchedT = 0;
  // car
  vel = 0; accel = 0; wheel = 0; slip = 0; tyreF = 0; gTop = 1; tcCut = 0; tcHeld = 0; showT = 0;
  tcOn = true;
  bovPhase = 0; bovT = 0; bovAmp = 0; lastThr = 0;
  phTurbo = 0; phBlower = 0; phGear = 0; phStart = 0; phProp = 0;
  bovLp = new OnePole(); bovHp = new OnePole(); propLp = new OnePole(); propHp = new OnePole(); whLp = new OnePole();
  roadLp = new OnePole(); windLp = new OnePole(); windHp = new OnePole(); scrubLp = new OnePole();
  sq1 = new Biquad(); sq2 = new Biquad();
  sqEnv = 0; clunk = 0;
  wob = 0;
  // loose flap
  push = 0; gut = 0; tank = 1; flapX = -1; flapV = 0; flowWas = 0; leak = 0; grip = 1;
  sway = new OnePole(); soft = new OnePole(); wet = new OnePole(); cheeks = new Biquad();

  res0 = new Biquad(); res1 = new Biquad(); res2 = new Biquad();
  tick = 0; tickLp = new OnePole(); knockHp = new OnePole(); mechLp = new OnePole();

  gEx = 1; gIn = 1; gMech = 1;

  /**
   * @param spec    an engine from the list, or your own description
   * @param levels  from measureLevels(). Left out, it is measured now, which takes a moment.
   */
  constructor(spec, levels = measureLevels(spec)) {
    this.spec = defineEngine(spec);
    this.fourStroke = this.spec.kind === 'fourStroke';
    this.twoStroke  = this.spec.kind === 'twoStroke';
    this.rotary     = this.spec.kind === 'rotary';
    this.turbocharged = this.spec.blown === 'turbo';
    this.roots        = this.spec.blown === 'roots';
    this.#build();
    if (levels) { this.gEx = levels.exhaust; this.gIn = levels.intake; this.gMech = levels.mechanical; }
  }

  // ---- controls ------------------------------------------------------------
  // The pedals are targets: a foot needs a moment to travel, see pedals().
  setThrottle(t)   { this.gasTarget = clampd(t, 0, 1); }
  setBrake(b)      { this.brakeTarget = clampd(b, 0, 1); }
  setClutch(c)     { this.clutchTarget = clampd(c, 0, 1); }            // 1 = pedal pushed down
  setAutomatic(on) { this.automatic = on && !this.spec.propeller; }
  setTraction(on)  { this.tcOn = on; }
  toggleIgnition() { if (this.ignition) this.ignition = false; else this.start(); }
  start()          { this.ignition = true; this.starter = 5; this.catchT = 0.45 + 0.5 * this.rng.uni(); }
  stop()           { this.ignition = false; }
  warmStart()      { this.ignition = true; this.catchT = 0; this.omega = this.spec.idle * 2 * PI / 60; }

  /** Returns 'ok', 'atEnd' (no such gear) or 'tooFast' (it would over-rev the engine). */
  shift(dir) {
    const { spec } = this;
    if (spec.propeller) return 'atEnd';
    const from = this.shifting ? this.shiftTo : this.gear;
    let to = Math.max(0, Math.min(spec.gears, from + dir));
    if (to === from) return 'atEnd';
    // From neutral while rolling, pick the gear that suits the speed.
    if (from === 0) while (to < spec.gears && this.gearRpm(to) > spec.redline * 0.85) ++to;
    if (dir < 0 && to > 0 && this.gearRpm(to) > spec.redline * 1.02) return 'tooFast';
    if (this.shifting && this.swapped) { this.queued = dir; return 'ok'; }              // finish this one first
    if (this.shifting) { this.shiftTo = to; return 'ok'; }
    this.beginShift(to);
    return 'ok';
  }
  userShift(dir) { this.userHold = 2.5; return this.shift(dir); }      // the automatic leaves the driver's choice alone for a bit
  neutral() { if (this.gear || this.shifting) { this.queued = 0; this.beginShift(0); } }
  gearRpm(g) { return this.wheel * this.ratios[g] * 60 / (2 * PI); }   // rpm the wheels would ask for
  rpm() { return this.omega * 60 / (2 * PI); }

  telemetry() {
    const rpm = this.rpm();
    return {
      rpm, throttle: this.thr, pedal: this.pedal, brake: this.brake, clutch: this.clutchPedal,
      map: this.pPlenum / PATM, boost: this.boost / 1e5,
      kmh: this.vel * 3.6, nm: this.showT, kw: Math.max(0, this.showT * this.omega / 1000),
      gear: this.shifting && this.swapped ? this.shiftTo : this.gear,
      running: this.ignition && rpm > this.spec.idle * 0.5, limiter: this.limiting,
      shifting: this.shifting,
      clutchSlip: this.gear > 0 && !this.shifting && !this.locked && this.pedal > 0.03 && this.ignition,
      slip: this.slip, g: this.accel / 9.81, traction: this.tcCut > 0.08, launch: this.launchHold,
      automatic: this.automatic, tcOn: this.tcOn, fired: this.fired,
    };
  }

  // One simulation step. Fills exL, exR, inlet, mech and road.
  step() {
    const { spec, cyls, headers, banks } = this;
    this.pedals();
    this.gearbox();
    this.controls();
    const dTheta = this.omega * DT;                                    // crank radians this step
    this.thetaDeg += dTheta * (180 / PI);
    if (this.thetaDeg >= this.cycle) this.thetaDeg -= this.cycle;
    const crank = this.thetaDeg * this.norm * PI / 180;
    this.sinCrank = Math.sin(crank); this.cosCrank = Math.cos(crank);

    const gasSpeed = 0.86 + 0.18 * this.heat;
    for (let i = 0; i < headers.length; ++i) { headers[i].pipe.arrive(gasSpeed); headers[i].U = 0; }
    for (let i = 0; i < banks.length; ++i) {
      const pipes = banks[i].pipes;
      for (let k = 0; k < pipes.length; ++k) pipes[k].arrive(gasSpeed);
    }

    this.torque = this.knock = this.runnerFlow = 0;
    if (this.twoStroke) for (let i = 0; i < cyls.length; ++i) this.stepTwoStroke(cyls[i], dTheta);
    else                for (let i = 0; i < cyls.length; ++i) this.stepFourStroke(cyls[i], dTheta);

    this.stepIntake();
    this.stepExhaust();
    if (spec.flap) this.exL = this.exR = this.flapSound();
    this.stepCrank(this.torque);
    this.stepMechanical(this.knock);
    this.road = this.roadSound();

    this.exL *= this.gEx * spec.exLevel; this.exR *= this.gEx * spec.exLevel;
    this.inlet = this.inlet * this.gIn * spec.inLevel + this.blowerSound();
    if (spec.propeller) { const p = this.propSound(); this.exL += p; this.exR += p; }
  }

  // Call once per block of audio, see TINY.
  flushTiny() {
    for (const f of this.filters) f.flushTiny();
    for (const k of FADING) this[k] = flush(this[k]);
    for (const b of this.banks) b.fuel = flush(b.fuel);
  }

  // ---- construction --------------------------------------------------------
  #build() {
    const { spec, rng, headers, banks } = this;
    const n = spec.cyl.length;
    this.cycle = this.rotary ? 1080 : (this.twoStroke ? 360 : 720);
    this.norm  = this.rotary ? 720 / 1080 : 1;
    this.Vd = spec.litres * 1e-3 / n;
    if (this.rotary) this.Vd = spec.litres * 1e-3 / (n / 3);           // three faces per rotor
    this.Vc = this.Vd / (spec.compression - 1);
    const bore = Math.cbrt(4 * this.Vd * spec.boreStroke / PI);
    const pistonA = this.pistonA = PI * bore * bore / 4;
    this.crankR = this.Vd / pistonA / 2;
    this.rodL = this.crankR * 2 * spec.rodRatio;
    this.Aex = 0.120 * pistonA * spec.breath;
    this.Ain = 0.155 * pistonA * spec.breath;
    const breathers = this.rotary ? n / 3 : n;
    // Few cylinders share a throttle poorly (their intake strokes do not overlap), so it must be larger.
    this.Athr = 0.085 * pistonA * breathers * spec.breath * Math.pow(Math.max(1, 4 / breathers), 0.7);
    if (this.twoStroke) this.Athr *= 1.4;
    this.Vpl = spec.plenum * 1e-3;

    const cEx = 575, rhoEx = 0.40, cIn = 345, rhoIn = 1.19;

    const nb = Math.max(...spec.cyl.map((c) => c.bank)) + 1;
    for (let b = 0; b < nb; ++b) banks.push(new Bank());
    const Sh = PI * spec.headerDia * spec.headerDia / 4;

    spec.cyl.forEach((s, i) => {
      const c = new Cylinder();
      c.fireDeg = s.fireDeg; c.bank = s.bank; c.bit = 1 << i;
      c.trim = 1 + 0.012 * rng.bi();
      const turn = s.fireDeg * this.norm * PI / 180;
      c.sin = Math.sin(turn); c.cos = Math.cos(turn);
      c.V = this.volume(0, 1); c.m = PATM * c.V / (RGAS * 400);
      const Sr = 0.28 * pistonA * spec.breath;
      c.runner.init(spec.runnerLen * (1 + 0.008 * rng.bi()), Sr, cIn, rhoIn, 6500, 1.0, 0);   // no broadband loss: it would act as an air leak
      const h = s.header < 0 ? headers.length : s.header;
      if (h >= headers.length) {
        while (headers.length <= h) headers.push(new Header());
        headers[h].bank = s.bank;
        headers[h].pipe.init(s.headerLen * (1 + 0.004 * rng.bi()), Sh, cEx * 1.06, rhoEx, 14000, 0.985, spec.steep);
        banks[s.bank].heads.push(headers[h]);
      }
      c.header = headers[h];
      this.cyls.push(c);
    });
    banks.forEach((bk, b) => {
      for (const [len, dia, lossHz, gain] of spec.exhaust) {
        // small left/right length differences keep the two tips from sounding cloned
        bk.pipes.push(new Pipe().init(len * (1 + 0.035 * b / Math.max(1, nb)), PI * dia * dia / 4,
                                      cEx * 0.95, rhoEx, lossHz, gain, spec.steep));
      }
      const rTip = spec.exhaust.at(-1)[1] / 2;
      bk.tip.set(clampd(0.18 * cEx / rTip, 800, 9000));
      bk.n1.set(3200); bk.n2.set(260); bk.air.set(spec.airHz);
      const pan = nb === 1 ? 0 : (2 * b / (nb - 1) - 1) * 0.55;
      bk.panL = Math.cos((pan + 1) * PI / 4); bk.panR = Math.sin((pan + 1) * PI / 4);
    });

    this.duct.init(spec.ductLen, this.Athr * 1.7, cIn, rhoIn, 7000, 0.97, 0);
    this.ductTip.set(clampd(0.18 * cIn / Math.sqrt(this.Athr * 1.7 / PI), 500, 6000));
    this.inNoise.set(3500);

    this.res0.bandpass(spec.block[0], 2.2, SR); this.res1.bandpass(spec.block[1], 3.0, SR); this.res2.bandpass(spec.block[2], 3.0, SR);
    this.tickLp.set(5500); this.knockHp.set(700); this.mechLp.set(9000);
    this.kOpen = lpCoef(25); this.kClose = lpCoef(spec.shiftTime < 0.1 ? 18 : 11);
    this.bovLp.set(5200); this.bovHp.set(900); this.propLp.set(700); this.propHp.set(60); this.whLp.set(9000);
    this.roadLp.set(260); this.windLp.set(900); this.windHp.set(250); this.scrubLp.set(2600);
    this.sway.set(2.5); this.soft.set(2600); this.wet.set(3500); this.cheeks.bandpass(250, 1.1, SR);
    this.sq1.bandpass(815, 14, SR); this.sq2.bandpass(1240, 11, SR);

    const perCycle = this.twoStroke ? 2 : 1;
    const shown = spec.litres * (this.rotary ? 2 : 1);
    this.peakTorque = 95 * shown * perCycle * (1 + 0.8 * spec.boostBar);
    this.exFlowRef = shown * 1e-3 * perCycle * 1.1 * spec.redline / 120 * 0.42;
    this.gTop = spec.redline * 2 * PI / 60 / (spec.vmax / 3.6);
    for (let g = 1; g <= spec.gears; ++g) {
      const u = (spec.gears - g) / (spec.gears - 1);
      this.ratios.push(spec.gears === 1 ? this.gTop : this.gTop * Math.pow(spec.spread, Math.pow(u, 1.12)));
    }

    this.filters = [...Object.values(this).filter((v) => v instanceof OnePole || v instanceof Biquad || v instanceof Pipe),
                    ...this.cyls.map((c) => c.runner), ...headers.map((h) => h.pipe),
                    ...banks.flatMap((b) => [...b.pipes, b.tip, b.n1, b.n2, b.air])];
  }

  // ---- geometry ------------------------------------------------------------
  // Cylinder volume, given the sine and cosine of its angle past top dead centre.
  volume(sin, cos) {
    if (this.rotary) return this.Vc + this.Vd * 0.5 * (1 - cos);
    const { crankR, rodL } = this, s = crankR * sin;
    return this.Vc + this.pistonA * (crankR + rodL - crankR * cos - Math.sqrt(rodL * rodL - s * s));
  }
  // The same for a cylinder on the move. All of them share one crankshaft, so its sine and cosine
  // are worked out once per step and turned by each cylinder's own angle: sin(x - y), cos(x - y).
  volumeNow(c) {
    const { sinCrank, cosCrank } = this;
    return this.volume(sinCrank * c.cos - cosCrank * c.sin, cosCrank * c.cos + sinCrank * c.sin);
  }
  // Opening of a valve (smooth cam) or port (quick, square-ish) at an angle, 0..1.
  opening(ph, open, close) {
    const u = (ph - open) / (close - open);
    if (u <= 0 || u >= 1) return 0;
    const s = Math.sin(PI * u);
    return this.fourStroke ? s * s * (1.35 - 0.35 * s * s) : Math.sqrt(s);
  }

  // ---- the driver's feet ----------------------------------------------------------
  travel(now, to, secondsUp, secondsDown) {
    return now + clampd(to - now, -DT / secondsDown, DT / secondsUp);
  }
  pedals() {
    const { pedalTime } = this.spec;
    this.pedal       = this.travel(this.pedal, this.gasTarget, pedalTime, pedalTime * 0.55);
    this.brake       = this.travel(this.brake, this.brakeTarget, 0.25, 0.12);
    this.clutchPedal = this.travel(this.clutchPedal, this.clutchTarget, 0.09, 0.11);
  }

  // ---- gearbox: what the driver's hand, foot and the gearbox do during a shift ----------
  beginShift(to) {
    this.shiftFrom = this.gear; this.shiftTo = to; this.shifting = true; this.swapped = false; this.shiftT = this.matchedT = 0;
    this.quick = this.spec.shiftTime < 0.1 && this.gear > 0 && to > this.gear;
    if (this.gear === 0) { this.bite = 0; this.locked = false; }
  }
  swapGear() {
    this.gear = this.shiftTo; this.swapped = true; this.twist = 0;
    this.clunk = 6 + 9 * clampd(Math.abs(this.shaftT) / this.peakTorque, 0, 1);         // dogs / synchros engaging
  }
  finishShift() {
    this.shifting = false; this.autoWait = Math.max(0.30, this.userHold); this.userHold = 0;
    if (this.queued) { const q = this.queued; this.queued = 0; this.shift(q); }
  }
  gearbox() {
    const { spec, omega, pedal } = this;
    this.alpha += ((omega - this.lastOmega) / DT - this.alpha) * DT * 70; this.lastOmega = omega;       // crank acceleration
    this.want = pedal; this.cutSpark = false;
    let biteTo = 1, open = 0.045, close = 0.12;
    this.launchHold = spec.crackle >= 0.3 && !spec.diesel && this.ignition && this.gear === 1 && !this.shifting
                      && this.brake > 0.35 && pedal > 0.75 && this.vel < 0.7;

    if (this.shifting) {
      this.shiftT += DT;
      const S = spec.shiftTime, idleW = spec.idle * 2 * PI / 60, redW = spec.redline * 2 * PI / 60;
      const wt = Math.max(this.wheel * this.ratios[this.shiftTo], idleW);                // crank speed the new gear needs
      if (this.shiftTo === 0) {                                                          // out of gear
        biteTo = 0; open = 0.025;
        if (this.bite < 0.05 || this.gear === 0) { this.swapGear(); this.bite = 1; this.locked = false; this.finishShift(); }
      } else if (this.quick) {                                                           // sequential / dual clutch, foot stays down
        this.cutSpark = !(this.swapped && omega < wt * 1.05) && this.shiftT < S * 1.2 + 0.15;
        open = S * 0.3; close = S * 0.6;
        biteTo = this.swapped ? 1 : 0;
        if (!this.swapped && this.bite < 0.1 && this.shiftT > S * 0.5) { this.swapGear(); this.locked = true; }
        if (this.swapped && this.bite > 0.99 && !this.cutSpark) this.finishShift();
      } else if (this.shiftTo > this.shiftFrom && this.shiftFrom > 0) {                  // foot lifts, clutch, lever, clutch, foot down
        this.want = this.swapped ? pedal * smooth01((this.bite - 0.25) / 0.6) : 0;
        biteTo = this.swapped || this.shiftT < 0.03 ? 1 : 0;
        close = S * 0.8;
        if (!this.swapped && this.bite < 0.05 && this.shiftT > S * 0.6) { this.swapGear(); this.locked = wt > idleW * 1.1; }
        if (this.swapped && this.bite > 0.99) this.finishShift();
      } else {                                                                           // down: blip the gas to match revs
        if (!this.swapped && this.bite < 0.05 && this.shiftT > S * 0.5) { this.swapGear(); this.locked = wt > idleW * 1.1; this.bite = 0; }
        const ahead = omega + this.alpha * 0.050;                                        // where the revs are heading
        if (Math.abs(omega - wt) < 0.030 * redW) this.matchedT += DT;
        const ready = this.swapped && (this.matchedT > 0.012 || this.shiftT > S + 0.50);
        biteTo = ready ? 1 : 0; close = 0.10;
        const blip = clampd(9 * (wt * 1.01 - ahead) / redW + 0.05, 0, 0.95);
        this.want = ready ? Math.max(pedal * smooth01((this.bite - 0.2) / 0.6), blip * (1 - this.bite) * 0.4) : blip;
        if (ready && this.bite > 0.99) this.finishShift();
      }
    } else if (this.automatic) this.automaticShifts();
    this.bite = this.travel(this.bite, biteTo, close, open);

    // Traction control: closes the throttle a little and drops the odd spark.
    if (this.tcOn && this.gear > 0 && !this.launchHold && pedal > 0.03) {
      const over = this.slip - 0.17;                                                     // aim for the peak of the tyre's grip
      this.tcHeld = clampd(this.tcHeld + over * DT * (over > 0 ? 9 : 14), 0, 0.8);
      this.tcCut = clampd(this.tcHeld + 0.6 * over, 0, 0.9) * (this.tcHeld > 0 ? 1 : 0);
    } else this.tcHeld = this.tcCut = 0;
    this.want *= 1 - 0.8 * this.tcCut;
  }
  automaticShifts() {
    if (this.autoWait > 0) { this.autoWait -= DT; return; }
    const { spec, pedal, brake } = this, red = spec.redline, r = this.rpm();
    if (!this.ignition || r < spec.idle * 0.7) return;
    if (this.gear === 0) { if (pedal > 0.03) this.shift(+1); return; }
    const up = Math.max(spec.idle * 1.8, red * (0.29 + 0.685 * pedal));
    const down = red * Math.max(0.17 + 0.55 * pedal, brake > 0.1 ? 0.32 + 0.34 * brake : 0);
    if (this.gear < spec.gears && this.locked && pedal > 0.02 && r > up && Math.abs(this.slip) < 0.25) this.shift(+1);
    else if (this.gear > 1 && this.gearRpm(this.gear - 1) < down) this.shift(-1);
  }

  // ---- idle control, limiter, turbo --------------------------------------------------
  controls() {
    const { spec, want } = this, r = this.rpm(), red = spec.redline;
    this.thrLP += (want > this.thrLP ? this.kOpen : this.kClose) * (want - this.thrLP);

    // Idle governor: bleeds in just enough air (diesel: fuel) to keep the engine turning.
    const err = clampd((spec.idle - r) / spec.idle, -1, 1);
    this.rateLP += ((r - this.lastRpm) / (DT * spec.idle) - this.rateLP) * DT * 12;      // idle speeds gained per second
    this.lastRpm = r;
    if (this.ignition && !this.holdRpm && r < spec.idle * 2.2 && this.thrLP < 0.03 && this.catchT <= 0 && !(this.gear > 0 && this.locked))
      this.idleTrim = clampd(this.idleTrim + clampd(err, -0.3, 0.4) * DT * (spec.diesel ? 0.35 : 0.014), 0.0005, spec.diesel ? 0.45 : 0.08);
    if (spec.diesel) { this.thr = clampd(Math.max(this.thrLP, clampd(this.idleTrim + 0.30 * err, 0, 0.5)), 0, 1); this.idleAir = 0; }
    else             { this.thr = clampd(this.thrLP, 0, 1); this.idleAir = clampd(this.idleTrim + 0.012 * err - 0.002 * this.rateLP, 0, 0.12); }
    this.idleSpark = r < spec.idle * 1.5 && this.thr < 0.05 ? clampd(1 + 2.5 * err, 0.45, 1.25) : 1;
    if (!this.ignition) this.thr = this.idleAir = 0;

    // Rev limiter: cuts the spark until the revs have dropped a little. Holding the brake
    // and the gas in first gear uses it as launch control, at a lower speed.
    const lim = this.launchHold ? spec.idle + 0.42 * (red - spec.idle) : red;
    if (this.limiting) { this.limitHold -= DT; if (this.limitHold <= 0 && r < lim * 0.978) this.limiting = false; }
    else if (r > lim && !this.holdRpm) { this.limiting = true; this.limitHold = 0.012; }

    // Overrun: most injected engines stop fuelling when you lift off, and ease it back in near idle.
    this.overrun = want < 0.02 && this.thrLP < 0.08 && !spec.diesel && r > spec.idle * (this.overrun ? 1.5 : 2.0);
    this.fuelCut = clampd(this.fuelCut + DT * (this.overrun ? 7 : (want > 0.02 ? -40 : -4)), 0, 1);
    if (this.catchT > 0) this.catchT -= DT;                              // still cranking, not caught yet
    this.spark = this.ignition && !this.cutSpark && !this.limiting && this.catchT <= 0;

    if (this.starter > 0) { this.starter -= DT; if (r > spec.idle * 0.7) this.starter = 0; }
    else if (this.ignition && !this.holdRpm && r < spec.idle * 0.35) this.starter = 2;   // about to stall: crank it again

    // Forced induction
    if (this.turbocharged) {
      const drive = clampd(this.exFlow / this.exFlowRef, 0, 1.6);
      const target = Math.min(1, Math.pow(drive, 0.8) * (0.25 + 0.75 * this.thr));
      const tau = (target > this.turbo ? 0.55 : 0.85) * spec.spool;
      this.turbo += (target - this.turbo) * DT / tau;
      this.boost = spec.boostBar * 1e5 * this.turbo * this.turbo;
      if (this.lastThr - this.thrLP > 0.35 && this.boost > 0.22e5 && this.bovT <= 0 && spec.bov !== 'none') {
        this.bovT = spec.bov === 'blowOff' ? 0.55 : 0.95;
        this.bovAmp = clampd(this.boost / (spec.boostBar * 1e5), 0, 1); this.bovPhase = 0;
        if (spec.bov === 'blowOff') this.turbo *= 0.8;
      }
      this.lastThr += (this.thrLP - this.lastThr) * DT * 9;
    } else if (this.roots) {
      this.boost = spec.boostBar * 1e5 * smooth01(this.thr * 1.3) * clampd(r / red * 1.8, 0, 1);
    }
    const load = clampd(this.exFlow / this.exFlowRef, 0, 1);
    this.heat += (load - this.heat) * DT * 1.2;
  }

  // ---- combustion ------------------------------------------------------------
  // Called once per cycle: decides how much heat this charge will release and when.
  armCombustion(c) {
    const { spec, rng } = this;
    const n = clampd(this.rpm() / spec.redline, 0, 1);
    const fresh = clampd(c.mf / Math.max(c.m, 1e-9), 0, 1), residual = 1 - fresh;
    const fuelMix = 2.55e6;                                            // J per kg of mixture
    let eff = 1, late = 0;
    c.burning = false;

    if (spec.diesel) {
      if (!this.ignition || this.limiting || this.catchT > 0) return;
      const full = c.mf * 1.75e6;
      c.Q = full * Math.min(1, this.thr) * (1 + spec.burnVar * rng.gauss()) * c.trim;
      if (this.rpm() > spec.redline * 0.97) c.Q *= clampd((spec.redline * 1.03 - this.rpm()) / (spec.redline * 0.06), 0, 1);
      c.burnStart = -9 - 7 * n; c.burnDur = 62;
      c.burning = c.Q > 0; c.xb = 0;
      c.mf *= 1 - 0.9 * clampd(c.Q / Math.max(full, 1e-9), 0, 1);      // oxygen used up
      if (c.burning) this.fired |= c.bit;
      return;
    }
    // Exhaust gas left in the cylinder slows and sometimes kills the burn -> lumpy idle.
    const dil = clampd((residual - 0.16) / 0.40, 0, 1);
    // Combustion is steadier at full load than at idle.
    const steady = 1 - 0.65 * clampd(this.pPlenum / PATM, 0, 1);
    eff = 1 - 0.45 * dil + (spec.burnVar * steady * 1.4 + 0.16 * dil) * rng.gauss();
    const fire = this.spark && !(rng.uni() < (dil - 0.62) * 0.9) && !(rng.uni() < this.tcCut * 0.5);

    if (fire && this.fuelCut > 0) {
      // On the overrun a crackle tune fires a few cylinders very late, straight into the exhaust.
      if (rng.uni() < spec.crackle * 0.45 * this.fuelCut) { late = 48 + 25 * rng.uni(); eff *= 0.95; }
      else if (rng.uni() < this.fuelCut) { this.banks[c.bank].fuel += c.mf * spec.crackle * 0.6; return; }
    }
    if (!fire) {
      if (this.catchT <= 0) this.banks[c.bank].fuel += c.mf * (0.25 + spec.crackle);     // unburnt mixture leaves
      return;
    }
    c.Q = c.mf * fuelMix * clampd(eff, 0.1, 1.25) * c.trim * this.idleSpark;
    let adv = 9 + 17 * n + 6 * (1 - clampd(this.pPlenum / PATM, 0, 1)) - 6 * dil;
    if (spec.boostBar > 0) adv -= 5 * this.boost / (spec.boostBar * 1e5);
    c.burnStart = -adv + late;
    c.burnDur = spec.burnDur * (1 + 0.55 * dil) * (1 + 0.08 * steady * rng.gauss());
    c.burning = true; c.xb = 0;
    c.mf *= 0.02;                                                      // burnt: no longer fresh mixture
    this.fired |= c.bit;
  }

  burnHeat(c, ph) {                                                    // ph: -360..360 around TDC
    if (!c.burning || ph < c.burnStart) return 0;
    const u = (ph - c.burnStart) / c.burnDur;
    let x;
    if (u >= 1) { x = 1; c.burning = false; }
    else if (this.spec.diesel) {                                       // premixed "clack", then the slow burn
      const p = clampd(u / 0.085, 0, 1);
      const share = 0.34 - 0.20 * this.thr;
      x = share * p * p * (3 - 2 * p) + (1 - share) * (1 - Math.exp(-4.6 * u));
    } else x = 1 - Math.exp(-6 * u * u * u);
    const dq = c.Q * Math.max(0, x - c.xb);
    c.xb = Math.max(c.xb, x);
    return dq;
  }

  // Shared by all engine types: compression/expansion, heat release, wall losses, crank torque.
  compress(c, Vn, ph, dTheta, under) {
    const P0 = c.P, r = (Vn - c.V) / Vn;
    let P = P0 * (1 - GAM * r + 0.5 * GAM * (GAM - 1) * r * r);
    let dq = this.burnHeat(c, ph);
    c.T = P * Vn / (c.m * RGAS);
    const hA = 1500 * this.pistonA * (0.25 + P * 4e-7) * (0.4 + this.omega * 2.2e-3);
    dq -= hA * (c.T - 460) * DT * 2.2;
    P += (GAM - 1) * dq / Vn;
    if (P < 3000) P = 3000;
    if (dTheta > 1e-7) this.torque += (0.5 * (P0 + P) - under) * (Vn - c.V) / dTheta;
    this.knock += P - P0;
    c.P = P;
    c.V = Vn;
  }

  exhaustFlow(c, A) {
    if (A <= 1e-9) { c.Ux = 0; return; }
    const h = c.header, Z = h.pipe.Z;
    const Pp = PATM + 2 * h.pipe.outB + Z * (h.Ulast - c.Ux);
    const md = valveFlow(c.P, c.T, c.V, Pp, 850, Z, A);
    let Up = Upipe[0];
    this.moveMass(c, md, 850, 0);
    Up *= 1 + 0.04 * this.spec.exNoise * this.rng.bi();                // turbulent jet at the valve
    c.Ux = Up; h.U += Up;
    this.exFlow += Math.max(0, md) * DT * 6;
  }

  // Move mass across a cylinder boundary (md > 0 leaves). fresh: share of incoming gas that can burn.
  moveMass(c, md, Tin, fresh) {
    const dm = md * DT;
    if (dm >= 0) {
      const f = Math.min(0.5, dm / c.m);
      c.P -= GAM * RGAS * c.T * dm / c.V;
      // Two-stroke ports aim the fresh charge away from the exhaust, so mostly burnt gas leaves first.
      const lost = this.twoStroke ? 0.3 : 1;
      c.m *= 1 - f; c.mf = Math.min(c.mf * (1 - f * lost), c.m * 0.97);
    } else {
      c.P -= GAM * RGAS * Tin * dm / c.V;
      c.m -= dm; c.mf -= dm * fresh;
    }
    c.P = Math.max(c.P, 3000);
    c.T = c.P * c.V / (c.m * RGAS);
  }

  // ---- four-stroke piston and rotary -------------------------------------------
  stepFourStroke(c, dTheta) {
    const { spec } = this;
    let sh = this.thetaDeg - c.fireDeg;
    if (sh < 0) sh += this.cycle;
    const a = sh * this.norm;                                          // 0..720, 0 = firing TDC
    const ph = a > 360 ? a - 720 : a;
    if (c.lastPh < -75 && ph >= -75) this.armCombustion(c);
    if (this.fourStroke) this.valveTicks(c, a);
    c.lastPh = ph;

    this.compress(c, this.volumeNow(c), ph, dTheta, PATM);
    this.exhaustFlow(c, this.Aex * this.opening(a, spec.evo, spec.evc));

    c.runner.arrive(1);
    let Up = 0;
    const Aiv = this.Ain * this.opening(a, spec.ivo, spec.ivc);
    if (Aiv > 1e-9) {
      const Pp = PATM + 2 * c.runner.outB;
      const md = valveFlow(c.P, c.T, c.V, Pp, 315, c.runner.Z, Aiv);
      Up = Upipe[0];
      this.intakeMass(c, md);
    }
    this.finishRunner(c, Up);
  }

  intakeMass(c, md) {
    if (md >= 0) { c.back += md * DT * (1 - c.mf / c.m); this.moveMass(c, md, 315, 1); }
    else {
      const burnt = Math.min(c.back, -md * DT);                        // re-breathes its own exhaust first
      c.back -= burnt;
      const share = burnt / Math.max(1e-12, -md * DT);
      this.moveMass(c, md, 315 + 250 * burnt / Math.max(1e-12, -md * DT), 1 - share);
    }
  }
  finishRunner(c, Up) {
    const { runner } = c, plen = this.pPlenum - PATM;
    const inF = runner.outB + runner.Z * Up;
    const inB = plen - runner.outF;
    this.runnerFlow += (runner.outF - inB) * runner.Y;
    runner.send(inF, inB);
  }

  // ---- two-stroke: ports plus crankcase pumping ----------------------------------
  stepTwoStroke(c, dTheta) {
    const { spec, Vd, Vc } = this;
    let a = this.thetaDeg - c.fireDeg;
    if (a < 0) a += 360;
    const ph = a > 180 ? a - 360 : a;
    if (c.lastPh < -75 && ph >= -75) this.armCombustion(c);
    c.lastPh = ph;

    const Vn = this.volumeNow(c);
    const Vcc = 2.5 * Vd - (Vn - Vc), VccOld = 2.5 * Vd - (c.V - Vc);
    c.Pcc *= Math.pow(VccOld / Vcc, 1.35);
    this.compress(c, Vn, ph, dTheta, c.Pcc);
    this.exhaustFlow(c, this.Aex * 2.3 * this.opening(a, spec.evo, 360 - spec.evo));

    // transfer ports: crankcase -> cylinder
    const At = this.Ain * 1.9 * this.opening(a, spec.ivo, 360 - spec.ivo);
    if (At > 1e-9) {
      const md = valveFlow(c.P, c.T, c.V, c.Pcc, 330, GAM * c.Pcc * DT / Vcc, At);
      this.intakeMass(c, md);
      c.Pcc += GAM * RGAS * 330 * md * DT / Vcc;
    }
    // reed valve: intake -> crankcase, one way only
    c.runner.arrive(1);
    let Up = 0;
    const Pp = PATM + 2 * c.runner.outB;
    if (Pp > c.Pcc) {
      const md = valveFlow(c.Pcc, 330, Vcc, Pp, 305, c.runner.Z, this.Ain * 1.1);
      Up = Upipe[0];
      c.Pcc -= GAM * RGAS * 305 * md * DT / Vcc;
    }
    this.finishRunner(c, Up);
  }

  // ---- intake manifold, throttle and air inlet -------------------------------------
  stepIntake() {
    const { duct, Vpl } = this;
    duct.arrive(1);
    // The duct's engine end is at the throttle, its far end is the open inlet.
    const open = this.spec.diesel ? 1 : Math.min(1, 0.0004 + this.idleAir + Math.pow(this.thr, 1.7));
    const before = PATM + this.boost + 2 * duct.outB;
    const md = valveFlow(this.pPlenum, 320, Vpl, before, 310, duct.Z, this.Athr * open);
    const Ud = Upipe[0];
    const Pup = md >= 0 ? this.pPlenum : before;
    this.pPlenum += 1.4 * DT / Vpl * (this.runnerFlow * this.pPlenum - md / Math.max(1e-3, Pup) * RGAS * 312 * Pup);
    if (this.omega < 5) this.pPlenum += (PATM - this.pPlenum) * DT * 3;
    this.pPlenum = clampd(this.pPlenum, 0.12 * PATM, 6 * PATM);
    this.throttleFlow += 0.02 * (-md - this.throttleFlow);

    const hiss = this.inNoise.lp(this.rng.bi()) * Math.abs(Ud) * duct.Z * 0.05;
    const back = -this.ductTip.lp(duct.outF) * 0.96;
    this.inlet = duct.outF + back + hiss;
    duct.send(duct.outB + duct.Z * Ud, back);
  }

  // ---- exhaust system ----------------------------------------------------------------
  stepExhaust() {
    const { banks, spec, rng } = this, nb = banks.length;
    let exL = 0, exR = 0;
    this.exFlow -= this.exFlow * DT * 6;
    for (let i = 0; i < nb; ++i) {                                     // headers meet at the collector
      const b = banks[i], { heads } = b, p0 = b.pipes[0];
      let num = p0.Y * p0.outB, den = p0.Y;
      for (let h = 0; h < heads.length; ++h) { const p = heads[h].pipe; num += p.Y * p.outF; den += p.Y; }
      b.pj = (2 * num + this.afterfire(b)) / den;
      for (let h = 0; h < heads.length; ++h) {
        const H = heads[h], p = H.pipe;
        p.send(p.outB + p.Z * H.U, b.pj - p.outF);
        H.Ulast = H.U;
      }
      b.fIn = b.pj - p0.outB;
    }

    const np = banks[0].pipes.length;
    for (let k = 0; k + 1 < np; ++k) {
      let avg = 0;
      for (let i = 0; i < nb; ++i) {
        const b = banks[i], p = b.pipes[k], q = b.pipes[k + 1];
        b.pj = 2 * (p.Y * p.outF + q.Y * q.outB) / (p.Y + q.Y);
        avg += b.pj;
      }
      avg /= nb;
      const mix = k === spec.crossAfter ? spec.crossMix : 0;
      for (let i = 0; i < nb; ++i) {
        const b = banks[i], p = b.pipes[k], q = b.pipes[k + 1];
        const pj = b.pj + mix * (avg - b.pj);
        p.send(b.fIn, pj - p.outF);
        b.fIn = pj - q.outB;
      }
    }
    for (let i = 0; i < nb; ++i) {                                     // the tailpipe tip
      const b = banks[i], p = b.pipes[np - 1];
      const back = -b.tip.lp(p.outF) * 0.88;
      let rad = p.outF + back;
      const flow = Math.abs(p.outF - back);
      let nz = b.n1.lp(rng.bi()); nz -= b.n2.lp(nz);
      rad += nz * flow * 0.022 * spec.exNoise;
      p.send(b.fIn, back);
      rad = b.air.lp(rad);
      exL += rad * b.panL; exR += rad * b.panR;
    }
    this.exL = exL; this.exR = exR;
  }

  // Unburnt mixture lighting up in the hot exhaust: the pops and bangs.
  afterfire(b) {
    const { rng } = this;
    b.fuel -= b.fuel * DT * 1.6;
    if (b.popEnv < 0.02) {
      const unit = this.Vd * 1.2;
      const f = b.fuel / unit;
      if (f > 0.15 && this.heat > 0.12 && rng.uni() < DT * Math.min(f, 6) * 7 * (0.15 + this.spec.crackle)) {
        b.popAmp = Math.min(f, 4) * (0.25 + rng.uni()) * unit * 55000;
        b.popEnv = b.popTail = 1; b.popRise = 0; b.popTau = 0.0010 + 0.0022 * rng.uni();
        b.fuel *= 0.35;
      }
    }
    if (b.popTail <= 1e-4) return 0;
    b.popEnv  -= b.popEnv * DT / b.popTau;
    b.popTail -= b.popTail * DT / (b.popTau * 4);
    b.popRise += (1 - b.popRise) * DT / 0.00012;
    // The burning pocket swells, then shrinks again as it cools: a crack, not a thud.
    // Limited so it never exceeds a strong blowdown pulse.
    const swell = (b.popEnv - 0.25 * b.popTail) * b.popRise;
    return clampd(b.popAmp * 1.25 * swell, -0.25, 0.60) * (1 + 0.5 * rng.bi());
  }

  // ---- a loose flap ---------------------------------------------------------------------
  // Gas pressure pushes the flap open, the pressure drops, the flap slaps shut, and again.
  // Nothing times it: the pitch comes from its tension, which is never steady.
  flapSound() {
    const { rng, thr } = this;
    const n = clampd(this.rpm() / this.spec.redline, 0, 1);
    this.tank += DT * (thr > 0.05 ? (0.25 - this.tank) / 3 : (1 - this.tank) / 1.2);                      // a long one runs out of pressure
    if (this.leak > 0) this.leak -= DT; else if (thr < 0.05 && rng.uni() < DT * 0.35) this.leak = 0.05 + 0.15 * rng.uni();
    const to = Math.sqrt(thr) * (1.3 + 1.7 * this.tank) * (this.spark ? 1 : 0.3) + (this.leak > 0 ? 1.25 : 0);
    this.push += (to - this.push) * DT / (to > this.push ? 0.02 : 0.25);

    const tune = (50 + 45 * n) * (0.45 + 0.35 * Math.min(this.push, 3)) * Math.exp(30 * this.sway.lp(rng.bi()));   // Hz
    const w = 2 * PI * tune, open = 0.1 * Math.tanh(25 * Math.max(0, this.flapX)), flow = open * Math.sqrt(this.gut);
    this.gut = Math.max(0, this.gut + DT * (90 * (this.push - this.gut) - 3500 * flow));
    const shut = this.flapX < 0;
    this.flapV += DT * (w * w * (this.gut - this.grip - this.flapX * (shut ? 4 : 1)) - w * (shut ? 1.6 : 0.25) * this.flapV);
    this.flapX += DT * this.flapV;
    if (!shut && this.flapX < 0) this.grip = 1 + 0.22 * rng.uni() * (rng.uni() < 0.12 * (1.6 - this.tank) ? 2 : 1);  // sticks a little differently each time

    const jet = flow * (1 + 0.10 * this.wet.lp(rng.bi()));                                                  // the air is turbulent
    const y = this.soft.lp((jet - this.flowWas) * SR / 2000); this.flowWas = jet;
    return y + 0.7 * this.cheeks.run(y);
  }

  // ---- crankshaft, clutch, gearbox, car -----------------------------------------------
  stepCrank(gasTorque) {
    const { spec, omega } = this;
    const n = omega * 60 / (2 * PI) / spec.redline;
    const vol = spec.litres * 1e-3 * (this.rotary ? 2 : 1);
    const fmep = (0.55 + 0.45 * n + 0.75 * n * n) * 1e5 * spec.friction;
    const strokes = this.twoStroke ? 2 * PI : 4 * PI;
    let T = gasTorque;
    let drag = fmep * vol / strokes;
    if (this.roots) drag += 0.10 * this.boost * vol / strokes * 4;
    T -= omega > 0.5 ? drag : drag * omega * 2;

    if (this.starter > 0) {
      const cranking = 27;                                             // rad/s, about 260 rpm
      T += Math.max(0, cranking * 1.25 - omega) * this.peakTorque * 0.09;
    }
    this.torqueLP += (T - this.torqueLP) * DT * 14;
    this.showT += (T - this.showT) * DT * 5;

    let load = 0;
    if (spec.propeller) {
      const wr = spec.redline * 0.97 * 2 * PI / 60;
      load = this.peakTorque * 0.92 * (omega / wr) * (omega / wr);
    } else {
      load = this.clutchTorque();
      this.stepCar(load * this.ratios[this.gear] * 0.94);
    }
    if (!this.holdRpm) this.omega = Math.max(0, omega + (T - load) / spec.inertia * DT);
  }

  // The clutch is a friction plate in series with a springy driveline. It locks once both
  // sides turn together, and slips when asked for more torque than it is clamped for.
  clutchTorque() {
    const { spec, gear, omega, pedal } = this;
    if (gear === 0) { this.twist = this.shaftT = 0; this.locked = false; return 0; }
    const idleW = spec.idle * 2 * PI / 60, redW = spec.redline * 2 * PI / 60;
    const wg = this.wheel * this.ratios[gear], d = omega - wg;
    let engage = this.bite * (1 - smooth01(this.clutchPedal * 1.15));
    if (this.locked && !this.shifting && (wg < idleW * 0.90 || (pedal < 0.03 && wg < idleW * 1.12))) this.locked = false;
    if (!this.locked) {                                                // pulling away: hold the revs up and let it slip
      const lift = Math.pow(pedal, 1.3);
      const bitePoint = idleW * 1.42 * (1 - lift) + (idleW + 0.34 * (redW - idleW)) * lift;
      engage *= this.launchHold ? 0 : smooth01((omega - 0.82 * bitePoint) / (0.55 * bitePoint));
      if (Math.abs(d) < 0.012 * redW && wg > idleW * 1.15 && this.bite > 0.9 && this.clutchPedal < 0.1) this.locked = true;
    }
    const cap = this.peakTorque * 2.3 * engage * Math.sqrt(engage);
    if (cap < 1e-6) { this.twist = this.shaftT = 0; return 0; }
    const wn = 2 * PI * (3.6 + 0.9 * gear), K = spec.inertia * wn * wn, C = 2 * 0.24 * spec.inertia * wn;
    this.twist += d * DT;
    let Ts = K * this.twist + C * d;
    if (Math.abs(Ts) > cap) { Ts = Ts > 0 ? cap : -cap; this.twist = (Ts - C * d) / K; }
    this.shaftT = Ts;
    return Ts;
  }

  // Driven wheels and car are separate, joined by tyre grip, so the wheels can spin or lock.
  stepCar(drive) {
    const { spec, wheel, vel, brake } = this, m = spec.mass, mw = m * 0.05;
    this.slip = (wheel - vel) / Math.max(1.5, Math.max(wheel, vel));
    this.tyreF = m * 9.81 * spec.grip * Math.sin(1.5 * Math.atan(8.5 * this.slip));
    const stop = brake * Math.min(9, spec.grip * 10.5) * m;
    const top = spec.vmax / 3.6, dragK = this.peakTorque * 0.85 * this.gTop / (top * top);
    const wheelNow = wheel + DT / mw * (drive - this.tyreF - 0.35 * stop * clampd(wheel * 8, 0, 1));
    const velNow   = vel + DT / m * (this.tyreF - 0.65 * stop * clampd(vel * 8, 0, 1) - 0.12 * m * clampd(vel * 4, 0, 1) - dragK * vel * vel);
    this.wheel = wheelNow < 0 ? 0 : wheelNow;
    this.vel = velNow < 0 ? 0 : velNow;
    this.accel += ((this.vel - vel) / DT - this.accel) * DT * 12;      // smoothed for the g-meter
  }

  // ---- valve train, block, starter, gears -----------------------------------------------
  valveTicks(c, a) {
    const { spec } = this, prev = c.lastPh < 0 ? c.lastPh + 720 : c.lastPh;
    const shutsIn = prev < spec.ivc && a >= spec.ivc, shutsEx = prev < spec.evc && a >= spec.evc && prev > 90;
    if (!shutsIn && !shutsEx) return;
    const n = 0.25 + this.rpm() / spec.redline;
    if (shutsIn) this.tick += n * n * (0.7 + 0.5 * this.rng.uni());
    if (shutsEx) this.tick += n * n * (0.5 + 0.5 * this.rng.uni());
  }
  stepMechanical(knock) {
    const { spec, rng } = this;
    const k = this.knockHp.hp(knock) * 2.2e-4;
    this.clunk -= this.clunk * DT * 420;
    const ex = k + this.tickLp.lp(this.tick * (0.6 + rng.bi())) * 2 + this.clunk * (0.7 + 0.6 * rng.bi());
    this.tick -= this.tick * DT * 2600;
    const y = this.res0.run(ex) * 1.2 + this.res1.run(ex) + this.res2.run(ex) * 0.8;
    let mech = this.mechLp.lp(y) * this.gMech * spec.mechLevel;
    if (!this.muteExtras) {
      if (this.starter > 0 && !spec.flap) {                            // starter motor pinion whine
        this.phStart += this.omega * 11.5 * DT; if (this.phStart > 2 * PI) this.phStart -= 2 * PI;
        const p = this.phStart;
        const s = Math.sin(p) + 0.6 * Math.sin(p * 2 + 0.4) + 0.35 * Math.sin(p * 5) + 0.25 * rng.bi();
        mech += s * 0.05 * clampd(this.omega / 20, 0, 1);
      }
      if (spec.gearWhine > 0 && this.gear > 0 && !spec.propeller) {    // straight-cut gears
        this.phGear += this.wheel * this.gTop * (1.6 + 0.12 * this.gear) * 7 * DT;
        if (this.phGear > 2 * PI) this.phGear -= 2 * PI * Math.floor(this.phGear / (2 * PI));
        const l = 0.3 + clampd(Math.abs(this.shaftT) / this.peakTorque, 0, 1);
        mech += (Math.sin(this.phGear) + 0.4 * Math.sin(2 * this.phGear)) * spec.gearWhine * l * 0.05 * clampd(this.vel / 25, 0, 1);
      }
    }
    this.mech = mech;
  }
  roadSound() {
    if (this.muteExtras || this.spec.propeller) return 0;
    const n = this.rng.bi(), sp = this.vel / 40;
    let y = this.roadLp.lp(n) * 3 * Math.min(1.5, sp) + this.windHp.hp(this.windLp.lp(n)) * 0.95 * sp * sp;
    // Tyres past their grip: scrub plus a wavering squeal.
    const over = clampd((Math.abs(this.slip) - 0.16) * 4, 0, 1) * clampd(Math.abs(this.wheel - this.vel) / 2, 0, 1);
    this.sqEnv += (over - this.sqEnv) * DT * (over > this.sqEnv ? 25 : 12);
    if (this.sqEnv > 0.002) y += this.sqEnv * ((this.sq1.run(n) * 17 + this.sq2.run(n) * 9) * this.spec.squeal + this.scrubLp.lp(n) * 1.3);
    return y;
  }

  // ---- turbo, blow-off valve, supercharger, propeller ----------------------------------------
  blowerSound() {
    if (this.muteExtras || !(this.turbocharged || this.roots)) return 0;
    const { spec, rng } = this;
    this.wob += 0.0006 * (rng.bi() - this.wob);
    let y = 0;
    if (this.turbocharged) {
      const { turbo } = this;
      const rps = (250 + 2150 * turbo) / Math.sqrt(spec.spool);        // turbo shaft speed
      this.phTurbo += rps * (1 + 0.05 * this.wob) * DT; this.phTurbo -= Math.floor(this.phTurbo);
      const lvl = Math.pow(turbo, 1.6) * (0.35 + 0.65 * this.thr);
      y += (Math.sin(2 * PI * this.phTurbo) * 0.55 + 0.30 * Math.sin(4 * PI * this.phTurbo)) * lvl * 0.075 * spec.whistle;
      y += this.whLp.lp(rng.bi()) * lvl * turbo * 0.045 * spec.whistle;                  // compressor rush
      if (this.bovT > 0) {
        this.bovT -= DT;
        let nz = this.bovLp.lp(rng.bi()); nz = this.bovHp.hp(nz);
        if (spec.bov === 'blowOff') {
          const t = 0.55 - this.bovT;
          y += nz * this.bovAmp * Math.exp(-t * 8.5) * (1 - Math.exp(-t * 220)) * 0.95;
        } else {                                                       // compressor surge: "stu-tu-tu"
          const t = 0.95 - this.bovT;
          this.bovPhase += (27 - 15 * t) * DT; this.bovPhase -= Math.floor(this.bovPhase);
          const chop = Math.exp(-this.bovPhase * 5.5) * (1 - Math.exp(-this.bovPhase * 60));
          y += nz * this.bovAmp * chop * Math.exp(-t * 2.6) * 1.5;
          y += Math.sin(2 * PI * this.phTurbo * 0.5) * chop * this.bovAmp * Math.exp(-t * 3) * 0.10;
        }
      }
    } else {
      // Meshing rotors: pitch locked to the crank, loudness follows boost.
      this.phBlower += this.omega / (2 * PI) * 2.15 * 6 * (1 + 0.004 * this.wob) * DT; this.phBlower -= Math.floor(this.phBlower);
      const p = 2 * PI * this.phBlower;
      const lvl = (0.10 + 0.9 * this.boost / (spec.boostBar * 1e5)) * clampd(this.rpm() / spec.redline * 1.5, 0, 1);
      y += (Math.sin(p) + 0.55 * Math.sin(2 * p + 0.7) + 0.32 * Math.sin(3 * p + 1.9) + 0.15 * Math.sin(4 * p)) * lvl * 0.13 * spec.whistle;
    }
    return y;
  }
  propSound() {
    if (this.muteExtras) return 0;
    const { spec, rng } = this, n = this.rpm() / spec.redline;
    this.phProp += this.omega / (2 * PI) * spec.propGear * spec.propBlades * DT;
    if (this.phProp >= 1) { this.phProp -= Math.floor(this.phProp); this.wob = 0.18 * rng.bi(); }
    const w = 0.11 - 0.05 * clampd(n, 0, 1);                           // sharper near sonic tips
    const x = (this.phProp - 0.5) / w, hump = Math.exp(-0.5 * x * x), bump = -x * hump;
    const swish = this.propHp.hp(this.propLp.lp(rng.bi())) * (0.35 + 1.4 * hump);
    return (bump * (1 + this.wob) + swish * 1.6) * Math.pow(clampd(n, 0, 1.1), 2.1) * spec.propLevel * 1.3;
  }
}

// Run on a virtual dyno for a moment and set each microphone to the same level,
// so exLevel / inLevel / mechLevel mean the same thing for every engine.
// It pauses now and then so that a page can do this without freezing.
function* dyno(spec) {
  const t = new Engine({ ...spec, exLevel: 1, inLevel: 1, mechLevel: 1 }, null);
  t.muteExtras = true;
  t.ignition = true; t.holdRpm = true; t.gasTarget = t.pedal = 1; t.heat = 1; t.turbo = 1;
  t.omega = t.spec.redline * 0.7 * 2 * PI / 60;
  let e = 0, i = 0, m = 0, k = 0;
  const hL = new OnePole(), hR = new OnePole(), hI = new OnePole(); hL.set(35); hR.set(35); hI.set(35);
  const warm = Math.trunc(SR * 0.45), total = Math.trunc(SR * 0.85);
  for (let s = 0; s < total; ++s) {
    t.step();
    const a = hL.hp(t.exL), b = hR.hp(t.exR), c = hI.hp(t.inlet), d = t.mech;
    if (s > warm) { e += a * a + b * b; i += c * c; m += d * d; ++k; }
    if (s % 1024 === 1023) yield;
  }
  return { exhaust: 1 / Math.sqrt(e / k + 1e-12), intake: 1 / Math.sqrt(i / k + 1e-12), mechanical: 1 / Math.sqrt(m / k + 1e-12) };
}

/** How much to turn each microphone up for this engine. */
function measureLevels(spec) {
  const run = dyno(spec);
  let r; do r = run.next(); while (!r.done);
  return r.value;
}

// =============================================================================
//  5. THE ENGINES       (add your own at the end of the list)
// =============================================================================

// Evenly or unevenly spaced firing: angles in crank degrees, one bank index per cylinder.
const layout = (deg, bank, headerLen) => deg.map((fireDeg, i) =>
  ({ fireDeg, bank: bank[i % bank.length], headerLen: headerLen[i % headerLen.length], header: -1 }));
const even = (n, cycle = 720) => Array.from({ length: n }, (_, i) => i * cycle / n);

const engines = [
  {
    name: 'Muscle V8', blurb: '6.2 L cross-plane, X-pipe, street mufflers',
    // Firing order 1-8-4-3-6-5-7-2: each bank fires unevenly, and that is the burble.
    cyl: layout(even(8), [0, 1, 1, 0, 1, 0, 0, 1], [0.62, 0.78, 0.55, 0.85, 0.70, 0.60, 0.90, 0.66]),
    litres: 6.2, boreStroke: 1.12, idle: 680, redline: 6600, inertia: 0.38,
    evo: 118, evc: 384, ivo: 338, ivc: 598, burnVar: 0.05,
    headerDia: 0.046,
    exhaust: [[1.3, 0.070, 8000, 0.97], [0.9, 0.068, 7000, 0.97], [0.50, 0.150, 2600, 0.93], [0.75, 0.066, 7000, 0.97]],
    crossAfter: 0, crossMix: 0.45, crackle: 0.35, steep: 0.9,
    mass: 1700, vmax: 285, gears: 6, inLevel: 0.30,
    grip: 0.80,
  },
  {
    name: 'Supercharged V8', blurb: '6.6 L drag car, open headers, Roots blower',
    cyl: layout(even(8), [0, 1, 1, 0, 1, 0, 0, 1], [0.75, 0.80, 0.70, 0.85, 0.78, 0.72, 0.88, 0.76]),
    litres: 6.6, boreStroke: 1.15, compression: 8.8, idle: 950, redline: 7200, inertia: 0.42,
    evo: 108, evc: 392, ivo: 328, ivc: 604, burnVar: 0.09,
    headerDia: 0.052,
    exhaust: [[0.45, 0.089, 12000, 0.99], [0.35, 0.089, 12000, 0.99]],
    steep: 1.25, exNoise: 1.3, crackle: 0.55,
    blown: 'roots', boostBar: 0.8, inLevel: 0.5, whistle: 1.3,
    mass: 1450, vmax: 300, gears: 4, spread: 2.9, shiftTime: 0.16,
    grip: 1.30,                                // drag slicks
  },
  {
    name: 'Flat-plane V8', blurb: '4.5 L exotic, 9000 rpm scream',
    cyl: layout(even(8), [0, 1], [0.620, 0.624, 0.628, 0.618, 0.622, 0.630, 0.625, 0.619]),
    litres: 4.5, boreStroke: 1.16, compression: 12.3, idle: 950, redline: 9000, inertia: 0.17,
    breath: 1.2, evo: 122, evc: 380, ivo: 340, ivc: 600,
    headerDia: 0.044,
    exhaust: [[0.85, 0.064, 11000, 0.98], [0.30, 0.115, 5500, 0.95], [0.45, 0.058, 11000, 0.98]],
    crossAfter: 0, crossMix: 0.25, steep: 1.15, crackle: 0.45,
    runnerLen: 0.24, inLevel: 0.42, mass: 1450, vmax: 325, gears: 7, shiftTime: 0.08,
    grip: 0.95, pedalTime: 0.16,
  },
  {
    name: 'Exotic V10', blurb: '5.2 L, even-firing, two five-cylinder banks',
    cyl: layout(even(10), [0, 1], [0.600, 0.606, 0.612, 0.597, 0.609, 0.603, 0.598, 0.614, 0.607, 0.601]),
    litres: 5.2, boreStroke: 0.91, compression: 12.5, idle: 900, redline: 8700, inertia: 0.19,
    breath: 1.2, evo: 122, evc: 380, ivo: 342, ivc: 600,
    headerDia: 0.042,
    exhaust: [[1.0, 0.066, 10000, 0.98], [0.35, 0.125, 4500, 0.94], [0.5, 0.060, 10000, 0.98]],
    crossAfter: 0, crossMix: 0.35, steep: 1.1, crackle: 0.6,
    inLevel: 0.42, mass: 1500, vmax: 325, gears: 7, shiftTime: 0.08,
    grip: 1.15, pedalTime: 0.16,               // all-wheel drive
  },
  {
    name: 'Grand Tourer V12', blurb: '6.5 L, silky, six cylinders per side',
    cyl: layout(even(12), [0, 1], [0.575, 0.580, 0.586, 0.572, 0.588, 0.581, 0.577, 0.585, 0.583, 0.574, 0.590, 0.579]),
    litres: 6.5, boreStroke: 1.2, compression: 12, idle: 850, redline: 8500, inertia: 0.24,
    breath: 1.15, evo: 124, evc: 378, ivo: 344, ivc: 596,
    headerDia: 0.042,
    exhaust: [[1.1, 0.066, 10000, 0.98], [0.40, 0.130, 4500, 0.94], [0.55, 0.060, 10000, 0.98]],
    crossAfter: 0, crossMix: 0.2, steep: 1.1, crackle: 0.4,
    inLevel: 0.45, mass: 1600, vmax: 340, gears: 7, shiftTime: 0.10,
    grip: 0.95, pedalTime: 0.17,
  },
  {
    name: 'Grand Prix V10', blurb: '3.0 L race engine, 18,500 rpm',
    cyl: layout(even(10), [0, 1], [0.420, 0.421, 0.422, 0.419, 0.420, 0.422, 0.421, 0.419, 0.422, 0.420]),
    litres: 3.0, boreStroke: 2.3, compression: 13, rodRatio: 2.6, idle: 4200, redline: 18500, inertia: 0.036,
    breath: 1.35, evo: 112, evc: 396, ivo: 324, ivc: 612, burnVar: 0.05, burnDur: 60, friction: 1.7,
    headerDia: 0.050,
    exhaust: [[0.22, 0.074, 18000, 0.99], [0.18, 0.078, 18000, 0.99]],
    steep: 1.4, exNoise: 0.8, crackle: 0.5, runnerLen: 0.13, plenum: 9, ductLen: 0.25,
    inLevel: 0.40, mechLevel: 0.14, gearWhine: 0.9, mass: 620, vmax: 350, gears: 7, spread: 3.1, shiftTime: 0.045,
    block: [1400, 2900, 5200],
    grip: 1.60, pedalTime: 0.12,
  },
  {
    name: 'Air-cooled Flat-six', blurb: '3.6 L sports car, raspy, fan and valve clatter',
    cyl: layout(even(6), [0, 1], [0.40, 0.44, 0.52, 0.42, 0.47, 0.50]),
    litres: 3.6, boreStroke: 1.31, compression: 11.3, idle: 850, redline: 7600, inertia: 0.15,
    evo: 122, evc: 380, ivo: 342, ivc: 596, burnVar: 0.045,
    headerDia: 0.044,
    exhaust: [[0.55, 0.060, 9000, 0.97], [0.32, 0.130, 3600, 0.93], [0.35, 0.062, 9000, 0.97]],
    crossAfter: 1, crossMix: 0.6, steep: 1.1, crackle: 0.4,
    inLevel: 0.45, mechLevel: 0.30, mass: 1370, vmax: 300, gears: 6, shiftTime: 0.18,
    block: [1100, 2400, 4300],
    grip: 1.00,                                // engine over the driven wheels
  },
  {
    name: 'Turbo Straight-six', blurb: '3.0 L big single turbo, blow-off valve',
    cyl: layout(even(6), [0], [0.45, 0.42, 0.50, 0.44, 0.52, 0.47]),
    litres: 3.0, boreStroke: 1.0, compression: 8.8, idle: 820, redline: 7800, inertia: 0.2,
    headerDia: 0.044,
    exhaust: [[0.18, 0.055, 3500, 0.82], [1.8, 0.089, 7000, 0.97], [0.45, 0.170, 3000, 0.94], [0.55, 0.089, 8000, 0.97]],
    steep: 1.0, crackle: 0.7, exNoise: 1.2,
    blown: 'turbo', boostBar: 1.4, spool: 1.35, bov: 'blowOff', whistle: 1.2,
    inLevel: 0.40, mass: 1550, vmax: 300, gears: 6,
    grip: 0.85,
  },
  {
    name: 'Rally Five-cylinder', blurb: '2.2 L turbo, offbeat warble, flutter, bangs',
    cyl: layout(even(5), [0], [0.40, 0.52, 0.46, 0.58, 0.43]),
    litres: 2.2, boreStroke: 0.94, compression: 8.0, idle: 1050, redline: 8000, inertia: 0.11,
    evo: 116, evc: 386, ivo: 334, ivc: 600, burnVar: 0.07,
    headerDia: 0.044,
    exhaust: [[0.16, 0.055, 5000, 0.86], [1.7, 0.080, 10000, 0.98], [0.5, 0.076, 10000, 0.98]],
    steep: 1.25, crackle: 1.0, exNoise: 1.2,
    blown: 'turbo', boostBar: 1.5, spool: 1.2, bov: 'flutter', whistle: 1.2,
    inLevel: 0.45, gearWhine: 0.7, mass: 1150, vmax: 220, gears: 6, spread: 3.6, shiftTime: 0.12,
    grip: 0.95, squeal: 0.2, pedalTime: 0.14,
  },
  {
    name: 'Hot Hatch Four', blurb: '2.0 L naturally aspirated, 8400 rpm',
    cyl: layout(even(4), [0], [0.60, 0.64, 0.62, 0.66]),
    litres: 2.0, boreStroke: 1.0, compression: 11.5, idle: 850, redline: 8400, inertia: 0.105,
    breath: 1.15, evo: 124, evc: 378, ivo: 344, ivc: 598,
    headerDia: 0.042,
    exhaust: [[1.9, 0.060, 8000, 0.97], [0.45, 0.150, 3000, 0.93], [0.40, 0.056, 8000, 0.97]],
    steep: 1.0, crackle: 0.3, inLevel: 0.60, mass: 1250, vmax: 235, gears: 6,
    grip: 0.65,                                // front-wheel drive
  },
  {
    name: 'Boxer Four Turbo', blurb: '2.5 L, unequal headers, that off-beat rumble',
    // One side's pulses travel almost a metre further before they reach the collector.
    cyl: layout(even(4), [0], [0.50, 0.58, 1.35, 1.48]),
    litres: 2.5, boreStroke: 1.26, compression: 8.4, idle: 780, redline: 6900, inertia: 0.165,
    burnVar: 0.06, headerDia: 0.044,
    exhaust: [[0.22, 0.055, 3500, 0.88], [1.9, 0.076, 6500, 0.97], [0.45, 0.165, 2600, 0.94], [0.45, 0.076, 7000, 0.97]],
    steep: 0.9, crackle: 0.6,
    blown: 'turbo', boostBar: 1.0, spool: 0.9, bov: 'blowOff',
    inLevel: 0.32, mass: 1450, vmax: 250, gears: 6,
    grip: 1.05,                                // all-wheel drive
  },
  {
    name: 'Twin-rotor Rotary', blurb: '1.3 L peripheral port, brapping idle',
    kind: 'rotary',
    // Two rotors, three faces each. All faces of a rotor share one exhaust port.
    cyl: [0, 1].flatMap((r) => [0, 1, 2].map((f) => ({ fireDeg: r * 180 + f * 360, bank: 0, headerLen: r ? 0.62 : 0.56, header: r }))),
    litres: 1.3, compression: 9.4, idle: 1150, redline: 9200, inertia: 0.082, breath: 1.1,
    evo: 112, evc: 380, ivo: 338, ivc: 592, burnVar: 0.08, burnDur: 66,
    headerDia: 0.050,
    exhaust: [[1.7, 0.070, 11000, 0.98], [0.35, 0.120, 6000, 0.95], [0.35, 0.070, 11000, 0.98]],
    steep: 1.4, crackle: 0.8, exNoise: 1.2, inLevel: 0.45, mechLevel: 0.08,
    mass: 1200, vmax: 260, gears: 5, spread: 3.6,
    grip: 0.85, pedalTime: 0.16,
  },
  {
    name: 'Cruiser V-twin', blurb: '1.8 L, 45 degree, uneven potato-potato beat',
    // A shared crankpin gives firing gaps of 315 and 405 degrees.
    cyl: layout([0, 315], [0, 0], [0.45, 0.62]),
    litres: 1.8, boreStroke: 0.9, compression: 9.6, idle: 780, redline: 5600, inertia: 0.18,
    evo: 116, evc: 388, ivo: 332, ivc: 604, burnVar: 0.09,
    headerDia: 0.046,
    exhaust: [[0.50, 0.050, 12000, 0.98], [0.45, 0.070, 9000, 0.96], [0.08, 0.054, 12000, 0.99]],
    steep: 1.4, exNoise: 1.5, crackle: 0.35, inLevel: 0.35, mechLevel: 0.22,
    runnerLen: 0.16, plenum: 0.7, mass: 400, vmax: 185, gears: 6, spread: 3.3,
    block: [700, 1500, 3100],
    grip: 0.85, squeal: 0.7,
  },
  {
    name: 'Superbike Four', blurb: '1.0 L, 14,000 rpm, race can',
    cyl: layout(even(4), [0], [0.480, 0.484, 0.478, 0.486]),
    litres: 1.0, boreStroke: 1.55, compression: 13, rodRatio: 2.0, idle: 1300, redline: 14000, inertia: 0.023,
    breath: 1.3, evo: 118, evc: 386, ivo: 334, ivc: 606, friction: 1.4,
    headerDia: 0.036,
    exhaust: [[0.70, 0.052, 13000, 0.98], [0.30, 0.085, 6500, 0.95], [0.08, 0.052, 13000, 0.99]],
    steep: 1.25, crackle: 0.6, runnerLen: 0.15, plenum: 2.2, ductLen: 0.3,
    inLevel: 0.55, mass: 270, vmax: 299, gears: 6, spread: 2.6, shiftTime: 0.055,
    block: [1300, 2700, 4800],
    grip: 1.00, squeal: 0.7, pedalTime: 0.13,
  },
  {
    name: 'Two-stroke Dirt Bike', blurb: '200 cc single with an expansion chamber',
    kind: 'twoStroke',
    cyl: layout([0], [0], [0.18]),
    litres: 0.20, friction: 1.5, boreStroke: 0.92, compression: 8.5, idle: 1700, redline: 9200, inertia: 0.011,
    breath: 1.6, evo: 86, ivo: 116, burnVar: 0.10, burnDur: 46,
    headerDia: 0.040,
    // header, diffuser, belly, baffle cone, stinger, silencer
    exhaust: [[0.20, 0.052, 12000, 0.99], [0.16, 0.078, 12000, 0.99], [0.22, 0.110, 12000, 0.99],
              [0.10, 0.060, 12000, 0.99], [0.22, 0.026, 12000, 0.98], [0.24, 0.036, 6500, 0.95]],
    steep: 1.2, crackle: 0.25, runnerLen: 0.12, plenum: 0.6, ductLen: 0.25,
    inLevel: 0.40, mechLevel: 0.20, mass: 180, vmax: 125, gears: 5, spread: 2.7, shiftTime: 0.09,
    block: [1300, 2800, 5000],
    grip: 0.60, squeal: 0, pedalTime: 0.12,
  },
  {
    name: 'Semi-truck Diesel', blurb: '13 L turbo six, clatter and whistle',
    diesel: true,
    cyl: layout(even(6), [0], [0.40, 0.45, 0.50, 0.42, 0.48, 0.52]),
    litres: 13, boreStroke: 0.81, compression: 16.5, idle: 600, redline: 2150, inertia: 3.4,
    evo: 126, evc: 372, ivo: 348, ivc: 580, burnVar: 0.05, friction: 1.3,
    headerDia: 0.055,
    exhaust: [[0.25, 0.080, 2600, 0.85], [2.2, 0.127, 5000, 0.97], [0.9, 0.260, 2200, 0.93], [1.6, 0.127, 5000, 0.97]],
    steep: 0.8, blown: 'turbo', boostBar: 1.9, spool: 1.9, whistle: 1.8, plenum: 12,
    inLevel: 0.30, mechLevel: 0.62, mass: 17000, vmax: 105, gears: 9, spread: 7.5, shiftTime: 0.45,
    block: [620, 1450, 2700],
    grip: 0.35, pedalTime: 0.30,
  },
  {
    name: 'Radial Aircraft', blurb: '30 L nine-cylinder and a big propeller',
    // Fires every second cylinder around the circle: 1-3-5-7-9-2-4-6-8.
    cyl: layout(even(9), [0], [0.35, 0.48, 0.62, 0.75, 0.90, 0.42, 0.55, 0.70, 0.82]),
    litres: 30, boreStroke: 0.89, compression: 6.7, idle: 520, redline: 2400, inertia: 11,
    evo: 112, evc: 390, ivo: 338, ivc: 600, burnVar: 0.13,
    headerDia: 0.072,
    exhaust: [[0.60, 0.120, 9000, 0.98], [0.40, 0.120, 9000, 0.98]],
    steep: 1.1, crackle: 0.3, exNoise: 0.7, airHz: 3200, plenum: 14, runnerLen: 0.6,
    inLevel: 0.2, mechLevel: 0.22, propeller: true, propGear: 0.5625, propBlades: 3, propLevel: 0.75,
    block: [520, 1200, 2400],
    pedalTime: 0.9,                            // a big lever, moved with care
  },
  {
    name: 'Fighter-plane V12', blurb: '27 L supercharged, twelve open stub exhausts',
    // Every cylinder exhales through its own short stack: twelve separate "banks".
    cyl: layout(even(12), [0, 11, 4, 7, 2, 9, 5, 6, 1, 10, 3, 8], [0.16]),
    litres: 27, boreStroke: 0.9, compression: 6.0, idle: 600, redline: 3000, inertia: 8,
    evo: 114, evc: 384, ivo: 340, ivc: 598, burnVar: 0.10,
    headerDia: 0.062,
    exhaust: [[0.16, 0.066, 14000, 0.99]],
    steep: 1.3, crackle: 0.35, exNoise: 0.35, airHz: 1600, plenum: 14, runnerLen: 0.4,
    blown: 'roots', boostBar: 0.6, whistle: 0.35,
    inLevel: 0.25, mechLevel: 0.20, propeller: true, propGear: 0.477, propBlades: 4, propLevel: 0.5,
    block: [600, 1300, 2600],
    pedalTime: 0.8,
  },
  {
    name: 'Fart Engine', blurb: '100 cc natural gas single, one loose valve, no muffler',
    kind: 'twoStroke',
    cyl: layout([0], [0], [0.05]),
    litres: 0.10, compression: 7, idle: 1500, redline: 8000, inertia: 0.006, friction: 1.5,
    breath: 1.6, evo: 86, ivo: 116, burnVar: 0.25, burnDur: 60, flap: true,
    headerDia: 0.040,
    exhaust: [[0.10, 0.034, 2600, 0.90], [0.05, 0.045, 2600, 0.90]],
    crackle: 0.4,
    runnerLen: 0.12, plenum: 0.6, ductLen: 0.25, inLevel: 0, mechLevel: 0,
    mass: 80, vmax: 40, gears: 3, spread: 3.4, shiftTime: 0.15, grip: 0.70, squeal: 0, pedalTime: 0.10,
  },
  {
    name: '1.9 TDI', blurb: '1.9 L pump-injector diesel, clatter and early boost',
    diesel: true,
    cyl: layout(even(4), [0], [0.24, 0.20, 0.21, 0.25]),         // fires 1-3-4-2 into a short log manifold
    litres: 1.9, boreStroke: 0.83, compression: 19, idle: 900, redline: 4700, inertia: 0.15,
    breath: 0.85, evo: 128, evc: 372, ivo: 348, ivc: 578, burnVar: 0.05,
    headerDia: 0.036,
    exhaust: [[0.15, 0.045, 2800, 0.84], [1.9, 0.055, 5500, 0.97], [0.50, 0.160, 2400, 0.93], [0.60, 0.054, 6000, 0.97]],
    steep: 0.8, blown: 'turbo', boostBar: 1.2, spool: 0.75, whistle: 1.4,
    inLevel: 0.32, mechLevel: 0.50,
    mass: 1350, vmax: 255, gears: 6, spread: 5.6, shiftTime: 0.25,   // long gears: tops out near 200 km/h
    block: [800, 1750, 3300],
    grip: 0.65,                                // front-wheel drive
  },
].map(defineEngine);

// Accepts a name, a position in the list (from 0) or a description of your own.
function findEngine(which) {
  if (typeof which === 'object') return defineEngine(which);
  const found = typeof which === 'number' ? engines[which] : engines.find((e) => e.name.toLowerCase() === String(which).toLowerCase());
  if (!found) throw new RangeError(`No engine called ${JSON.stringify(which)}. There are ${engines.length}: ${engines.map((e) => e.name).join(', ')}`);
  return found;
}

// =============================================================================
//  6. MICROPHONES, SPACE AND MASTERING
// =============================================================================

const microphones = ['Outside', 'Engine bay', 'Cabin'];
const TAPS = 47;

class Studio {
  mic = 0;                        // position in the microphones list
  volume = 0.8;

  fir = new Float64Array(TAPS);
  hist = Array.from({ length: 5 }, () => new Float64Array(TAPS * 2));      // written twice, so a read never wraps
  pos = 0;
  fdn = []; fl = []; fdLp = [];
  ground = [new Delay(), new Delay()];
  dcOut = []; boom = []; wall = []; exLp = [];
  inLp = new Biquad(); meLp = new Biquad();
  env = 0; gain = 0.3;

  constructor() {
    for (const len of [0.0297, 0.0371, 0.0411, 0.0437]) {
      const d = new Delay(), lp = new OnePole(); d.init(len * RATE); lp.set(2600, RATE);
      this.fdn.push(d); this.fl.push(len * RATE); this.fdLp.push(lp);
    }
    for (let c = 0; c < 2; ++c) {
      this.ground[c].init(400);
      this.dcOut.push(new OnePole()); this.boom.push(new Biquad()); this.wall.push(new Biquad()); this.exLp.push(new Biquad());
      this.dcOut[c].set(30, RATE); this.boom[c].bandpass(95, 0.9, RATE); this.wall[c].lowpass(620, 0.6, RATE); this.exLp[c].lowpass(1500, 0.6, RATE);
    }
    this.inLp.lowpass(1500, 0.6, RATE); this.meLp.lowpass(1400, 0.6, RATE);
    // half-band low-pass that takes the 96 kHz simulation down to 48 kHz
    let sum = 0;
    for (let i = 0; i < TAPS; ++i) {
      const x = i - (TAPS - 1) / 2;
      let h = x === 0 ? 0.46 : Math.sin(PI * 0.46 * x) / (PI * x);
      h *= 0.42 - 0.5 * Math.cos(2 * PI * i / (TAPS - 1)) + 0.08 * Math.cos(4 * PI * i / (TAPS - 1));
      this.fir[i] = h; sum += h;
    }
    for (let i = 0; i < TAPS; ++i) this.fir[i] /= sum;
    this.filters = [...this.fdLp, ...this.dcOut, ...this.boom, ...this.wall, ...this.exLp, this.inLp, this.meLp];
  }

  /** Runs the engine and writes `frames` samples at 48 kHz into left and right, fading from fade0 to fade1. */
  render(engine, left, right, start = 0, frames = left.length - start, fade0 = 1, fade1 = 1) {
    const { mic: m, volume: vol, fir, fdn, fl, fdLp, ground } = this;
    const [h0, h1, h2, h3, h4] = this.hist;
    for (let n = 0; n < frames; ++n) {
      for (let k = 0; k < 2; ++k) {
        engine.step();
        const p = this.pos, q = p + TAPS;
        h0[p] = h0[q] = engine.exL; h1[p] = h1[q] = engine.exR; h2[p] = h2[q] = engine.inlet; h3[p] = h3[q] = engine.mech; h4[p] = h4[q] = engine.road;
        this.pos = p + 1 === TAPS ? 0 : p + 1;
      }
      let s0 = 0, s1 = 0, s2 = 0, s3 = 0, s4 = 0;
      for (let i = 0, j = this.pos; i < TAPS; ++i, ++j) {
        const h = fir[i];
        s0 += h * h0[j]; s1 += h * h1[j]; s2 += h * h2[j]; s3 += h * h3[j]; s4 += h * h4[j];
      }
      let L, R, wet;
      if (m === 0)      { L = s0 + 0.55 * s2 + 0.8 * s3; R = s1 + 0.55 * s2 + 0.8 * s3; L += 0.6 * s4; R += 0.6 * s4; wet = 0.16; }
      else if (m === 1) { const x = 1.5 * s2 + 2.6 * s3 + 0.3 * s4; L = 0.45 * this.exLp[0].run(s0) + x; R = 0.45 * this.exLp[1].run(s1) + x; wet = 0.10; }
      else {
        const x = 1.2 * this.inLp.run(s2) + 1.2 * this.meLp.run(s3) + 0.10 * s2 + 0.8 * s4;
        L = this.wall[0].run(s0) * 0.85 + 0.05 * s0 + x; R = this.wall[1].run(s1) * 0.85 + 0.05 * s1 + x;
        L += 0.9 * this.boom[0].run(L); R += 0.9 * this.boom[1].run(R); wet = 0.05;
      }
      // reflection off the ground, then a small diffuse space
      ground[0].write(L); ground[1].write(R);
      if (m === 0) { L += 0.30 * ground[0].read(173); R += 0.30 * ground[1].read(191); }
      const f0 = fdLp[0].lp(fdn[0].read(fl[0])) * 0.80, f1 = fdLp[1].lp(fdn[1].read(fl[1])) * 0.80;
      const f2 = fdLp[2].lp(fdn[2].read(fl[2])) * 0.80, f3 = fdLp[3].lp(fdn[3].read(fl[3])) * 0.80;
      const sum = f0 + f1 + f2 + f3;
      fdn[0].write(L * 0.5 + f0 - 0.5 * sum); fdn[1].write(R * 0.5 + f1 - 0.5 * sum);
      fdn[2].write(L * 0.5 + f2 - 0.5 * sum); fdn[3].write(R * 0.5 + f3 - 0.5 * sum);
      L += wet * (f0 + f2 - f3) * 1.4; R += wet * (f1 + f3 - f2) * 1.4;
      L = this.dcOut[0].hp(L); R = this.dcOut[1].hp(R);

      // A recorder's level control: idle stays audible, full throttle does not clip.
      const pk = 0.5 * (L * L + R * R);
      this.env += (pk > this.env ? 0.0009 : 0.00010) * (pk - this.env);
      const lvl = Math.sqrt(this.env) + 1e-4;
      const g = Math.pow(lvl / 0.9, -0.55) * 0.24;
      this.gain += 0.002 * (Math.min(g, 1.6) - this.gain);
      const fade = fade0 + (fade1 - fade0) * n / frames;
      left[start + n]  = this.limit(L * this.gain * vol * fade * 1.15);
      right[start + n] = this.limit(R * this.gain * vol * fade * 1.15);
    }
    engine.flushTiny();
    for (const f of this.filters) f.flushTiny();
    this.env = flush(this.env);
  }
  limit(x) {                                                           // clean to 0.6, then rounds off
    const a = Math.abs(x);
    if (a <= 0.6) return x;
    const y = 0.6 + 0.38 * Math.tanh((a - 0.6) / 0.38);
    return x < 0 ? -y : y;
  }
}

// =============================================================================
//  7. AUTO-DRIVER: works the pedals for the demo mode and for WAV rendering
// =============================================================================

const FLAP_ACT = [[0, 1.6], [0.7, 0.25], [0, 1.1], [1, 1.3], [0, 1.4], [0.45, 0.6], [0, 0.35], [0.5, 0.12], [0, 0.16],
                  [0.5, 0.12], [0, 0.16], [0.6, 0.2], [0, 1.6], [1, 3.6], [0, 1.0], [0.4, 0.9], [0, 1.5]];             // gas, seconds

class AutoDriver {
  tp = 0; top = 0; phase = 0;
  reset() { this.tp = 0; this.phase = 0; this.top = 0; }
  next() { ++this.phase; this.tp = 0; }

  drive(e, dt) {
    const tm = e.telemetry(), s = e.spec;
    const tp = this.tp += dt;
    let gas = 0, brk = 0;
    e.setClutch(0); e.setAutomatic(false);
    if (s.propeller) {                                                 // aircraft run-up
      switch (this.phase) {
        case 0: gas = 0;                          if (tp > 5)  this.next(); break;
        case 1: gas = 0.40 * smooth01(tp / 3);    if (tp > 5)  this.next(); break;
        case 2: gas = 0.40 * (1 - tp);            if (tp > 3)  this.next(); break;
        case 3: gas = smooth01(tp / 4);           if (tp > 10) this.next(); break;
        case 4: gas = 0.55;                       if (tp > 4)  this.next(); break;
        default: gas = 0;                         if (tp > 5)  { this.phase = 0; this.tp = 0; } break;
      }
      e.setThrottle(gas); e.setBrake(0);
      return;
    }
    if (s.flap) {
      if (tp > FLAP_ACT[this.phase % FLAP_ACT.length][1]) this.next();
      e.setThrottle(FLAP_ACT[this.phase % FLAP_ACT.length][0]); e.setBrake(0);
      return;
    }
    const canShift = !tm.shifting && tp > 0.35;
    const last = Math.min(s.diesel ? 6 : 4, s.gears);
    switch (this.phase) {
      case 0: if (tp > 3.2) this.next(); break;                                // start and settle
      case 1: gas = tp < 0.22 ? 0.40 : 0; if (tp > 1.3) this.next(); break;    // a small blip, then a bigger one
      case 2: gas = tp < 0.34 ? 0.80 : 0; if (tp > 1.6) this.next(); break;
      case 3:                                                                  // up to the limiter and hold it there
        if (this.top === 0 && (tm.limiter || tp > 3)) this.top = tp;
        gas = this.top === 0 || tp < this.top + 0.65 ? 1 : 0;
        if (this.top > 0 && tp > this.top + 2.3) { this.top = 0; this.next(); e.shift(+1); }
        break;
      case 4:                                                                  // brake and gas together: launch control
        gas = tp > 0.35 ? 1 : 0; brk = 1;
        if (tp > (tm.launch ? 1.5 : 0.55)) this.next();
        break;
      case 5:                                                                  // flat out through the gears
        gas = 1;
        if (canShift && tm.gear > 0 && tm.rpm > s.redline * 0.975 && Math.abs(tm.slip) < 0.3) {
          if (tm.gear < last) { e.shift(+1); this.tp = 0.36 + 0.001 * tm.gear; } else this.next();
        }
        if (this.tp > 9) this.next();
        break;
      case 6: gas = 0; if (tp > 1) { this.next(); if (tm.gear < s.gears) e.shift(+1); } break;    // lift
      case 7: gas = 0.25; if (tp > 1.8) { this.next(); e.shift(-1); } break;   // cruise
      case 8:                                                                  // drop a gear and go again
        gas = 1;
        if (tp > 1.9 || (tp > 0.5 && tm.rpm > s.redline * 0.985)) this.next();
        break;
      case 9:                                                                  // brake hard, down through the gears
        brk = 0.75;
        if (canShift && tm.gear > 1 && e.gearRpm(tm.gear - 1) < s.redline * 0.80) { e.shift(-1); this.tp = 0.01; }
        if (tm.kmh < 2) { e.neutral(); this.next(); }
        if (this.tp > 10) { e.neutral(); this.next(); }
        break;
      default: brk = 0.5; if (tp > 2.2) { this.phase = 1; this.tp = 0; } break;
    }
    e.setThrottle(gas); e.setBrake(brk);
  }
}

// =============================================================================
//  8. WAV FILES
// =============================================================================

/** Packs two channels of samples into a 16-bit stereo WAV file. */
function encodeWav(left, right, sampleRate = RATE) {
  const bytes = left.length * 4, view = new DataView(new ArrayBuffer(44 + bytes));
  const text = (at, s) => { for (let i = 0; i < s.length; ++i) view.setUint8(at + i, s.charCodeAt(i)); };
  const pcm = (x) => { x = clampd(x, -1, 1) * 32767; return x < 0 ? -Math.round(-x) : Math.round(x); };
  text(0, 'RIFF'); view.setUint32(4, 36 + bytes, true); text(8, 'WAVEfmt ');
  view.setUint32(16, 16, true); view.setUint16(20, 1, true); view.setUint16(22, 2, true);
  view.setUint32(24, sampleRate, true); view.setUint32(28, sampleRate * 4, true); view.setUint16(32, 4, true); view.setUint16(34, 16, true);
  text(36, 'data'); view.setUint32(40, bytes, true);
  for (let i = 0, at = 44; i < left.length; ++i, at += 4) { view.setInt16(at, pcm(left[i]), true); view.setInt16(at + 2, pcm(right[i]), true); }
  return view.buffer;
}

/**
 * Lets the auto-driver take an engine for a drive, faster than real time and without a sound card.
 * Works in Node too. onBlock, if given, sees the telemetry after every 256 frames.
 */
function render(which, seconds = 30, { mic = 0, volume = 0.9, onBlock } = {}) {
  const e = new Engine(findEngine(which)), studio = new Studio(), driver = new AutoDriver();
  studio.mic = mic; studio.volume = volume;
  e.start();
  const block = 256, total = Math.trunc(seconds * RATE), length = Math.ceil(total / block) * block;
  const left = new Float32Array(length), right = new Float32Array(length);
  for (let i = 0; i < total; i += block) {
    driver.drive(e, block / RATE);
    const remaining = (total - i) / RATE;
    studio.render(e, left, right, i, block, clampd(remaining / 0.6, 0, 1), clampd((remaining - block / RATE) / 0.6, 0, 1));
    onBlock?.(e.telemetry(), i / RATE);
  }
  return { left, right, sampleRate: RATE };
}

// =============================================================================
//  9. LIVE SOUND: the half that runs on your page
// =============================================================================

// Measuring an engine takes a fraction of a second, so do it in slices and remember the answer.
const measured = new Map();
function measureGently(spec) {
  const key = JSON.stringify(spec);
  if (!measured.has(key)) measured.set(key, (async () => {
    const run = dyno(spec);
    for (;;) {
      const until = performance.now() + 8;
      do { const r = run.next(); if (r.done) return r.value; } while (performance.now() < until);
      await new Promise((resolve) => {                                 // setTimeout is throttled in the background, this is not
        const { port1, port2 } = new MessageChannel();
        port1.onmessage = () => { port1.close(); resolve(); };
        port2.postMessage(0);
      });
    }
  })());
  return measured.get(key);
}

const loaded = new WeakMap();                                          // audio contexts that already have the worklet

class FiringOrder {
  /** The AudioWorkletNode. Connect it to anything. */
  node;
  /** The latest state of the car, about 60 times a second. See Telemetry in firing-order.d.ts. */
  telemetry = null;
  /** Called with each new telemetry. */
  onTelemetry = null;
  /** Called when a gear change is refused, with 'tooFast' or 'atEnd'. */
  onShiftRefused = null;
  /** Called with an Error if the audio thread fails. */
  onError = null;

  #context; #ownContext; #spec; #mic = 0; #volume = 0.8; #automatic = false; #traction = true; #autoDrive = false;
  #switching = 0; #recording = null;

  /**
   * Browsers only allow sound after a click, tap or key press, so call this from one.
   *
   * engine       a name, a position in `engines`, or a description of your own
   * context      an AudioContext to use; one is made for you otherwise
   * destination  an AudioNode to connect to, or null to connect it yourself
   * workletUrl   where this file can be loaded from, if a bundler has renamed it
   */
  static async create({ engine = 0, context, destination, workletUrl = import.meta.url } = {}) {
    const spec = findEngine(engine);
    const ctx = context ?? new AudioContext({ sampleRate: RATE, latencyHint: 'interactive' });
    ctx.resume?.().catch(() => {});                                    // must happen before the first await
    if (!ctx.audioWorklet) throw new Error('AudioWorklet is not available. It needs a current browser and a page served over https or from localhost.');
    if (!loaded.has(ctx)) loaded.set(ctx, ctx.audioWorklet.addModule(workletUrl));
    try { await loaded.get(ctx); }
    catch (cause) { loaded.delete(ctx); if (!context) ctx.close(); throw cause; }

    const self = new FiringOrder();
    self.#context = ctx; self.#ownContext = !context;
    self.node = new AudioWorkletNode(ctx, 'firing-order', { numberOfInputs: 0, numberOfOutputs: 1, outputChannelCount: [2] });
    self.node.port.onmessage = ({ data }) => self.#hear(data);
    self.node.onprocessorerror = () => self.onError?.(new Error('The engine stopped: the audio thread hit an error'));
    if (destination !== null) self.node.connect(destination ?? ctx.destination);
    await self.setEngine(spec);
    return self;
  }

  get context() { return this.#context; }
  /** The description of the engine that is running. */
  get engine()  { return this.#spec; }

  /** Swaps the engine and starts it. Resolves once it is on its way to the audio thread. */
  async setEngine(which) {
    const spec = findEngine(which), turn = ++this.#switching;
    const levels = await measureGently(spec);
    if (turn !== this.#switching) return;                              // another one was picked in the meantime
    this.#spec = spec;
    this.#tell('engine', { spec, levels });
  }

  // The pedals, 0 to 1. The AudioParams behind them can be automated: car.params.throttle.linearRampToValueAtTime(...)
  get params() {
    const p = this.node.parameters;
    return { throttle: p.get('throttle'), brake: p.get('brake'), clutch: p.get('clutch') };
  }
  get throttle()  { return this.params.throttle.value; }
  set throttle(x) { this.params.throttle.value = clampd(+x, 0, 1); }
  get brake()     { return this.params.brake.value; }
  set brake(x)    { this.params.brake.value = clampd(+x, 0, 1); }
  get clutch()    { return this.params.clutch.value; }                 // 1 = pedal pushed down
  set clutch(x)   { this.params.clutch.value = clampd(+x, 0, 1); }

  start()          { this.#tell('ignition', true); }
  stop()           { this.#tell('ignition', false); }
  toggleIgnition() { this.#tell('ignition', null); }
  shiftUp()        { this.#tell('shift', +1); }
  shiftDown()      { this.#tell('shift', -1); }

  /** Automatic gearbox. */
  get automatic()   { return this.#automatic; }
  set automatic(on) { this.#tell('automatic', this.#automatic = !!on); }
  /** Traction control. */
  get traction()    { return this.#traction; }
  set traction(on)  { this.#tell('traction', this.#traction = !!on); }
  /** Lets it drive itself. The pedals do nothing while this is on. */
  get autoDrive()   { return this.#autoDrive; }
  set autoDrive(on) { if (this.#autoDrive !== !!on) this.#tell('autoDrive', this.#autoDrive = !!on); }
  /** Position in the `microphones` list. */
  get mic()         { return this.#mic; }
  set mic(m)        { this.#tell('mic', this.#mic = clampd(Math.trunc(m), 0, microphones.length - 1)); }
  /** 0 to 1.5. */
  get volume()      { return this.#volume; }
  set volume(v)     { this.#tell('volume', this.#volume = clampd(+v, 0, 1.5)); }

  get recording() { return this.#recording !== null; }
  startRecording() {
    if (this.#recording) return;
    this.#recording = { left: [], right: [], done: null };
    this.#tell('record', true);
  }
  /** Resolves with a WAV file as a Blob. */
  stopRecording() {
    const rec = this.#recording;
    if (!rec) return Promise.reject(new Error('Nothing is being recorded'));
    return rec.finished ??= new Promise((resolve) => { rec.done = resolve; this.#tell('record', false); });
  }

  /** Stops the sound for good and lets go of the audio thread. */
  async close() {
    this.#tell('close');
    this.node.disconnect();
    if (this.#ownContext && this.#context.state !== 'closed') await this.#context.close();
  }

  #tell(type, value) { this.node.port.postMessage({ type, value }); }
  #hear({ type, value }) {
    if (type === 'telemetry') { this.telemetry = value; this.onTelemetry?.(value); }
    else if (type === 'refused') this.onShiftRefused?.(value);
    else if (type === 'recorded' && this.#recording) { this.#recording.left.push(value.left); this.#recording.right.push(value.right); }
    else if (type === 'recordingDone' && this.#recording) {
      const { left, right, done } = this.#recording; this.#recording = null;
      const join = (parts) => {
        const all = new Float32Array(parts.reduce((n, p) => n + p.length, 0));
        let at = 0; for (const p of parts) { all.set(p, at); at += p.length; }
        return all;
      };
      done(new Blob([encodeWav(join(left), join(right), this.#context.sampleRate)], { type: 'audio/wav' }));
    }
  }
}

// =============================================================================
//  10. LIVE SOUND: the half that runs on the audio thread
// =============================================================================

// The simulation always runs at 48 kHz output. For a context at another rate, read
// between its samples along a smooth curve through the four nearest ones.
class Resampler {
  constructor(rate) { this.step = RATE / rate; this.at = 0; this.have = 0; this.left = this.right = new Float32Array(0); }
  pull(outL, outR, make) {
    const n = outL.length, need = Math.floor(this.at + this.step * (n - 1)) + 4;
    if (need > this.left.length) {
      const grow = (old) => { const b = new Float32Array(need + 8); b.set(old); return b; };
      this.left = grow(this.left); this.right = grow(this.right);
    }
    if (need > this.have) { make(this.left, this.right, this.have, need - this.have); this.have = need; }
    this.read(this.left, outL); this.read(this.right, outR);
    const end = this.at + this.step * n, used = Math.min(Math.floor(end), this.have);
    this.left.copyWithin(0, used, this.have); this.right.copyWithin(0, used, this.have);
    this.have -= used; this.at = end - used;
  }
  read(x, out) {
    for (let k = 0; k < out.length; ++k) {
      const p = this.at + this.step * k, i = Math.floor(p), f = p - i;
      const a = x[i], b = x[i + 1], c = x[i + 2], d = x[i + 3];
      out[k] = b + 0.5 * f * (c - a + f * (2 * a - 5 * b + 4 * c - d + f * (3 * (b - c) + d - a)));
    }
  }
}

if (typeof registerProcessor === 'function') {
  const REPORT = 1 / 60, CHUNK = 8192;                                 // seconds between telemetry; frames per piece of a recording

  registerProcessor('firing-order', class extends AudioWorkletProcessor {
    static get parameterDescriptors() {
      return ['throttle', 'brake', 'clutch'].map((name) => ({ name, defaultValue: 0, minValue: 0, maxValue: 1, automationRate: 'k-rate' }));
    }

    studio = new Studio();
    driver = new AutoDriver();
    engine = null; incoming = null;
    autoDrive = false; automatic = false; traction = true;
    level = 0;                                                         // fades each engine in and out
    open = true;
    resampler = sampleRate === RATE ? null : new Resampler(sampleRate);
    tape = null; taped = 0;
    sinceReport = 0; busy = 0; load = 0;

    constructor() {
      super();
      this.port.onmessage = ({ data: { type, value } }) => this.obey(type, value);
      this.make = (left, right, start, frames) => this.simulate(left, right, start, frames);
    }

    obey(type, value) {
      const { engine } = this;
      if (type === 'engine') { this.incoming = new Engine(value.spec, value.levels); this.incoming.start(); }
      else if (type === 'shift') { const said = engine?.userShift(value) ?? 'ok'; if (said !== 'ok') this.say('refused', said); }
      else if (type === 'ignition') { if (engine && value !== engine.ignition) engine.toggleIgnition(); }
      else if (type === 'automatic') this.automatic = value;
      else if (type === 'traction') this.traction = value;
      else if (type === 'autoDrive') { this.autoDrive = value; this.driver.reset(); if (!value) engine?.neutral(); }
      else if (type === 'mic') this.studio.mic = value;
      else if (type === 'volume') this.studio.volume = value;
      else if (type === 'record') { if (value) { this.newTape(); } else { this.sendTape(); this.tape = null; this.say('recordingDone'); } }
      else if (type === 'close') this.open = false;
    }
    say(type, value, transfer) { this.port.postMessage({ type, value }, transfer ?? []); }

    simulate(left, right, start, frames) {
      const { engine, studio } = this;
      if (this.autoDrive) this.driver.drive(engine, frames / RATE);
      else engine.setAutomatic(this.automatic);
      engine.setTraction(this.traction);
      const from = this.level, change = frames / RATE;
      // Out in a hundredth of a second, then the new one in over a tenth.
      this.level = this.incoming ? Math.max(0, from - change / 0.01) : Math.min(1, from + change / 0.09);
      studio.render(engine, left, right, start, frames, from, this.level);
      if (this.incoming && this.level === 0) this.swap();
    }
    swap() { this.engine = this.incoming; this.incoming = null; this.driver.reset(); }

    process(_, [[left, right]], { throttle, brake, clutch }) {
      if (!this.open) return false;
      if (!this.engine) { if (!this.incoming) return true; this.swap(); }
      const began = Date.now(), { engine } = this;
      if (!this.autoDrive) { engine.setThrottle(throttle[0]); engine.setBrake(brake[0]); engine.setClutch(clutch[0]); }

      if (this.resampler) this.resampler.pull(left, right, this.make);
      else this.simulate(left, right, 0, left.length);

      if (this.tape) this.record(left, right);
      this.busy += Date.now() - began;                                 // a coarse clock, but it averages out
      this.sinceReport += left.length / sampleRate;
      if (this.sinceReport >= REPORT) this.report();
      return true;
    }
    report() {
      this.load += 0.05 * (this.busy / 1000 / this.sinceReport - this.load);
      this.busy = this.sinceReport = 0;
      this.say('telemetry', { ...this.engine.telemetry(), load: this.load });
      this.engine.fired = 0;
    }

    newTape() { this.tape = { left: new Float32Array(CHUNK), right: new Float32Array(CHUNK) }; this.taped = 0; }
    record(left, right) {
      if (this.taped + left.length > CHUNK) { this.sendTape(); this.newTape(); }
      this.tape.left.set(left, this.taped); this.tape.right.set(right, this.taped); this.taped += left.length;
    }
    sendTape() {
      if (!this.tape) return;
      const left = this.tape.left.slice(0, this.taped), right = this.tape.right.slice(0, this.taped);
      this.say('recorded', { left, right }, [left.buffer, right.buffer]);
    }
  });
}

export { FiringOrder, engines, microphones, render, encodeWav, defineEngine, measureLevels, Engine, Studio, AutoDriver };
