/** One combustion chamber. A rotary has three per rotor, one for each face. */
export interface Cylinder {
  /** When it fires, in crank degrees from the start of the cycle (720 for a four-stroke, 360 two-stroke, 1080 rotary). */
  fireDeg: number;
  /** Which exhaust it feeds, from 0. */
  bank?: number;
  /** Length of its exhaust header in metres. */
  headerLen?: number;
  /** Share a header by giving cylinders the same number. -1, the default, gives it one of its own. */
  header?: number;
}

/** [length in metres, diameter in metres, frequency above which sound is lost in Hz, gain 0..1] */
export type ExhaustPipe = [length: number, diameter: number, lossHz: number, gain: number];

/** Describes an engine and the car, bike or aircraft around it. Only cyl and exhaust are required. */
export interface EngineSpec {
  name?: string;
  blurb?: string;
  kind?: 'fourStroke' | 'twoStroke' | 'rotary';
  diesel?: boolean;
  cyl: Cylinder[];

  litres?: number;
  boreStroke?: number;
  compression?: number;
  rodRatio?: number;
  /** rpm */
  idle?: number;
  /** rpm */
  redline?: number;
  /** kg m² */
  inertia?: number;
  /** Valve area multiplier. */
  breath?: number;
  /** Exhaust valve opens, in degrees after firing. */
  evo?: number;
  /** Exhaust valve closes. */
  evc?: number;
  /** Intake valve opens. */
  ivo?: number;
  /** Intake valve closes. */
  ivc?: number;
  friction?: number;
  /** How much each combustion differs from the last. */
  burnVar?: number;
  /** Degrees. */
  burnDur?: number;
  /** The sound comes from a loose flap. You know which engine this is for. */
  flap?: boolean;

  /** Metres. */
  headerDia?: number;
  /** One bank's exhaust, from the collector to the tip. Every bank gets the same. */
  exhaust: ExhaustPipe[];
  /** Joins the banks with an X-pipe after this exhaust section. -1 for none. */
  crossAfter?: number;
  crossMix?: number;
  /** Exhaust rasp. */
  steep?: number;
  /** Turbulence hiss. */
  exNoise?: number;
  /** Distance to the listener dulls the exhaust above this many Hz. */
  airHz?: number;

  /** Metres. */
  runnerLen?: number;
  /** Litres. */
  plenum?: number;
  /** Metres. */
  ductLen?: number;

  blown?: 'none' | 'turbo' | 'roots';
  boostBar?: number;
  spool?: number;
  whistle?: number;
  bov?: 'none' | 'blowOff' | 'flutter';

  /** Pops when you lift off, 0..1. */
  crackle?: number;
  exLevel?: number;
  inLevel?: number;
  mechLevel?: number;
  gearWhine?: number;
  /** Resonances of the engine block, in Hz. */
  block?: [number, number, number];

  /** kg */
  mass?: number;
  /** km/h */
  vmax?: number;
  gears?: number;
  /** Ratio between first and top gear. */
  spread?: number;
  /** Seconds. Under 0.1 it shifts with your foot down. */
  shiftTime?: number;
  /** In g. */
  grip?: number;
  squeal?: number;
  /** Seconds to push the gas right down. */
  pedalTime?: number;
  /** Turns a propeller instead of a car. */
  propeller?: boolean;
  propGear?: number;
  propBlades?: number;
  propLevel?: number;
}

export interface Telemetry {
  rpm: number;
  /** Throttle plate, 0..1. At idle and during a shift this is not where your foot is. */
  throttle: number;
  /** The gas pedal, 0..1. */
  pedal: number;
  brake: number;
  /** 1 = pedal pushed down. */
  clutch: number;
  /** Manifold pressure in atmospheres. */
  map: number;
  /** Bar. */
  boost: number;
  kmh: number;
  nm: number;
  kw: number;
  /** 0 = neutral. */
  gear: number;
  running: boolean;
  limiter: boolean;
  shifting: boolean;
  clutchSlip: boolean;
  /** Driven wheels against the road: above 0 they spin, below 0 they lock. */
  slip: number;
  /** Acceleration in g. */
  g: number;
  /** Traction control is holding the engine back right now. */
  traction: boolean;
  /** Launch control is holding the revs. */
  launch: boolean;
  automatic: boolean;
  tcOn: boolean;
  /** One bit per cylinder that has burned since the last report, in the order of `cyl`. */
  fired: number;
}

export interface LiveTelemetry extends Telemetry {
  /** Share of real time the simulation needs. Near 1 the sound starts to break up. */
  load: number;
}

/** A name, a position in `engines`, or a description of your own. */
export type EngineChoice = string | number | EngineSpec;

export interface CreateOptions {
  engine?: EngineChoice;
  /** One is made for you, and closed again by close(), if you leave this out. */
  context?: AudioContext;
  /** Where the sound goes. Leave it out for the speakers; null to connect `node` yourself. */
  destination?: AudioNode | null;
  /** Where firing-order.js can be loaded from as it is. Needed if a bundler has merged or renamed it. */
  workletUrl?: string | URL;
}

/** An engine you can hear and drive. */
export class FiringOrder {
  private constructor();
  /** Browsers only allow sound after a click, tap or key press, so call this from one. */
  static create(options?: CreateOptions): Promise<FiringOrder>;

  readonly node: AudioWorkletNode;
  readonly context: AudioContext;
  readonly engine: Required<EngineSpec>;
  /** null until the first report arrives. */
  readonly telemetry: LiveTelemetry | null;

  onTelemetry: ((telemetry: LiveTelemetry) => void) | null;
  onShiftRefused: ((why: 'tooFast' | 'atEnd') => void) | null;
  onError: ((error: Error) => void) | null;

  /** 0..1 */
  throttle: number;
  /** 0..1 */
  brake: number;
  /** 0..1, 1 = pedal pushed down. */
  clutch: number;
  /** The pedals as AudioParams, to automate them. */
  readonly params: { throttle: AudioParam; brake: AudioParam; clutch: AudioParam };

  /** Swaps the engine and starts it. */
  setEngine(engine: EngineChoice): Promise<void>;
  start(): void;
  stop(): void;
  toggleIgnition(): void;
  shiftUp(): void;
  shiftDown(): void;

  automatic: boolean;
  traction: boolean;
  /** Lets it drive itself. The pedals do nothing while this is on. */
  autoDrive: boolean;
  /** Position in `microphones`. */
  mic: number;
  /** 0..1.5 */
  volume: number;

  readonly recording: boolean;
  startRecording(): void;
  /** Resolves with a WAV file. */
  stopRecording(): Promise<Blob>;

  close(): Promise<void>;
}

export const engines: Required<EngineSpec>[];
export const microphones: string[];

export interface Rendered { left: Float32Array; right: Float32Array; sampleRate: number }

/** Takes an engine for a scripted drive, faster than real time and without a sound card. Works in Node. */
export function render(engine: EngineChoice, seconds?: number, options?: {
  mic?: number;
  volume?: number;
  onBlock?: (telemetry: Telemetry, seconds: number) => void;
}): Rendered;

/** Packs two channels into a 16-bit stereo WAV file. */
export function encodeWav(left: Float32Array, right: Float32Array, sampleRate?: number): ArrayBuffer;

/** Fills in the defaults and throws if something is wrong. */
export function defineEngine(spec: EngineSpec): Required<EngineSpec>;

// ---- The simulation itself, for when you want to run it your own way ----

export interface Levels { exhaust: number; intake: number; mechanical: number }
export function measureLevels(spec: EngineSpec): Levels;

/** One engine and its car. Call step() 96,000 times for each second. */
export class Engine {
  /** Leave levels out to have them measured, which takes a fraction of a second. */
  constructor(spec: EngineSpec, levels?: Levels | null);
  readonly spec: Required<EngineSpec>;
  readonly exL: number;
  readonly exR: number;
  readonly inlet: number;
  readonly mech: number;
  readonly road: number;
  fired: number;
  step(): void;
  start(): void;
  stop(): void;
  toggleIgnition(): void;
  warmStart(): void;
  setThrottle(x: number): void;
  setBrake(x: number): void;
  setClutch(x: number): void;
  setAutomatic(on: boolean): void;
  setTraction(on: boolean): void;
  shift(direction: 1 | -1): 'ok' | 'atEnd' | 'tooFast';
  userShift(direction: 1 | -1): 'ok' | 'atEnd' | 'tooFast';
  neutral(): void;
  gearRpm(gear: number): number;
  rpm(): number;
  telemetry(): Telemetry;
}

/** Microphones, room and mastering: turns an Engine into 48 kHz stereo. */
export class Studio {
  mic: number;
  volume: number;
  render(engine: Engine, left: Float32Array, right: Float32Array, start?: number, frames?: number, fadeFrom?: number, fadeTo?: number): void;
}

/** Works the pedals. Call drive() before each block. */
export class AutoDriver {
  reset(): void;
  drive(engine: Engine, seconds: number): void;
}
