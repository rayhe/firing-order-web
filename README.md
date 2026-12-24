# Firing Order Web

Twenty engines you can drive in your browser. Every sound is simulated live, with no audio samples and no dependencies.

![The dashboard with the Exotic V10 pulling hard in fourth gear](media/screenshot.jpg)

This is a JavaScript port of [Firing Order](https://github.com/Meenic/firing-order) by Meenic, a C++ program that does the same in a terminal. The physics, the engines and the sound design are theirs. This project moves them to the browser and makes them easy to put on your own page.

## Try it

```sh
git clone https://github.com/rayhe/firing-order-web
cd firing-order-web
python3 -m http.server
```

Open http://localhost:8000 and start the engine. There is nothing to build or install. It needs a web server because browsers don't load modules from a plain file.

| Key | Action | Key | Action |
|---|---|---|---|
| `W` / `↑` | Gas | `←` `→` | Change engine |
| `S` / `↓` | Brake | `G` | Automatic gearbox |
| `X` / `Z` | Gear up / down | `T` | Traction control |
| `V` | Clutch | `C` | Microphone: outside, engine bay, cabin |
| `Space` | Blip the throttle | `A` | Let it drive itself |
| `0`-`9` | Hold a throttle position | `R` | Record to a WAV file |
| `E` | Ignition | `+` `-` | Volume |

The pedals on the page work with a mouse or with several fingers at once. Press nearer the top to push harder.

**Launch control:** in first gear, hold the brake and the gas together, then let go of the brake.

**The ring inside the rev counter** shows the firing order: one mark per cylinder, placed where it fires in the engine's cycle, in two colours for the two exhaust banks. A mark lights up when that cylinder burns, so you can watch the rev limiter and the overrun cut them off.

## Use it on your page

Copy [`firing-order.js`](firing-order.js) next to your page. That one file is the whole library.

```html
<button id="go">Start</button>
<script type="module">
  import { FiringOrder } from './firing-order.js';

  document.getElementById('go').onclick = async () => {
    const car = await FiringOrder.create({ engine: 'Flat-plane V8' });
    car.onTelemetry = (t) => console.log(t.rpm, t.gear, t.kmh);
    car.throttle = 0.6;
  };
</script>
```

Browsers only allow sound after a click, tap or key press, so call `create()` from one.

| | |
|---|---|
| `car.throttle`, `car.brake`, `car.clutch` | Pedals, 0 to 1 |
| `car.params.throttle` and so on | The same as [AudioParams](https://developer.mozilla.org/docs/Web/API/AudioParam), to schedule or automate them |
| `car.shiftUp()`, `car.shiftDown()` | Gears. `car.onShiftRefused` tells you when it would over-rev |
| `car.start()`, `car.stop()`, `car.toggleIgnition()` | Ignition |
| `car.automatic`, `car.traction`, `car.autoDrive` | Automatic gearbox, traction control, let it drive itself |
| `car.setEngine(engine)` | Swap the engine: a name, a position in `engines`, or your own |
| `car.mic`, `car.volume` | Position in `microphones`, and 0 to 1.5 |
| `car.telemetry`, `car.onTelemetry` | Revs, speed, gear, torque, boost, g, wheel slip and more, 60 times a second |
| `car.startRecording()`, `await car.stopRecording()` | A WAV file as a Blob |
| `car.node` | The AudioWorkletNode, to connect to your own audio graph |
| `car.close()` | Done with it |

`create()` also takes a `context` and a `destination` if you already have an audio graph. It works at any sample rate. The types are in [`firing-order.d.ts`](firing-order.d.ts).

**With a bundler:** the browser's audio thread loads `firing-order.js` a second time, by its address. If your bundler merges it into another file, serve an untouched copy as well and pass its address as `workletUrl`.

**Without a sound card:** `render('Grand Prix V10', 30)` returns 30 seconds of a scripted drive as samples, and `encodeWav()` turns them into a file. Both also work in Node.

## Add your own engine

Describe it and pass it in. Only `cyl` and `exhaust` are required, and loudness sets itself.

```js
car.setEngine({
  name: 'Parallel twin',
  cyl: [{ fireDeg: 0, headerLen: 0.45 }, { fireDeg: 270, headerLen: 0.50 }],
  exhaust: [[0.6, 0.05, 11000, 0.98], [0.4, 0.09, 6000, 0.95]],   // length m, diameter m, loss Hz, gain
  litres: 0.7, idle: 1200, redline: 10000, inertia: 0.05,
  mass: 190, vmax: 210, crackle: 0.4,
});
```

The twenty in section 5 of [`firing-order.js`](firing-order.js) are written the same way, and `DEFAULTS` in section 3 explains every setting.

## Is it the same engine?

Both versions were run over the same 14-second scripted drive, all twenty engines, against version 1.1.1 of the original (commit `5a431e8`):

- **The waveform** is the same, to within one step of a 16-bit file, for at least the first 1.1 seconds of every engine. For four of them it stays the same to the end. (Checked at 47 points a second.)
- **After that** the other sixteen drift, because the two maths libraries round differently and that eventually tips a random misfire the other way. The port drifts from itself just as far if you nudge its starting speed by a billionth.
- **Overall loudness** stays within 0.2 dB. Every octave stays within 1.3 dB, except on the two-stroke dirt bike (2.3 dB).

[`test/compare.mjs`](test/compare.mjs) repeats this against a C++ binary you have built.

Three things differ on purpose. The crankshaft's sine and cosine are worked out once per step instead of once per cylinder, very small numbers are rounded to zero once per block instead of by the processor, and engines fade in and out in smaller steps to suit the browser's shorter audio blocks.

## Will it keep up?

The simulation runs 96,000 times a second on the audio thread. On a desktop PC in Chromium the engines need between a tenth and a third of one core, with the twelve-cylinder ones the heaviest. `telemetry.load` reports the share of real time it is using, and the sound starts to break up as that nears 1.

It has only been tried in Chromium on a desktop so far. If you run it on a phone, or in Firefox or Safari, an issue saying how it went is welcome.

## Tests

```sh
npm test                                        # starts, idles and revs every engine
node test/compare.mjs path/to/firing-order      # compares with the C++ original
```

## Credits and licence

[Firing Order](https://github.com/Meenic/firing-order) is by Meenic. The port was written by Claude Opus 5.6 for [rayhe](https://github.com/rayhe).

[MIT](LICENSE), like the original.
