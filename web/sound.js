// A car's engine and skid sounds, played from its samples with the Web Audio API, and heard where the car is as a
// positional sound. No DOM here: the page and a Node.js test run it.
//
// Engine: three looping samples (idle, on throttle, lifted), one heard at a time and faded into the next over
// SAMPLE_FADE, each played at the engine's rpm over the rpm it was rendered at, that rpm eased toward the engine's.
// The engine's level dips while a shift is under way. Skid: one looping sound, the squeal on a hard surface and the
// loose loop on gravel, grass or sand, louder and (the squeal) higher with the slip of the grounded wheel that slides
// most, silent below SKID_SPEED_GATE.
//
// Heard: both are positional players at the car's origin (unit_size 5, max_distance 80, the skid at volume_db -6),
// and the listener is at the driven car's aim (its prefab's fx.aim), turned as the camera. Each frame (hear) every
// car's players take a stereo mix for the distance and direction from that listener: the level is the inverse
// distance's plus the player's volume_db, capped at max_db, times 1 - distance / max_distance (silent from 80 m); a
// distance filter, a high shelf at 5 kHz, cuts more as that level falls under 1; and the pan is an equal-power law at
// panning strength 0.5, from the direction's side component in the listener's horizontal plane. The pan is a StereoPannerNode, which does no distance attenuation of its own, so the
// distance is applied once, in each player's level. Not played: the impact sound.

const PITCH_SMOOTH = 12;
const VOL_ENGINE = -10;
const SHIFT_VOL_DIP = -6;
const SAMPLE_FADE = 0.08;
const SAMPLE_THROTTLE_ON = 0.05;
const SAMPLE_IDLE_BAND = 1.2;
const VOL_MUTE = -80;
const SKID_SIGMA_MIN = 0.85;
// The slip at the top of the skid curve: more sounds the same.
export const SKID_SIGMA_MAX = 2.5;
const VOL_SKID_MIN = -26;
const VOL_SKID_MAX = -5;
const SKID_SMOOTH = 14;
const SKID_SPEED_GATE = 1.5;
const SKID_SWITCH_DB = -60;
// The players' settings.
const UNIT_SIZE = 5;
const MAX_DB = 3;
const MAX_DISTANCE = 80;
const SKID_DB = -6;
const CMP_EPSILON = 0.00001;
const FILTER_HZ = 5000;
const FILTER_DB = -24;
// The pan at panning strength 0.5: g = (1 - 0.5)^2, f = (1 - g) / (1 + g).
const PAN_F = 0.6;
// Gravel, grass and sand (SurfaceKind 2, 3, 4).
const LOOSE = [2, 3, 4];
// A value set here is eased in over about 10 ms.
const RAMP = 0.005;

export const dbToGain = (db) => 10 ** (db / 20);
export const gainToDb = (gain) => 20 * Math.log10(gain);
const lerp = (a, b, t) => a + (b - a) * t;
export const clamp = (x, lo, hi) => Math.min(Math.max(x, lo), hi);
const moveToward = (from, to, step) => (Math.abs(to - from) <= step ? to : from + Math.sign(to - from) * step);

// The worst slip, from each wheel's grounded flag, slip (sigma) and surface kind: the largest slip of a
// grounded wheel, and whether that wheel is on a loose surface (none grounded: 0, not loose).
export function worstSlip(grounded, slips, surfaces) {
  let slip = 0;
  let surface = 0;
  slips.forEach((s, i) => {
    if (grounded[i] && s >= slip) [slip, surface] = [s, surfaces[i]];
  });
  return { slip, loose: LOOSE.includes(surface) };
}

// Each file decoded once per audio context, kept for the next car that plays it.
const decoded = new Map();
function load(context, url) {
  if (!decoded.has(url)) {
    decoded.set(url, fetch(url).then((r) => {
      if (!r.ok) throw new Error(`${url}: ${r.status} ${r.statusText}`);
      return r.arrayBuffer();
    }).then((data) => context.decodeAudioData(data)));
  }
  return decoded.get(url);
}

// The sounds of a car whose prefab is `prefab` (its fx and its engine's idle_rpm), playing silent until `update` and
// `hear`; `base` is the URL the prefab's paths are relative to.
export async function carSound(context, prefab, base) {
  const url = (path) => new URL(path, base).href;
  const { samples } = prefab.fx;
  const [idle, throttle, lifted, squeal, loose] = await Promise.all([
    ...['engine_idle', 'engine_throttle', 'engine_lifted'].map((name) => load(context, url(`${samples}${name}.wav`))),
    load(context, url('audio/vehicle/skid.ogg')),
    load(context, url('audio/vehicle/skid_loose.wav')),
  ]);
  return new CarSound(context, prefab, { idle, throttle, lifted, squeal, loose });
}

export class CarSound {
  constructor(context, prefab, buffers) {
    const { fx } = prefab;
    this.context = context;
    this.buffers = buffers;
    this.idleRpm = prefab.drivetrain.engine.idle_rpm;
    this.renderRpm = [fx.idle_sample_rpm, fx.sample_rpm, fx.sample_rpm];
    // Unheard until the first `hear`.
    this.distance = Infinity;
    // Both players are at the car's origin: one pan for the two. Mono in (the skid squeal, the one stereo file, is
    // mixed down), as the stereo gains below are for a mono sound.
    this.pan = context.createStereoPanner();
    this.pan.channelCountMode = 'explicit';
    this.pan.channelCount = 1;
    this.pan.connect(context.destination);

    // The engine: idle, on throttle, lifted, all looping from the start, each through its own level.
    [this.engine, this.engineFilter] = this.player();
    this.voices = [buffers.idle, buffers.throttle, buffers.lifted].map((buffer) => {
      const gain = context.createGain();
      gain.gain.value = dbToGain(VOL_MUTE);
      gain.connect(this.engine);
      const source = this.loop(buffer, gain);
      return { source, gain };
    });
    this.voiceGain = [0, 0, 0];
    this.soundRpm = this.idleRpm;
    this.engineDb = VOL_ENGINE;

    // The skid: the squeal first, silent.
    [this.skid, this.skidFilter] = this.player();
    this.skidDb = -80;
    this.skidPitch = 1;
    this.skidLoose = false;
    this.skidSource = this.loop(buffers.squeal, this.skid);
    this.heard(false);
  }

  // A positional player. Its level goes through its distance filter into the pan.
  player() {
    const level = this.context.createGain();
    const filter = this.context.createBiquadFilter();
    filter.type = 'highshelf';
    filter.frequency.value = FILTER_HZ;
    level.connect(filter);
    filter.connect(this.pan);
    return [level, filter];
  }

  loop(buffer, to) {
    const source = this.context.createBufferSource();
    source.buffer = buffer;
    source.loop = true;
    source.connect(to);
    source.start();
    return source;
  }

  // A player's gain as heard at this.distance with its volume_db `db`: the inverse distance's
  // level plus volume_db, capped at max_db, times 1 - distance / max_distance.
  level(db) {
    const near = gainToDb(1 / (this.distance / UNIT_SIZE + CMP_EPSILON));
    return dbToGain(Math.min(near + db, MAX_DB)) * Math.max(0, 1 - this.distance / MAX_DISTANCE);
  }

  set(param, value) {
    param.setTargetAtTime(value, this.context.currentTime, RAMP);
  }

  // Each player's level and distance filter for its volume_db now. The shelf gain is (1 - min(1, level)) *
  // FILTER_DB, as a linear gain g, taken where the cookbook shelf takes the square root of its gain, so the highs fall
  // to g squared: twice the dB on the BiquadFilterNode (the cookbook's shelf with slope 1).
  heard(ramp = true) {
    const players = [[this.engine, this.engineFilter, this.engineDb], [this.skid, this.skidFilter, this.skidDb]];
    for (const [level, filter, db] of players) {
      const gain = this.level(db);
      const shelf = 2 * (1 - Math.min(1, gain)) * FILTER_DB;
      if (ramp) {
        this.set(level.gain, gain);
        this.set(filter.gain, shelf);
      } else {
        level.gain.value = gain;
        filter.gain.value = shelf;
      }
    }
  }

  // Each frame: the car's origin `at` ([x, y, z]) heard by the listener at `position`, whose right and forward are
  // unit vectors. The stereo pan: the side component over the direction's length in the listener's horizontal
  // plane (none: centred), as left and right gains sqrt((1 -+ f c) / 2); a StereoPannerNode at
  // pan = asin(f c) * 2 / pi gives a mono sound exactly those gains.
  hear(at, { position, right, forward }) {
    const d = at.map((x, i) => x - position[i]);
    const dot = (u) => u[0] * d[0] + u[1] * d[1] + u[2] * d[2];
    this.distance = Math.hypot(...d);
    const x = dot(right);
    const flat = Math.hypot(x, dot(forward));
    const side = clamp(x / (flat === 0 ? 1 : flat), -1, 1);
    this.set(this.pan.pan, (Math.asin(PAN_F * side) * 2) / Math.PI);
    this.heard();
  }

  // One physics tick of `dt` s: the engine's rpm, the throttle input (0..1), whether a shift is under way, the body's
  // speed (m/s), the worst grounded wheel's slip (sigma) and whether it is on a loose surface (worstSlip).
  update(dt, { rpm, throttle, shifting, speed, slip, loose }) {
    // Engine.
    throttle = clamp(throttle, 0, 1);
    const k = 1 - Math.exp(-PITCH_SMOOTH * dt);
    this.soundRpm = lerp(this.soundRpm, rpm, k);
    const heard = throttle > SAMPLE_THROTTLE_ON ? 1 : rpm < this.idleRpm * SAMPLE_IDLE_BAND ? 0 : 2;
    this.voices.forEach(({ source, gain }, i) => {
      this.voiceGain[i] = moveToward(this.voiceGain[i], i === heard ? 1 : 0, dt / SAMPLE_FADE);
      this.set(gain.gain, dbToGain(Math.max(gainToDb(this.voiceGain[i]), VOL_MUTE)));
      this.set(source.playbackRate, Math.max(this.soundRpm / this.renderRpm[i], 0.01));
    });
    this.engineDb = lerp(this.engineDb, VOL_ENGINE + (shifting ? SHIFT_VOL_DIP : 0), k);

    // Skid.
    let targetDb = -80;
    let targetPitch = 1;
    if (loose !== this.skidLoose) {
      // Dip to silence, then swap: one player, one sound at a time.
      if (this.skidDb < SKID_SWITCH_DB) {
        this.skidSource.stop();
        this.skidSource.disconnect();
        this.skidLoose = loose;
        this.skidSource = this.loop(loose ? this.buffers.loose : this.buffers.squeal, this.skid);
      }
    } else if (slip > SKID_SIGMA_MIN && speed > SKID_SPEED_GATE) {
      const s = clamp((slip - SKID_SIGMA_MIN) / (SKID_SIGMA_MAX - SKID_SIGMA_MIN), 0, 1);
      targetDb = lerp(VOL_SKID_MIN, VOL_SKID_MAX, s) + SKID_DB;
      // A squeal rises; the loose loop stays flat.
      if (!loose) targetPitch = 1 + 0.3 * s;
    }
    const ks = 1 - Math.exp(-SKID_SMOOTH * dt);
    this.skidDb = lerp(this.skidDb, targetDb, ks);
    this.skidPitch = lerp(this.skidPitch, targetPitch, ks);
    this.set(this.skidSource.playbackRate, this.skidPitch);
    this.heard();
  }

  // Silent for good: the sources stop and every node leaves the graph (the decoded files stay for the next car).
  stop() {
    for (const { source } of this.voices) {
      source.stop();
      source.disconnect();
    }
    this.skidSource.stop();
    this.skidSource.disconnect();
    this.pan.disconnect();
  }
}
