// Multiplayer with Fusion Web in shared mode. The page starts offline; "Play Online" connects to a region (the one
// chosen, or the best, which the name server picks) and joins a random room (or creates one), and the car being driven
// becomes this player's networked car as it is; "Disconnect" takes the other players' cars away and leaves this one
// driving offline. No rollback and no prediction: each car is the state authority of its own object and sends its
// body, wheels, tires and inputs; a remote car runs no tick of its own (Sim::set_vehicle_remote) and is placed from
// what arrives, drawn a little in the past between the two states around that moment. A player who switches cars
// despawns their networked car and spawns one for the new car, so the other players see the same switch. No DOM here:
// the page and a Node.js test run it.

import {
  SnapshotBuffer,
  Synced,
  array,
  createFusion,
  createRealtimeClient,
  int8,
  lerp,
  quantized,
  quaternion,
  uint16,
  uint8,
  vec3,
} from '@photonengine/fusion-web';
import { SKID_SIGMA_MAX, clamp, worstSlip } from './sound.js';

const APP_ID_NOT_SET = '00000000-0000-0000-0000-000000000000';
// Replace with your own Fusion App ID from the Photon dashboard.
export const APP_ID = '00000000-0000-0000-0000-000000000000';
// Players meet only those of the same app id and app version: a client with another layout of Car cannot read this one's.
export const APP_VERSION = 'fusion-vehicle-physics-web-1';
// How far in the past a remote car is drawn, s: about three of the server's 30 states a second.
const DELAY = 0.1;

// One player's car. The server sends at its default rate, 30 states a second, the words that changed. The layout, in
// 4-byte words: position 3 (mm), rotation 1 (smallest three, about 0.1 degree), linear velocity 3 (cm/s), angular
// velocity 3 (mrad/s), steers 1 + 4 (mrad), wheel speeds 1 + 4 (0.1 rad/s), tire temperatures 1 + 4 (0.1 deg C),
// tire conditions 1 + 4 (0.0001), inputs 4 (0.01), gear 1, teleports 1, which car 1, its sounds' rpm, slip and flags
// 3, and Fusion's spawn marker 1: 41 words, 164 bytes. Which car never changes in a car's life, so it costs its 4
// bytes in the state a car arrives with and nothing after.
class Car extends Synced {
  static typeName = 'fusion-vehicle-physics-web-car';
  static ownerMode = 'playerAttached';

  position = vec3({ x: 0, y: 0, z: 0 }, quantized(0, 3));
  rotation = quaternion();
  linvel = vec3({ x: 0, y: 0, z: 0 }, quantized(0, 2));
  angvel = vec3({ x: 0, y: 0, z: 0 }, quantized(0, 3));
  // FL, FR, RL, RR: steer, rad, and rotational speed, rad/s.
  steers = array(quantized(0, 3), 4);
  omegas = array(quantized(0, 1), 4);
  // FL, FR, RL, RR: tire temperature, deg C, and condition, 1 new .. 0 worn out. The pressure follows from the
  // temperature (Sim::set_vehicle_tire_temperatures).
  temps = array(quantized(0, 1), 4);
  conditions = array(quantized(0, 4), 4);
  throttle = quantized(0, 2);
  brake = quantized(0, 2);
  steer = quantized(0, 2);
  handbrake = quantized(0, 2);
  gear = int8(0);
  // Counts the car's teleports (teleported()), wrapping at 256: a change makes the other players' copies snap.
  teleports = uint8(0);
  // Which car of the page's list (its prefab, model and paint).
  model = uint8(0);
  // What its sounds need (sound.js) that the rest does not carry, 12 bytes: the engine's rpm, whole (0..65535; the Sim
  // holds it under each car's redline + 1500, at most 8500), the slip of its grounded wheel that slides most, to
  // 0.001 (0..SKID_SIGMA_MAX, the top of the skid curve: more sounds the same), and flags: 1 a shift under way, 2 that
  // wheel on a loose surface. Clamped to those ranges.
  rpm = uint16(0);
  slip = quantized(0, 3);
  flags = uint8(0);

  // Not replicated (not a number by default): its index in the Sim, a remote car's states, the teleport count it
  // was last placed with (the shadow of `teleports`), and what its sounds were last sampled with (placeRemotes).
  vehicle = null;
  history = null;
  teleportsSeen = null;
  sound = null;

  // The local car, before each send: its state after the last tick.
  onBeforeSend() {
    const v = this.vehicle;
    // Switched away from: destroyed, until the server agrees.
    if (v === null) return;
    const xyz = (a, i = 0) => ({ x: a[i], y: a[i + 1], z: a[i + 2] });
    const pose = net.sim.vehicle_pose(v);
    this.position = xyz(pose);
    this.rotation = { ...xyz(pose, 3), w: pose[6] };
    this.linvel = xyz(net.sim.vehicle_linvel(v));
    this.angvel = xyz(net.sim.vehicle_angvel(v));
    this.steers = Array.from(net.sim.vehicle_wheel_steers(v));
    this.omegas = Array.from(net.sim.vehicle_wheel_omegas(v));
    this.temps = Array.from(net.sim.vehicle_tire_temperatures(v));
    this.conditions = Array.from(net.sim.vehicle_tire_conditions(v));
    [this.throttle, this.brake, this.steer, this.handbrake] = net.sim.vehicle_input(v);
    this.gear = net.sim.vehicle_gear(v);
    this.teleports = net.teleports;
    const { slip, loose } = worstSlip(net.sim.vehicle_wheel_grounded(v), net.sim.vehicle_wheel_slips(v),
      net.sim.vehicle_wheel_surfaces(v));
    this.rpm = Math.round(clamp(net.sim.vehicle_engine_rpm(v), 0, 65535));
    this.slip = clamp(slip, 0, SKID_SIGMA_MAX);
    this.flags = (net.sim.vehicle_shifting(v) ? 1 : 0) | (loose ? 2 : 0);
  }

  // A remote car, for each state that arrives: kept with the network time it was sent at, and its teleport count.
  onStateReceived({ time }) {
    const { position: p, rotation: q } = this;
    this.history ??= new SnapshotBuffer();
    this.history.push(time, {
      pose: [p.x, p.y, p.z, q.x, q.y, q.z, q.w],
      steers: [...this.steers],
      omegas: [...this.omegas],
      temps: [...this.temps],
      conditions: [...this.conditions],
      input: [this.throttle, this.brake, this.steer, this.handbrake],
      gear: this.gear,
      teleports: this.teleports,
      rpm: this.rpm,
      slip: this.slip,
      flags: this.flags,
    });
    net.received++;
  }
}

const net = {
  sim: null, // the Sim, this player's vehicle in it and which car it is, the setups of the cars, the page's callbacks
  car: 0,
  model: 0,
  setups: null,
  onAdd: null,
  onRemove: null,
  onSnap: null,
  fusion: null, // the Realtime and Fusion clients, made on the first "Play Online", again when `select` changes
  select: null, // whether they select the region (true) or let the name server pick the best (false)
  cars: null, // the spawner of Car
  mine: null, // this player's Car, online
  remotes: new Set(),
  region: '', // where this player is online
  connecting: false,
  leaving: false,
  failure: null, // why the last try or session ended, if it was not "Disconnect"
  received: 0,
  teleports: 0, // this player's car's teleports, wrapping at 256 (Car.teleports)
};

// The clients and the spawner, made again only when `select` changes (offline: no session to end). A car spawned here
// is given its vehicle; one arriving from another player is added to the Sim from the setup of its car, made remote
// and handed to onAdd with its index and which car it is. When its player leaves or switches cars, or this session
// ends, it is removed from the Sim and handed to onRemove.
async function clients(appId, appVersion, select) {
  if (net.fusion && net.select === select) return net.fusion;
  if (net.fusion) {
    net.fusion.dispose();
    net.fusion.realtime.dispose();
    net.fusion = null;
  }
  // 'select': the region is chosen from the name server's list (availableRegions, selectRegion); 'default': the name
  // server picks the best (the web client has no ping-based best). 'wss' (secure WebSockets, also realtime-core's
  // default) on every page: an https page, such as itch.io's, allows no 'ws'.
  const realtime = await createRealtimeClient({ appId, appVersion, regionSelection: select ? 'select' : 'default',
    protocol: 'wss' });
  // Before any join: the Fusion client listens to the room from the moment it is created.
  const fusion = await createFusion({ realtime });
  const cars = fusion.spawner(Car, {
    create: (vehicle) => Object.assign(new Car(), { vehicle: vehicle ?? null }),
  });
  cars.on('spawn', ({ object }) => {
    if (object.vehicle !== null) return;
    const { position: p, rotation: q } = object;
    object.vehicle = net.sim.add_vehicle(net.setups[object.model], p.x, p.y, p.z, q.x, q.y, q.z, q.w);
    object.teleportsSeen = object.teleports;
    net.sim.set_vehicle_remote(object.vehicle, true);
    net.remotes.add(object);
    net.onAdd?.(object.vehicle, object.model);
  });
  cars.on('despawn', ({ object }) => {
    if (object === net.mine) net.mine = null;
    if (!net.remotes.delete(object)) return;
    const index = object.vehicle;
    net.sim.remove_vehicle(index);
    vehicleRemoved(index);
    net.onRemove?.(index);
  });
  fusion.on('stop', ({ reason, message }) => {
    if (!net.leaving) net.failure = `session ended: ${reason}${message ? ` (${message})` : ''}`;
  });
  net.fusion = fusion;
  net.cars = cars;
  net.select = select;
  return fusion;
}

// Whether an App ID is set. Logs how to set one if not.
export function checkAppId(appId = APP_ID) {
  if (appId && appId !== APP_ID_NOT_SET) return true;
  console.error(
    'No Photon App ID is set, so Play Online does not work. Driving offline still does.\n' +
    '1. Create a Fusion 3 App ID at https://dashboard.photonengine.com\n' +
    '2. Set it as APP_ID in web/net.js\n' +
    '3. Reload the page',
  );
  return false;
}

// The region codes the name server offers this app id, from a client of its own that connects, takes the list and is
// disposed: no room, no car.
export async function listRegions(appId = APP_ID, appVersion = APP_VERSION) {
  const probe = await createRealtimeClient({ appId, appVersion, regionSelection: 'select', protocol: 'wss' });
  try {
    probe.connect().catch(() => {});
    return (await probe.availableRegions()).map((r) => r.code);
  } finally {
    probe.dispose();
  }
}

// "Play Online": asks the name server for its regions (listRegions) and hands their codes to `onRegions`, connects to
// `region` if it is one of them, else ('' included) to the best region, which the name server picks, joins a random
// room or creates one (joinRandomOrCreateRoom), and spawns `car`, the Sim's vehicle of that index, as this player's
// car, as it is; `model` is which of the page's cars it is, `setups` their setups, for the cars of the other players.
// `onSnap` is given a remote car's index when it is put where it teleported (placeRemotes). Rejects, and leaves this
// player offline, if a step fails. With no App ID set it logs that and stays offline. status() says why.
export async function goOnline({ sim, car, model, setups, region = '', onRegions, onAdd, onRemove, onSnap, appId = APP_ID,
  appVersion = APP_VERSION }) {
  if (net.connecting || isOnline()) return;
  if (!checkAppId(appId)) {
    net.failure = 'no App ID, set APP_ID in web/net.js';
    return;
  }
  Object.assign(net, { sim, car, model, setups, onAdd, onRemove, onSnap, connecting: true, leaving: false, failure: null });
  let realtime = null;
  try {
    const regions = await listRegions(appId, appVersion);
    onRegions?.(regions);
    const select = regions.includes(region);
    realtime = (await clients(appId, appVersion, select)).realtime;
    const connected = realtime.connect();
    connected.catch(() => {});
    if (select) {
      await realtime.availableRegions();
      await realtime.selectRegion(region);
    }
    await connected;
    net.region = realtime.bestRegion;
    await realtime.joinRandomOrCreateRoom();
    net.fusion.start();
    spawnMine();
  } catch (e) {
    net.failure = e?.code ? `${e.code}: ${e.message}` : String(e);
    await realtime?.disconnect().catch(() => {});
    throw e;
  } finally {
    net.connecting = false;
  }
}

// This player's car, for the Sim's vehicle net.car. The server forwards an object every second tick of its 30 by default
// (15 states a second): every tick.
function spawnMine() {
  net.mine = net.cars.spawn(net.car);
  net.mine.model = net.model;
  net.mine.object.setRoomSendInterval(1);
}

// The page took the Sim's vehicle `index` out (Sim::remove_vehicle): the cars after it, this player's too, move down
// one. The page moves its own index of this player's car.
export function vehicleRemoved(index) {
  for (const other of net.remotes) if (other.vehicle > index) other.vehicle--;
  if (net.car > index) net.car--;
  if (net.mine?.vehicle > index) net.mine.vehicle--;
}

// The page switched this player's car: it is now the Sim's vehicle `car`, which is the page's car `model`. Online, the
// networked car of the one before is despawned and one spawned for this one, so the other players see the switch. The
// new car's teleport count starts at 0; the other players' copies take the count it arrives with as their shadow, so
// its arrival is no teleport.
export function switchedCar(car, model) {
  Object.assign(net, { car, model, teleports: 0 });
  if (!net.mine || !isOnline()) return;
  net.mine.vehicle = null;
  net.mine.destroy();
  spawnMine();
}

// "Disconnect": leaves the room and the connection. The session's end despawns every car: the other players' are
// removed from the Sim, this player's stays there as it is. The other players' pages remove it.
export async function goOffline() {
  if (!net.fusion?.realtime.isConnected) return;
  // Until the next "Play Online": the session may end after the disconnect resolves.
  net.leaving = true;
  await net.fusion.realtime.disconnect();
}

export function isOnline() {
  return net.fusion?.session?.isRunning === true;
}

export function isConnecting() {
  return net.connecting;
}

// Before each physics tick, which ends `behind` s before now: each remote car moves to where it was DELAY s before
// that moment, between the two states around it, and takes their wheel steer and speed, tire temperatures and
// conditions, inputs and gear, and for its sounds their rpm and slip (eased between the two as the pose) and flags (the
// later state's). A teleport (its count changed) is not eased over: once the later state is the first with the new
// count, the car is at that state, put there at once (Sim.reset_vehicle), its shadow count takes the new one, and
// onSnap is given its index so the page draws it there without blending from its last place.
export function placeRemotes(behind) {
  const session = net.fusion?.session;
  if (!session?.isRunning) return;
  const time = session.networkTime - DELAY - behind;
  for (const car of net.remotes) {
    const at = car.history?.sample(time);
    if (!at) continue;
    const { from: a, to: b } = at;
    const alpha = a.teleports === b.teleports ? at.alpha : 1;
    const mix = (x, y) => x.map((v, i) => lerp(v, y[i], alpha));
    // The rotation by normalized lerp, on the shorter way round.
    const flip = a.pose[3] * b.pose[3] + a.pose[4] * b.pose[4] + a.pose[5] * b.pose[5] + a.pose[6] * b.pose[6] < 0;
    const pose = mix(a.pose, b.pose.map((v, i) => (flip && i > 2 ? -v : v)));
    const n = Math.hypot(pose[3], pose[4], pose[5], pose[6]);
    const v = car.vehicle;
    if (b.teleports !== car.teleportsSeen) {
      car.teleportsSeen = b.teleports;
      net.sim.reset_vehicle(v, pose[0], pose[1], pose[2], pose[3] / n, pose[4] / n, pose[5] / n, pose[6] / n);
      net.onSnap?.(v);
    } else {
      net.sim.set_vehicle_pose(v, pose[0], pose[1], pose[2], pose[3] / n, pose[4] / n, pose[5] / n, pose[6] / n);
    }
    net.sim.set_vehicle_wheel_steers(v, Float32Array.from(mix(a.steers, b.steers)));
    net.sim.set_vehicle_wheel_omegas(v, Float32Array.from(mix(a.omegas, b.omegas)));
    net.sim.set_vehicle_tire_temperatures(v, Float32Array.from(mix(a.temps, b.temps)));
    net.sim.set_vehicle_tire_conditions(v, Float32Array.from(mix(a.conditions, b.conditions)));
    net.sim.set_vehicle_input(v, ...b.input);
    net.sim.set_vehicle_gear(v, b.gear);
    car.sound = { rpm: lerp(a.rpm, b.rpm, alpha), slip: lerp(a.slip, b.slip, alpha), shifting: (b.flags & 1) !== 0,
      loose: (b.flags & 2) !== 0 };
  }
}

// After a physics tick, what the sounds of the remote car of the Sim's vehicle `v` play (sound.js's CarSound.update):
// the values sampled before the tick, its throttle, and its speed from its moves; null for another car or before its
// first sample.
export function remoteSound(v) {
  for (const car of net.remotes) {
    if (car.vehicle !== v || !car.sound) continue;
    return { ...car.sound, throttle: net.sim.vehicle_input(v)[0], speed: Math.hypot(...net.sim.vehicle_linvel(v)) };
  }
  return null;
}

// This player's car was put somewhere at once (a reset or an unflip): the other players' copies of it snap there
// instead of easing over. The next state sent carries the new place and the count.
export function teleported() {
  net.teleports = (net.teleports + 1) % 256;
}

// One line for the display: the connection state, the players in the room, and the traffic.
export function status() {
  if (net.connecting) return 'connecting';
  const session = net.fusion?.session;
  if (!session?.isRunning) return `offline${net.failure ? ` (${net.failure})` : ''}`;
  const { send, recv } = session.core.bandwidth();
  const kb = (r) => (r.currentAvgPerSecond / 1024).toFixed(1);
  const players = session.playerCount;
  return `online in ${net.region}, ${players} player${players === 1 ? '' : 's'} in the room, ` +
    `rtt ${(session.rtt * 1000).toFixed(0)} ms, send ${kb(send)} KB/s, receive ${kb(recv)} KB/s`;
}

// How many states have arrived for remote cars so far.
export function statesReceived() {
  return net.received;
}

export function networkTime() {
  return net.fusion?.session?.networkTime;
}
