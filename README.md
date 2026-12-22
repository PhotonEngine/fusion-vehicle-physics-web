![Vehicle Physics](docs/images/banner.jpg)

# Fusion Vehicle Physics for Web

*An official Photon Fusion sample from the [Photon](https://www.photonengine.com) team.*

A driving sandbox for the browser where players drive cars around a race track, alone or together in a room, built with Fusion Web. It shows how to put a physics simulation written outside JavaScript online. The vehicle physics is custom built in Rust on the [Rapier](https://rapier.rs) physics engine, compiled to WebAssembly and drawn with [three.js](https://threejs.org).

Every player simulates their own car and sends its state with Fusion Web, and everyone else sees it move smoothly between the received states. The three cars share the same physics code and only differ in their settings. A telemetry panel shows the engine, the suspension and the temperature, pressure and wear of each tire while driving.

![Three players driving in the same room](docs/images/online.gif)
![Muscle car with the telemetry panels](docs/images/telemetry.gif)

## Quick Start

You need [Rust](https://www.rust-lang.org/tools/install), [Node.js](https://nodejs.org) 22.3 or later and Python, or any other local web server.

1. Install the build tools and the Fusion Web package.

   ```
   rustup target add wasm32-unknown-unknown
   cargo install wasm-bindgen-cli --version 0.2.130 --locked
   npm install --prefix web
   ```

2. Build the physics module.

   ```
   cargo build --manifest-path sim/Cargo.toml --release --target wasm32-unknown-unknown
   wasm-bindgen --target web --out-dir web/pkg sim/target/wasm32-unknown-unknown/release/sim.wasm
   ```

3. Create a Fusion 3 App ID in the [Photon dashboard](https://dashboard.photonengine.com) and set it as `APP_ID` in `web/net.js`. You can skip this step if you only want to drive offline.

4. Start a web server and open http://127.0.0.1:8000/.

   ```
   python -m http.server 8000 --bind 127.0.0.1 --directory web
   ```

To test multiplayer, open the page in two browser windows, select the same region and press **Play Online** in both.

## Controls

| Key | Action |
|---|---|
| `W` or `Up` | Throttle |
| `S` or `Down` | Brake, hold at a standstill to reverse |
| `A` `D` or `Left` `Right` | Steer |
| `Space` | Handbrake |
| `R` | Reset to the start |
| `F` | Unflip the car |
| `V` | Switch to the next car |
| `T` | Show or hide the telemetry panels |

## Documentation

Everything else lives in the [Vehicle Physics documentation](https://doc.photonengine.com/fusion-web/v3/game-samples/vehicle-physics/overview).

- [Getting Started](https://doc.photonengine.com/fusion-web/v3/game-samples/vehicle-physics/getting-started) covers the setup, the App ID, the controls and testing with more players
- [Architecture](https://doc.photonengine.com/fusion-web/v3/game-samples/vehicle-physics/architecture) walks through the project structure, the car prefabs, the frame loop and the multiplayer code
- [Physics](https://doc.photonengine.com/fusion-web/v3/game-samples/vehicle-physics/physics) explains how a car is simulated and lists every setting

## License

The sample is available under the [Photon Sample License](LICENSE.md). See [LICENSE-Assets.md](LICENSE-Assets.md) for the assets owned by Exit Games and [ThirdPartyAssets.md](ThirdPartyAssets.md) for the third party assets and code.

Looking for something else? Browse the other [Photon samples](https://www.photonengine.com/samples).
