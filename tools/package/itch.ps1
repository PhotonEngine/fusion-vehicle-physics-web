# The itch.io HTML5 package: builds the page, copies what it loads into
# dist/fusion-web-vehicles-rust/ and zips that as dist/fusion-web-vehicles-rust.zip, index.html at the zip's root. Run from anywhere:
#   pwsh tools/package/itch.ps1
# PowerShell 7 and .NET's zip, no Python package or 7-Zip needed. Each run
# replaces the last one's output.
$ErrorActionPreference = 'Stop'
$root = Resolve-Path (Join-Path $PSScriptRoot '..\..')
Set-Location $root

npm ci --prefix web
if ($LASTEXITCODE) { throw "npm ci failed ($LASTEXITCODE)" }
cargo build --manifest-path sim/Cargo.toml --release --target wasm32-unknown-unknown
if ($LASTEXITCODE) { throw "cargo build failed ($LASTEXITCODE)" }
wasm-bindgen --target web --out-dir web/pkg sim/target/wasm32-unknown-unknown/release/sim.wasm
if ($LASTEXITCODE) { throw "wasm-bindgen failed ($LASTEXITCODE)" }

# What the page loads, relative to web/: the page; its modules (three.js and three.core.js, the prefabs, net.js,
# sound.js) and the track; the GLTFLoader and the two addons it imports; the physics module; the Fusion Web modules
# of the import map and the ones they import, with Fusion's WASM; every car sound. Not the typings, source maps,
# READMEs, package files, or Fusion's dev and bundler builds.
$files = @(
  'index.html', '*.js', '*.glb',
  'addons/loaders/GLTFLoader.js', 'addons/utils/BufferGeometryUtils.js', 'addons/utils/SkeletonUtils.js',
  'pkg/sim.js', 'pkg/sim_bg.wasm',
  'node_modules/@photonengine/fusion-web/dist/*.js', 'node_modules/@photonengine/fusion-web/dist/frame/*.js',
  'node_modules/@photonengine/fusion-core/dist/index.js', 'node_modules/@photonengine/fusion-core/dist/integration.js',
  'node_modules/@photonengine/fusion-core/dist/fusioncore.wasm',
  'node_modules/@photonengine/realtime-core/dist/index.js',
  'audio/vehicle/*.*', 'audio/vehicle/*/*.*'
)
# The car models the prefabs name (model: 'cars/....glb'); the pack's other cars are not drawn, so they stay out.
$files += Select-String -Path web/*.js -Pattern "'(cars/[^']+\.glb)'" -AllMatches |
  ForEach-Object { $_.Matches.Groups[1].Value } | Sort-Object -Unique

$stage = Join-Path $root 'dist/fusion-web-vehicles-rust'
$zip = Join-Path $root 'dist/fusion-web-vehicles-rust.zip'
if (Test-Path $stage) { Remove-Item -Recurse -Force $stage }
if (Test-Path $zip) { Remove-Item -Force $zip }
foreach ($pattern in $files) {
  $found = @(Get-ChildItem -Path (Join-Path 'web' $pattern) -File)
  if (-not $found) { throw "web/$pattern matches no file" }
  foreach ($file in $found) {
    $to = Join-Path $stage ([IO.Path]::GetRelativePath((Join-Path $root 'web'), $file.FullName))
    New-Item -ItemType Directory -Force (Split-Path $to) | Out-Null
    Copy-Item $file.FullName $to
  }
}
foreach ($name in 'LICENSE.md', 'LICENSE-Assets.md', 'ThirdPartyAssets.md') {
  Copy-Item (Join-Path $root $name) $stage
}

# .NET writes the entries with forward slashes, as itch's servers need.
Add-Type -AssemblyName System.IO.Compression.FileSystem
[IO.Compression.ZipFile]::CreateFromDirectory($stage, $zip, [IO.Compression.CompressionLevel]::Optimal, $false)
$count = @(Get-ChildItem -Recurse -File $stage).Count
$unpacked = (Get-ChildItem -Recurse -File $stage | Measure-Object Length -Sum).Sum
[string]::Format([cultureinfo]::InvariantCulture, '{0}: {1} files, {2:N2} MB unpacked, {3:N2} MB zipped', $zip, $count,
  ($unpacked / 1MB), ((Get-Item $zip).Length / 1MB))
