#!/usr/bin/env bash
# Builds the interactive simulation into web/site: the WebAssembly module
# and three.js (from npm, not committed). Serve web/site with any static
# server, e.g. `python3 -m http.server -d web/site`.
set -euo pipefail
cd "$(dirname "$0")"
cargo build --release --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/release/robot_manipulation_web.wasm site/
THREE=0.170.0
if [ ! -f site/vendor/three/three.module.min.js ] || [ ! -f site/vendor/three/GTAOPass.js ]; then
  tmp=$(mktemp -d)
  (cd "$tmp" && npm init -y >/dev/null && npm install --silent "three@$THREE")
  mkdir -p site/vendor/three
  cp "$tmp/node_modules/three/build/three.module.min.js" site/vendor/three/
  cp "$tmp/node_modules/three/examples/jsm/controls/OrbitControls.js" site/vendor/three/
  cp "$tmp/node_modules/three/examples/jsm/controls/TransformControls.js" site/vendor/three/
  cp "$tmp/node_modules/three/examples/jsm/environments/RoomEnvironment.js" site/vendor/three/
  # the Panda's visual meshes (site/panda_visual.glb) are meshopt-compressed
  sed "s#'../utils/BufferGeometryUtils.js'#'./BufferGeometryUtils.js'#" \
    "$tmp/node_modules/three/examples/jsm/loaders/GLTFLoader.js" > site/vendor/three/GLTFLoader.js
  cp "$tmp/node_modules/three/examples/jsm/utils/BufferGeometryUtils.js" site/vendor/three/
  cp "$tmp/node_modules/three/examples/jsm/libs/meshopt_decoder.module.js" site/vendor/three/
  # ambient occlusion: the passes and their shaders, flattened into one folder
  for f in postprocessing/EffectComposer postprocessing/RenderPass postprocessing/GTAOPass \
    postprocessing/OutputPass postprocessing/Pass postprocessing/ShaderPass postprocessing/MaskPass \
    shaders/CopyShader shaders/GTAOShader shaders/PoissonDenoiseShader shaders/OutputShader math/SimplexNoise; do
    sed -e "s#'\.\./shaders/#'./#g" -e "s#'\.\./math/#'./#g" \
      "$tmp/node_modules/three/examples/jsm/$f.js" > "site/vendor/three/$(basename "$f").js"
  done
  cp "$tmp/node_modules/three/LICENSE" site/vendor/three/
  rm -rf "$tmp"
fi
echo "built web/site"
