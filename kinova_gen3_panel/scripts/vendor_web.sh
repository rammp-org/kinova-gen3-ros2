#!/usr/bin/env bash
# Re-fetch the pinned third-party web assets into web/vendor/ so the panel
# page loads fully offline. Downloads are treated as data: nothing from them
# is executed. Needs git, npm, tar, curl.
set -euo pipefail

THREE_VERSION=0.170.0
URDF_LOADER_VERSION=0.12.7
STYLE_GUIDE_REPO=https://github.com/alexchunlin/alex-style-guide
STYLE_GUIDE_COMMIT=d1f744f

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
vendor="$here/../web/vendor"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT

mkdir -p "$work/npm" "$work/three" "$work/urdf"
(cd "$work/npm" && npm pack --silent "three@$THREE_VERSION" "urdf-loader@$URDF_LOADER_VERSION" >/dev/null)
tar xzf "$work/npm/three-$THREE_VERSION.tgz" -C "$work/three"
tar xzf "$work/npm/urdf-loader-$URDF_LOADER_VERSION.tgz" -C "$work/urdf"
git clone --quiet "$STYLE_GUIDE_REPO" "$work/ax"
git -C "$work/ax" checkout --quiet "$STYLE_GUIDE_COMMIT"

rm -rf "$vendor/three" "$vendor/urdf-loader" "$vendor/ax"
mkdir -p "$vendor/three/build" "$vendor/three/examples/jsm" "$vendor/urdf-loader" "$vendor/ax" "$vendor/fonts"

# three: GLTFLoader is imported dynamically by ax-three.js; ColladaLoader pulls TGALoader,
# GLTFLoader pulls BufferGeometryUtils (relative imports).
cp "$work/three/package/LICENSE" "$vendor/three/LICENSE"
cp "$work/three/package/build/three.module.js" "$vendor/three/build/"
for f in controls/OrbitControls renderers/CSS2DRenderer loaders/STLLoader loaders/ColladaLoader \
  loaders/TGALoader loaders/GLTFLoader utils/BufferGeometryUtils; do
  mkdir -p "$vendor/three/examples/jsm/$(dirname "$f")"
  cp "$work/three/package/examples/jsm/$f.js" "$vendor/three/examples/jsm/$f.js"
done

# urdf-loader: Apache-2.0. The npm tarball ships no LICENSE file, so fetch it from the release tag.
cp "$work/urdf/package/src/URDFLoader.js" "$work/urdf/package/src/URDFClasses.js" "$vendor/urdf-loader/"
curl -fsSL "https://raw.githubusercontent.com/gkjohnson/urdf-loaders/v$URDF_LOADER_VERSION/LICENSE" -o "$vendor/urdf-loader/LICENSE"

# alex-style-guide
cp "$work/ax/LICENSE" "$vendor/ax/LICENSE"
cp "$work/ax/web/"{tokens.css,ax-fx.js,ax-charts.js,ax-three.js} "$vendor/ax/"
cp "$work/ax/fonts/"*.ttf "$work/ax/fonts/OFL.txt" "$vendor/fonts/"

echo "vendored three@$THREE_VERSION urdf-loader@$URDF_LOADER_VERSION alex-style-guide@$STYLE_GUIDE_COMMIT into $vendor"
