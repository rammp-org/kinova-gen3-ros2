# Vendored web assets

Third-party files served by the panel so the page loads with no internet.
Regenerate with `kinova_gen3_panel/scripts/vendor_web.sh` (pinned versions).
Do not edit these files by hand. `fonts/fonts.css` is the only file written
here, not fetched.

| Dir | Source | Version | License |
| --- | --- | --- | --- |
| `three/` | npm `three` (`build/three.module.js`, `examples/jsm/` OrbitControls, CSS2DRenderer, STLLoader, ColladaLoader, TGALoader, GLTFLoader, utils/BufferGeometryUtils) | 0.170.0 | MIT (`three/LICENSE`) |
| `urdf-loader/` | npm `urdf-loader` (`src/URDFLoader.js`, `src/URDFClasses.js`) | 0.12.7 | Apache-2.0 (`urdf-loader/LICENSE`, from the v0.12.7 tag of gkjohnson/urdf-loaders; the npm tarball has none) |
| `ax/` | alex-style-guide `web/{tokens.css, ax-fx.js, ax-charts.js, ax-three.js}` | commit d1f744f | MIT (`ax/LICENSE`) |
| `fonts/` | alex-style-guide `fonts/*.ttf` (Roboto 400/500/700, Roboto Condensed 500/700, Roboto Mono 400/500) | commit d1f744f | SIL OFL 1.1 (`fonts/OFL.txt`) |

Notes:

- three 0.170.0 ships a single `three.module.js` (no `three.core.js` split yet).
- urdf-loader imports `three/examples/jsm/loaders/...`, and ax-three.js imports
  `three/addons/...`. Both prefixes map to `three/examples/jsm/` in the page's
  import map.
- `ax/tokens.css` has a Google Fonts link only inside a comment; `fonts/fonts.css`
  replaces it.
