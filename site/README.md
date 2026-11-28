# HoloDex project page

Static site published to GitHub Pages by `.github/workflows/pages.yml` (https://verlab.github.io/holodex/).

| Path | |
|---|---|
| `index.html` | landing page: drivable 3D robot, hardware, software, simulations, tutorials, citation |
| `docs.html` | renders the Markdown tutorials of `docs/` and `hardware/upgrade-2026-11/README.md` |
| `assets/viewer.js` | three.js viewer; wheels follow the firmware inverse kinematics, components list drives the camera |
| `assets/holodex.glb` | web copy of `description/holodex_description/meshes/holodex_full.glb` (lighter, no normals) |
| `assets/verlab-logo.png` | VeRLab logo (from the lab's GitHub organisation avatar, white made transparent) |
| `vendor/` | three.js r170 and marked 14 (MIT), served locally so the page has no runtime CDN dependency |
| `build.sh` | assembles `_site/` (site + tutorials + demo media) |

Preview locally:

```bash
bash site/build.sh && python3 -m http.server -d _site 8000   # http://localhost:8000
```

One-time setup on GitHub: *Settings → Pages → Build and deployment → Source: GitHub Actions*.
