# Robot hands

**Live page:** https://rhdmsrb.github.io/robot-hand-portfolio/

20 robot hands in the browser. Turn them with yaw, pitch, roll and per-joint sliders, or have them follow your own hand by camera. Camera video is processed on your device only.

Open `index.html` directly in a browser to run it locally. No server is needed, but three.js and the font load from a CDN, so you do need an internet connection.

## Files

- `retarget.js`: turns the 21 points of a human hand into robot joint angles (damped least squares)
- `data/`: web-sized models and thumbnails built from the URDF and STL files (generated, not edited by hand)
- `data/profile.js`: name and links shown at the top of the page
- `data/hand_landmarker.js`: MediaPipe hand model (Google, Apache 2.0), loaded only when the camera is turned on
- `vendor/mediapipe/`: MediaPipe runtime 0.10.21 (Google, Apache 2.0), used on a web server. When the file is opened directly it comes from a CDN
- `build/convert.mjs`: converts URDF and STL files to `data/*.js`
- `build/tune.json`: per-hand orientation and grip settings, and the joint zero offsets (`ref`) missing from the Orcahand V1 URDF
- `build/compare.cjs`: measures fingertip error, pinch gaps and the smallest reachable gap, and writes `data/compare.js` (`npm run compare`)
- `build/physics/`: MuJoCo grasp test. `export.cjs` writes the hands and motions, `grasp.py` runs the trials, `pack.cjs` writes `data/grasp.js` and the replays in `data/grasp/`
- `build/check-retarget.cjs`: runs the example motion on every hand and prints fingertip error and solve time
- `build/figs.mjs`, `build/thumbs.mjs`: render the images with an installed Chrome

## Rebuild

The original URDF and STL files are not in this repository. Put them in one folder and set `HANDS_SRC` to it:

```sh
cd build
npm install
HANDS_SRC=/path/to/hands npm run build
npm run thumbs
```

## Grasp test

Runs from the files in this repository, no original URDFs needed. The full test takes about 6 minutes on 10 cores.

```sh
cd build/physics
python3 -m venv venv && venv/bin/pip install mujoco numpy
node export.cjs in
venv/bin/python grasp.py in out.json            # add --open for the control, or --friction / --force to vary
node pack.cjs out.json
```

## Licenses

The robot models and MediaPipe keep their owners' licenses. Sources and full texts are in [THIRD_PARTY.md](THIRD_PARTY.md) and `licenses/`.
