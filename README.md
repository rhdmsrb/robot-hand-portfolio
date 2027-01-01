# Robot hands

**Live page:** https://rhdmsrb.github.io/robot-hand-portfolio/

[![One human hand, 20 robot hands: five of the robot hand models side by side](data/preview.jpg)](https://rhdmsrb.github.io/robot-hand-portfolio/)

20 robot hands in the browser. Turn them with yaw, pitch, roll and per-joint sliders, or have them follow your own hand by camera. On one of them, ROHand, only the thumb base can move. Camera video is processed on your device only.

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

The original URDF and STL files are not in this repository. Put them in one folder, one subfolder per hand, and set `HANDS_SRC` to it. The folder also needs a `SOURCES.md` with one table row per hand (id, name, URDF path, licence), because `convert.mjs` reads the list from there:

```sh
cd build
npm install
HANDS_SRC=/path/to/hands npm run build
npm run thumbs
```

## Grasp test

Compares three ways to close: the copied motion, closing by feel (class `Touch` in `grasp.py`), and closing by feel with up to three more tries when the object is lost while closing (class `Regrasp`). Runs from the files in this repository, no original URDFs needed. The full test takes about an hour on 10 cores.

```sh
cd build/physics
python3 -m venv venv && venv/bin/pip install mujoco numpy
node export.cjs in
venv/bin/python grasp.py in out-copied.json          # --open for the control, --friction / --force to vary
venv/bin/python grasp.py in out-feel.json --touch    # takes settings too, such as --touch '{"delay":3,"feel":0.3}'
venv/bin/python grasp.py in out-regrasp.json --regrasp
venv/bin/python grasp.py in out-replays.json --replays out-copied.json out-feel.json out-regrasp.json
node pack.cjs out-copied.json out-feel.json out-regrasp.json out-replays.json
```

Two checks show what the retry itself adds. They use the same rule without the move to where the object was last felt:

```sh
venv/bin/python grasp.py in out-spot.json --regrasp '{"side":0,"clear":0,"reach":0}'   # close again on the same spot
venv/bin/python grasp.py in out-place.json --regrasp '{"side":0}'                      # back off and reopen, no sideways move
```

Averaged over the 19 hands, closing once by feel holds 64%, closing again on the same spot 65%, reopening without the sideways move 66% and the full regrasp 73%. All of these use touch to notice the loss. A retry with no touch at all was not tested. Results per hand are in `build/physics/checks.json`, next to the copying error on the grasp motions that `export.cjs` prints.

Both controllers were tuned on wuji_wujihandv2, ethz_orcahandv2, sharpa_wave, ruiyan_ryh2, wonik_allegrov5plus and brainco_revo2 (first 3 motions). The other 13 hands were run after the settings were fixed.

A try fails when the object moves more than 3 cm from where closing left it. Until 26 December 2026 it also failed when the object moved more than 6 cm while the hand closed. That counted objects as lost that were still in the hand, so older numbers are lower and favour closing by feel.

## Licenses

The robot models and MediaPipe keep their owners' licenses. Sources and full texts are in [THIRD_PARTY.md](THIRD_PARTY.md) and `licenses/`.
