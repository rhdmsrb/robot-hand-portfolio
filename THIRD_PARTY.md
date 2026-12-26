# Third-party material

This repository contains material from other makers and research teams. All rights stay with their owners, under the licenses below.

## Robot hand models (`data/*.js`, `data/thumbs`, `data/figs`)

The URDFs and meshes were downloaded from https://allhandsup.org/hands_urdf/ on 2026-12-13. The files here are **modified**: each hand's URDF and visual meshes were simplified to about a quarter of the triangles, given muted colors, turned upright and packed into one file. Collision meshes are left out. For Orcahand V1, the joint limits were also corrected with the `ref` offsets from the maker's MJCF file (see `build/tune.json`). Names and trademarks belong to their owners, who have not endorsed this project.

| Hand | Maker | Maker's source | License | Text |
|---|---|---|---|---|
| Agibot Omnihand Pro | AgibotTech | https://github.com/AgibotTech/agilink_omnihand_pro_description | Apache-2.0 (maker's package.xml); listed as Mulan PSL v2 by the download source | [Apache-2.0.txt](licenses/Apache-2.0.txt) |
| Wonik Allegro V5 Plus | Wonik Robotics | https://github.com/Wonikrobotics-git/allegro_hand_ros2_v5 | BSD-2-Clause | [wonik_allegrov5plus.txt](licenses/wonik_allegrov5plus.txt) |
| Brainco Revo2 | BrainCo | https://github.com/BrainCoTech/revo2_description | Apache-2.0 | [brainco_revo2.txt](licenses/brainco_revo2.txt) |
| Inspire RH56F1 | Inspire Robots | no maker repository found | MIT, as stated by the download source | [inspire_rh56f1.txt](licenses/inspire_rh56f1.txt) (standard text) |
| CMU LEAP Hand V1 | Ananye Agarwal et al. | https://github.com/leap-hand/LEAP_Hand_Sim | MIT | [cmu_leaphandv1.txt](licenses/cmu_leaphandv1.txt) |
| Linkerbot L20 | Linker Bot | https://github.com/linker-bot/linkerhand-urdf | Apache-2.0 | [linkerbot_l20.txt](licenses/linkerbot_l20.txt) |
| OYMotion ROHand | OYMotion | https://github.com/oymotion/rohand_urdf_ros2 | MIT | [oymotion_rohand.txt](licenses/oymotion_rohand.txt) |
| ETH Zurich Orcahand V1, V2 | ORCA Hand authors (ETH SRL) | https://github.com/orcahand/orcahand_description | MIT | [ethz_orcahand.txt](licenses/ethz_orcahand.txt) |
| Psyonic Ability Hand | Psyonic | https://github.com/psyonicinc/ability-hand-api | MIT | [psyonic_abilityhand.txt](licenses/psyonic_abilityhand.txt) |
| Robotis HX5-D20 | ROBOTIS | https://github.com/ROBOTIS-GIT/robotis_hand | Apache-2.0 | [robotis_hx5d20.txt](licenses/robotis_hx5d20.txt) |
| Sharpa Wave | Sharpa Robotics | https://github.com/sharpa-robotics/sharpa-urdf-usd-xml | Apache-2.0 | [sharpa_wave.txt](licenses/sharpa_wave.txt), [sharpa_wave.NOTICE.txt](licenses/sharpa_wave.NOTICE.txt), [Apache-2.0.txt](licenses/Apache-2.0.txt) |
| Wuji Hand V1.1, V2 | Wuji Technology | https://github.com/wuji-technology/wuji-hand-description | MIT | [wuji_wujihand.txt](licenses/wuji_wujihand.txt) |
| Robotera XHAND 1 | Beijing Xingdongjiyuan (Robotera) | https://github.com/roboterax/xhand1 | Apache-2.0 in the downloaded copy; the maker now ships it under MIT | [robotera_xhand1.txt](licenses/robotera_xhand1.txt), [robotera_current_MIT.txt](licenses/robotera_current_MIT.txt) |
| Robotera XHAND 1 Pro | Beijing Xingdongjiyuan (Robotera) | https://github.com/roboterax/xhand1pro | Apache-2.0 in the downloaded copy; the maker now ships it under MIT | [robotera_xhand1pro.txt](licenses/robotera_xhand1pro.txt), [robotera_current_MIT.txt](licenses/robotera_current_MIT.txt) |
| Xynova Flex 2 | Hangzhou Xynova Technology | https://github.com/xynova-tech/Flex2/releases | Apache-2.0 (URDF package) | [Apache-2.0.txt](licenses/Apache-2.0.txt), [xynova_flex2.NOTICE.txt](licenses/xynova_flex2.NOTICE.txt) |
| Xynova Prima 1 | Hangzhou Xynova Technology | https://github.com/xynova-tech/Prima1/releases | Apache-2.0 (URDF package) | [Apache-2.0.txt](licenses/Apache-2.0.txt), [xynova_prima1.NOTICE.txt](licenses/xynova_prima1.NOTICE.txt) |
| Ruiyan RY-H2, RY-H5 | Ruiyan Robots | no maker repository found | MIT, as stated by the download source | [ruiyan_ryh2.txt](licenses/ruiyan_ryh2.txt), [ruiyan_ryh5.txt](licenses/ruiyan_ryh5.txt) (standard text) |

For Inspire RH56F1 and Ruiyan RY-H2 and RY-H5, no license file from the maker was found, so the standard MIT text is included on the strength of the download source's statement. If you own any of this material and want it changed or removed, please open an issue.

## Hand tracking

- `vendor/mediapipe/`: MediaPipe Tasks Vision 0.10.21, Google, Apache-2.0, unmodified. [mediapipe.txt](licenses/mediapipe.txt)
- `data/hand_landmarker.js`: MediaPipe Hand Landmarker model, Google, Apache-2.0, stored as text in a script. [mediapipe.txt](licenses/mediapipe.txt)

## Loaded from a CDN, not stored here

- three.js 0.170, MIT, https://github.com/mrdoob/three.js
- Pretendard, SIL Open Font License 1.1, https://github.com/orioncactus/pretendard
