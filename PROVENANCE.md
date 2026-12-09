# 에셋 출처 (PROVENANCE)

2026-11-24 확인. 근거는 연구실 원래 저장소의 git 이력(커밋 번호), USD 메타데이터와 prim 이름, STEP 머리말, 만든 스크립트,
제조사 공개 파일과의 바이트·메시 비교다. 근거가 없는 것은 "모름"으로 두고 무엇을 봤는지 적었다. 라이선스 조건은 `NOTICE.md`.

분류: **우리가 만듦**(스크립트 또는 손으로) / **우리 사진·영상** / **공개 CAD·데이터**(제조사·공개 저장소에서 받음) / **모름**.

## car/ (차와 센서)

| 파일 | 무엇 | 분류 | 출처와 근거 |
|---|---|---|---|
| `car/vehicles/UNICORN/UNICORN_5.usd` | 조립 레이어(4 KB): 차대 + Mid-360 + 카메라 + NUC를 참조, 메시 없음 | 우리가 만듦 | Isaac Sim에서 만든 레이어(`omni_layer.authoring_layer = ./UNICORN_4.usd`). 원래 저장소 커밋 0db8876 (2026-11-12) |
| `car/chassis/SRX/SRC_dw.usd` | 차대(Serpent SRX8 계열 1/10 차, 더블 위시본): 몸체, 팔, 쇼크·스프링, 너클, 바퀴(원기둥 메시 + 원기둥 충돌체), 관절, 질량. 배터리·전장은 상자 하나(0.28 × 0.11 × 0.055 m), VESC·모터·서보·배터리 메시는 따로 없음 | 우리가 만듦 (사용자가 직접 만듦, MIT) | 사용자 확인(2026-11-24: "SRC_dw와 SRC_simple는 내가 직접 만든거야"). 그 전에 본 근거: prim 이름이 손으로 친 것이고 오타가 연구실의 다른 차대와 같다(`lear_upper_arm`, `rl_nuckle`). 메타데이터에 만든 도구·작성자·경로 없음. 원래 저장소 9d285a3 (2026-05-29, 메시지 ".")에 처음 나옴, 만든 스크립트 없음. 공개 SRX8 CAD는 찾지 못함(GrabCAD, Serpent). 재질 이름 `Shark`, `Star_Dust`, `Spring_Wood`는 색 이름 사전의 이름 |
| `car/chassis/SRX/SRC_simple.usd` | 가벼운 차대(11 몸체, 슬라이더 서스펜션), 같은 부품 메시 | 우리가 만듦 (사용자가 직접 만듦, MIT) | 사용자 확인(2026-11-24). SRC_dw와 같은 부품 메시. 연구실의 2026-05-04 백업(`.usd_backups/20260504-2025/`)에서 복사(원래 저장소 2981694) |
| `car/materials/tire_compliant.usd` | 타이어 물리 재질(마찰 1, compliant contact) | 우리가 만듦 | 원래 저장소의 `scripts/build_tire_material.py` (9d285a3) |
| `car/devices/cam/SG2_AR0233C_5200_G2A_H100F1A.usd` | 카메라 외형 | 공개 CAD (제조사) | SENSING Technology 공개 USD(github.com/SENSING-Technology/nvidia-omniverse `Camera Models/SG2-AR0233C-5200-G2A-H100F1A.usd`). 그 파일의 메시 10개 점 수 합 128,400 = 우리 메시 하나의 점 수, 재질 `Looks/body`, `fakra` 같음 |
| `car/devices/mid360/Mid360.usd` | Livox Mid-360 외형 | 공개 CAD (제조사) | Livox 다운로드 "Mid-360 3D Model"(STEP, 2023-01-10). 받은 파일이 원래 저장소 a2d535c의 `mid-360-asm.stp`와 바이트까지 같음(sha1 1cc217e3…). STEP → OBJ(ImageToStl.com) → USD, 점 87,938개와 재질 mat0–mat3가 그 OBJ와 같음 |
| `car/devices/nuc/NUC14PRO_slim.usd` | ASUS NUC 14 Pro slim 외형 | 공개 CAD (제조사) | ASUS `NUC14RVK_SYS_Chassis_STEP.zip`의 `NUC14RVK (PRO) chassis external.stp`가 원래 저장소의 `NUC14PRO_slim.stp`와 바이트까지 같음(sha1 730e74a9…). STEP → OBJ(ImageToStl) → USD, 점 164,559개가 OBJ와 같음. 원래 저장소 a2d535c (2026-04-14) |
| `car/devices/detection_box/detection_box.usd` | RoboRacer detection box 외형: 130 × 126.5 × 205 mm 상자(단위 mm, metersPerUnit 0.001), 면마다 팀 로고(`Logo7` 부분 집합)와 흰 면(`White`), 충돌 Cube 하나. 다른 차의 라이다가 이 차를 잡도록 뒷바퀴 축 위에 얹는 상자(RoboRacer 규칙: 바닥 위 10–30 cm의 모든 높이에서 12 × 12 cm 이상) | 우리가 만듦 (MIT) | 연구실 Isaac 프로젝트 `HMCLab_Isaac` `hmclab_isaac/robots/devices/detection_box/detection_box.usd`, 커밋 9d285a3 (2026-05-29), 바이트까지 같은 사본. 같은 폴더의 `detection_box2.usd`는 metersPerUnit 1.0인데 좌표가 mm라 130 m 상자가 되므로 넣지 않았다. 차에 다는 자리(뒷바퀴 축 위, base_link 기준 z 0.066–0.266 m)는 racing-isaac-sim 2026-11-29 기록 |
| `car/devices/detection_box/logo7.png` | 위 상자의 로고 텍스처(5670 × 4422 RGBA): UNICORN Racing 팀 로고 | 우리 것 (팀 로고) | 같은 폴더, 같은 커밋 9d285a3. 상자 USD가 `./logo7.png`로 가리킨다 |
| `car/devices/mid360/patterns/mid360-real-centr.csv` | Mid-360 스캔 패턴 80만 광선 | 공개 데이터 (Livox, MIT) | Livox-SDK/livox_laser_simulation `scan_mode/mid360.csv`(sha256 aa1fc08b…)의 방위각 − 180°. `tools/make_mid360_pattern.py`가 바이트까지 같은 파일을 만든다. 같은 파일이 github.com/fratopa/Mid360_simulation_plugin에 라이선스 없이 있고, 원래 저장소의 첫 커밋(50e2d80)이 그쪽에서 가져왔다 |
| `car/devices/mid360/patterns/LICENSE.livox` | 위 데이터의 MIT 라이선스 전문 | 공개 | github.com/Livox-SDK/livox_laser_simulation `LICENSE` |

| `car/chassis/carbon/carbon.usda`, `carbon_visuals.usda`, `textures/` | 카본 플레이트 차(2026-11-25): 관절 차 11 몸체, 메시, 절차 텍스처 | 우리가 만듦 + 우리 사진 | `tools/carbon/`의 스크립트로 만듦. 모양과 크기는 사용자가 찍은 부품 사진(무게, 자)에서 뽑음(사진은 저장소에 넣지 않음). 텍스처는 절차 생성(카본 능직, 가공 면, 모터 줄무늬). 제조사 CAD를 쓰지 않음(Traxxas Slash 4x4 부품의 모양은 우리 사진에서 잰 윗면 외곽). USD customData `licence = own work` |
| `tools/carbon/parts/*.png`, `plate_outline.json`, `plate_features.json`, `parts/*.json` | 부품 사진의 조각과 외곽 | 우리 사진 | 사용자 사진(2026-11-25)을 자른 것. 사람·얼굴·위치 정보 없음 |

차에 Hokuyo 2D 라이다 메시는 없다(레이 캐스트 센서만). Orin, 배터리, VESC 메시도 이 묶음에 없다.

## hall_v2/ (홀 트윈 v2)

45개 PNG는 모두 연구실 결과 폴더(2026-11-23 홀 v2)의 것과 바이트까지 같고, `sim2real`의 파이프라인이 만들었다. 내려받은 텍스처는
없다(Poly Haven, ambientCG 등 URL이 스크립트에 없고, `hall_v2_assets.py`에 "SimReady / free assets were not searched").

| 파일 | 분류 | 근거 |
|---|---|---|
| `hall_v2/textures/wall_elevation*`, `curtain_fabric_*`, `ceiling_board_*`, `assets/door_*/textures/door_leaf_*`, `assets/*/textures/wood_veneer_*` | 우리 영상 | 2026-11-23에 찍은 홀 영상의 프레임을 펴고 조명을 뺀 조각. `sim2real`의 `scripts/scene/hall_textures_from_frames.py`, `hall_v2_wall_elevation.py`, `blender/b2_hall_v2.py`(`PHOTO_MAP`). 사람·얼굴·글자 없음 |
| `hall_v2/textures/floor_boards_*`, `assets/stage_steps/textures/floor_boards_*` | 우리 영상 + 스크립트 | 결은 영상에서, 판 배치는 `hall_v2_floor_planks.py`가 절차적으로 |
| `hall_v2/textures/screen_white_*`, `light_lens_*`, `unidentified_grey_*` | 우리가 만듦 (절차적) | `b2_hall_v2.py`의 `MATS` + FFT 잡음 (Blender `bpy`로 저장) |
| `hall_v2/hall_v2_flat.usda`, `hall_v2/assets/*/*.usda` | 우리가 만듦 | Blender 5.2.4에서 `b2_hall_v2.py`, `hall_v2_assets.py`. 모양은 2026-11-11 라이다 지도와 영상. USD customData `licence = "own work"` |
| `hall_v2/assets/*/*_tris.npz`, `hall_v2/hall_v2_flat_raycast.npz` | 우리가 만듦 | `hall_v2_assets.py`, `b2_hall_v2.py`가 쓴 삼각형 |
| `hall_v2/hall_v2_layout.json`, `hall_v2/assets/assets.json` | 우리가 만듦 | `scripts/scene/hall_v2_layout.py` (연구실 내부 경로는 `<lab-internal>/<이름>`으로 바꿈) |

## room_i104/ (연구실 I104호 트윈, 2026-11-26)

내려받은 것은 없다. 모양은 2026-11-26 I104호를 걸으며 만든 MID-360 지도(데이터셋의 bag에서 만든 pcd, 20 mm)에서,
물체의 종류는 같은 bag의 카메라 프레임을 눈으로 보고 정했다. 바닥 텍스처는 bag 프레임의 바닥 조각(사람 없는 부분만)에서, 나머지 텍스처는 스크립트가 만든 무늬다. 실차 원본 데이터, 경로, 사람 이름은 넣지 않았다.

| 파일 | 분류 | 근거 |
|---|---|---|
| `room_i104/room_i104_flat.usda` | 우리가 만듦 | Blender 5.2.4에서 `tools/room_i104/build_room.py`(바닥, 벽, 기둥, 문, 천장 판, 형광등). 치수는 `room_i104_spec.json`. USD customLayerData `licence = "own work (MIT, ...)"` |
| `room_i104/objects/*/*.usda` | 우리가 만듦 | `tools/room_i104/build_objects.py`: 종류별 단순 모델(책상 줄, 캐비닛, 선반, 상자 더미, 덕트 롤, 바닥 덕트), 크기·위치는 지도에 맞춘 값(`room_i104_objects.json`) |
| `room_i104/room_i104_spec.json`, `room_i104/room_i104_objects.json` | 우리가 만듦 | `sim2real`의 `scripts/room/room_frame.py`, `room_shell.py`, `room_objects.py`, `room_objects_fit.py`, 손으로 쓴 목록 `scripts/room/rooms/i104_walls.json`, `i104_objects.json` |
| `room_i104/textures/floor_photo_*.png`, `tools/room_i104/textures/floor_photo_*.png` | 우리 영상 | 같은 bag의 카메라 프레임에서 바닥만 보이는 조각 5개(`tools/room_i104/floor_photo.json`)를 조명을 빼고 이어 붙인 4 m 타일. `sim2real`의 `scripts/room/floor_texture.py`, `scripts/room/rooms/i104_floor_crops.json`. 사람·글자 없음 |
| 그 밖의 `room_i104/textures/*.png`, `room_i104/objects/textures/*.png`, `tools/room_i104/textures/*.png` | 우리가 만듦 (절차적) | `tools/room_i104/make_textures.py`(numpy 잡음, 줄무늬). 색은 프레임을 보고 어림한 값(회색 카드 없음) |

## 그 밖

| 파일 | 분류 | 근거 |
|---|---|---|
| `tools/make_mid360_pattern.py`, `tools/room_i104/*.py`, `make_manifest.sh`, `make_archive.sh`, `README.md`, `NOTICE.md`, `PROVENANCE.md`, `MANIFEST.sha256`, `VERSION` | 우리가 만듦 | 이 저장소 |
