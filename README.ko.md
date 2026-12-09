<!-- ur-header:start -->
<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-dark.png">
    <img src="https://raw.githubusercontent.com/unicorn-racing/.github/main/profile/assets/logo-light.png" alt="UNICORN Racing" width="150">
  </picture>
</p>

<h1 align="center">sim-assets</h1>

<p align="center"><b>The car, its sensors and the lab hall as USD, for UR-Isaac</b></p>

<p align="center">
  <img alt="license: MIT" src="https://img.shields.io/badge/license-MIT-2ED47A?style=flat-square">
  <img alt="format: USD · UsdPreviewSurface" src="https://img.shields.io/badge/format-USD%20·%20UsdPreviewSurface-6E8BFF?style=flat-square">
  <img alt="size: 61 MB · 15.5 MB packed" src="https://img.shields.io/badge/size-61%20MB%20·%2015.5%20MB%20packed-9FB0D6?style=flat-square">
  <img alt="version: 0.1.1-beta" src="https://img.shields.io/badge/version-0.1.1--beta-6E8BFF?style=flat-square">
</p>

<p align="center"><a href="README.md">English</a> · <b>한국어</b></p>

<p align="center"><sub><a href="https://github.com/unicorn-racing/racestack">racestack</a> · <a href="https://github.com/unicorn-racing/pitwall">pitwall</a> · <a href="https://github.com/unicorn-racing/lidar2d-slam">lidar2d-slam</a> · <a href="https://github.com/unicorn-racing/ur-isaac">ur-isaac</a> · <b>sim-assets</b> · <a href="https://github.com/unicorn-racing/sim2real">sim2real</a> · <a href="https://github.com/unicorn-racing/docs">docs</a></sub></p>

<p align="center">
  <img src="docs/img/assets.gif" alt="hall twin, textures and the car in the simulator" width="100%">
</p>

<table>
<tr>
<td width="33%" valign="top">

**🚗 Car**<br>
UNICORN_5 assembly: chassis, tire material, Mid-360, camera and NUC, referenced by relative paths.

</td>
<td width="33%" valign="top">

**🏛️ Hall v2**<br>
The lab hall from a lidar map and phone video: walls, floor, curtains, objects, baked textures.

</td>
<td width="33%" valign="top">

**📦 One archive**<br>
<code>ur-isaac fetch-assets</code> fetches, checks and unpacks a single release archive.

</td>
</tr>
</table>

<!-- ur-header:end -->


`sim`(unicorn-racing 조직의 시뮬레이터 저장소)이 쓰는 큰 파일(코드가 아닌 것)을 모은 저장소다. 버전 0.1.1-beta.

| 폴더 | 내용 | 크기 |
|---|---|---|
| `car/vehicles/UNICORN/UNICORN_5.usd` | 차 조립 USD: 차대 + Mid-360 + 카메라 + NUC (아래 파일을 상대 경로로 참조) | 4 KB |
| `car/chassis/SRX/SRC_dw.usd`, `SRC_simple.usd` | 차대 (더블 위시본, 가벼운 슬라이더 차대) | 11 MB, 1.9 MB |
| `car/materials/tire_compliant.usd` | 타이어 물리 재질 | 1 KB |
| `car/devices/{cam,mid360,nuc}/*.usd` | 카메라, Mid-360, NUC 외형 (제조사 공개 CAD, `NOTICE.md`) | 15 MB |
| `car/devices/detection_box/` | RoboRacer detection box (130 × 126.5 × 205 mm, 팀 로고; 우리 것, MIT). 아직 `UNICORN_5.usd`가 참조하지 않음 | 0.6 MB |
| `car/devices/mid360/patterns/mid360-real-centr.csv` | Mid-360 스캔 패턴 (Livox, MIT; `LICENSE.livox`, `tools/make_mid360_pattern.py`) | 25 MB |
| `hall_v2/hall_v2_flat.usda` | 실험 홀의 디지털 트윈 v2 (Z 위, m 단위, UsdPreviewSurface, 커튼 닫힘). 좌표는 홀 바닥 좌표계 F (z = 0이 바닥) | 2.2 MB |
| `hall_v2/textures/` | 벽, 바닥, 커튼, 천장, 스크린 텍스처 (영상에서 뽑은 평면 패치 + 손으로 만든 무늬) | 4.6 MB (물체 포함) |
| `hall_v2/assets/<물체>/` | 문, 화이트보드, 둥근 탁자, 소화기, 조명, 스크린 케이스, 무대 계단 USD + 텍스처 + 레이 캐스트용 삼각형(`*_tris.npz`) | |
| `hall_v2/hall_v2_flat_raycast.npz` | 홀 메시의 삼각형과 부품 이름 (트랙 배치를 검사할 때 CPU로 씀) | 0.2 MB |
| `hall_v2/hall_v2_layout.json` | 홀의 치수와 물체 배치 (트랙 배치 도구가 방 좌표계를 읽음) | 0.4 MB |
| `room_i104/room_i104_flat.usda` | 연구실 I104호 트윈 (12.6 × 29.1 m, L자, 천장 4.54 m). 벽·바닥·기둥은 라이다 지도에서, 바닥 텍스처는 bag 카메라 프레임에서, 가구는 종류별 단순 모델 | |
| `room_i104/room_i104_spec.json`, `room_i104_objects.json` | 방의 벽·기둥·문 치수, 물체 목록(종류, 중심, 크기, 덕트 중심선) | |
| `car/chassis/carbon/` | 카본 플레이트 차 (관절 차 11 몸체; 메시와 텍스처는 우리 부품 사진에서) | 8.6 MB |

모두 합쳐 약 70 MB(에셋 파일 약 130개; room_i104와 카본 차를 더하기 전 0.1.1-beta는 61 MB, 84개, 릴리스 묶음 `tar.zst` 15.5 MB)다. git LFS 없이 일반 git으로 둔다.

차의 설정(치수, 구동기, 센서 장착)은 `sim`의 `ur_isaac/vehicles/`에 있고, USD는 `ur_isaac.paths.car_usd()`로 이 묶음에서 찾는다.
덕트 트랙은 코드가 메시를 만들고(`sim`의 `ur_isaac/worlds/duct/`), 덕트 천 무늬 두 장도 코드와 함께 있다.

## 설치와 사용

시뮬레이터를 불러오는 도구(`tools/people/`, `tools/room_i104/`, `tools/carbon/`)는 UR-Isaac(저장소 `ur-isaac`, 옛 `sim`) **0.2.0 이상**이 필요하다(`import ur_isaac`).

### 에이전트로

코딩 에이전트(Claude Code, Codex, Gemini CLI …)에 이것을 붙여 넣는다.

```text
https://github.com/unicorn-racing/sim-assets를 받아 README.ko.md를 읽어라.
"설치와 사용 → 직접"대로 이 컴퓨터에 에셋을 받아라
(ur-isaac fetch-assets, 곧 sim/scripts/fetch_assets.sh).
그다음 묶음의 체크섬과 MANIFEST.sha256의 파일마다 확인이 통과했는지 보고,
에셋을 어디에 풀었는지 알려 줘.
릴리스 묶음이 어디 있는지 모르면 나에게 물어라.
```

에이전트는 릴리스 묶음이 있는 폴더로 `ur-isaac fetch-assets`를 돌린다.
묶음의 체크섬 확인과 파일마다의 `MANIFEST.sha256` 확인이 통과했는지,
파일이 `~/.local/share/ur-isaac/assets`(또는 `UR_ISAAC_ASSETS`; UR-Isaac 0.2 전에는 `~/.local/share/racing-sim/assets`, `RACING_SIM_ASSETS`)에 있는지 본다.

### 직접

사용자는 이 저장소를 직접 받지 않고, 릴리스 묶음 하나를 받는다.

```bash
ur-isaac fetch-assets <묶음이 있는 폴더 또는 host:폴더>     # = sim/scripts/fetch_assets.sh
```

`sim-assets-0.1.1-beta.tar.zst`와 `.sha256`을 복사하고, 묶음의 체크섬을 확인하고, `~/.local/share/ur-isaac/assets`
(또는 `UR_ISAAC_ASSETS`)에 풀고, 파일마다 `MANIFEST.sha256`을 확인한다.

## 묶음 만들기 (관리자)

```bash
./make_manifest.sh && git commit -am "..."    # 에셋을 바꿨으면
./make_archive.sh dist                         # dist/sim-assets-<VERSION>.tar.zst + .sha256 (HEAD에서 git archive)
```

## 출처

파일마다의 출처는 `PROVENANCE.md`, 제3자 것의 조건은 `NOTICE.md`.

- 차: 조립·차대·타이어 재질 USD는 연구실이 만든 것(차대는 만든 기록이 없어 `PROVENANCE.md`에 "모름"으로 둠), 카메라·Mid-360·NUC
  외형은 제조사 공개 CAD, Mid-360 스캔 패턴은 Livox의 MIT 데이터.
- 홀 v2: 2026-11-11의 라이다 지도에서 Blender로 만든 홀 v1에, 2026-11-23에 찍은 홀 영상에서 뽑은 물체 위치·크기·색을 더했다.
  사람과 책상은 넣지 않았다. 만든 코드는 `sim2real`의 `blender/b2_hall_v2.py`, `blender/hall_v2_assets.py`,
  `scripts/scene/hall_v2_layout.py`. Blender 원본(`.blend`)은 넣지 않았다.
- `hall_v2_layout.json`의 `source` 항목에 있던 연구실 내부 경로는 `<lab-internal>/<파일 이름>`으로 바꿨다.

라이선스: MIT (`LICENSE`), 제3자 것은 `NOTICE.md`.
