# room_i104: 연구실 I104호 트윈을 만드는 스크립트

2026-11-26. 방을 걸으며 기록한 bag(MID-360 + 카메라)으로 만든 지도(pcd, 20 mm)에서 시작한다. 벽과 바닥을 먼저 맞추고,
물체는 하나씩 따로 Blender 모델(USD)로 만들어 방 USD가 참조한다. 의자, 모니터 선, 작은 물건은 넣지 않았다.

## 순서

`sim2real` 저장소 뿌리에서(`PY` = cv2, scipy, shapely, networkx가 있는 파이썬, 예: racing-sim 환경), 결과 폴더 `R`:

```bash
# 1. 바닥 맞춤: 바닥 z = 0, 기울기 제거, 바닥 아래 거울 점 지움
$PY scripts/room/room_frame.py --pcd <map.pcd> --traj <traj.pcd> --out $R/frame
# 2. 벽: 벽 목록(rooms/i104_walls.json)의 벽마다 직선, yaw 보정, L자 다각형, 천장 높이
$PY scripts/room/room_shell.py --frame $R/frame --walls scripts/room/rooms/i104_walls.json --out $R/shell
#    -> room_spec.json의 polygon, walls, ceiling_z; 기둥(pillars)과 문(openings)은 off_wall_spans와 높이 그림을 보고 손으로
# 3. 바닥 덕트(낮은 층의 가는 덩어리 -> 중심선)와 물체 후보
$PY scripts/room/room_objects.py --shell $R/shell --spec <sim-assets>/tools/room_i104/room_spec.json --out $R/objects
# 4. 물체 목록(rooms/i104_objects.json: 대강의 상자 + 종류)을 지도에 맞춤 -> objects.json
$PY scripts/room/room_objects_fit.py --shell $R/shell --spec <sim-assets>/tools/room_i104/room_spec.json \
    --list scripts/room/rooms/i104_objects.json --ducts $R/objects/objects_raw.json --out $R/objects
# 5. 바닥 사진 텍스처: 프레임 5초마다 전체 해상도, 바닥만 보이는 조각 -> 조명 빼고 이어 붙인 4 m 타일
$PY scripts/room/bag_frames.py <bag> --out $W/frames_5s_full --every-s 5 --max 60 --scale 1.0
$PY scripts/room/floor_texture.py --frames $W/frames_5s_full --crops scripts/room/rooms/i104_floor_crops.json --out $W/floor_tex
#    -> floor_photo_albedo.png, floor_photo_rough.png를 tools/room_i104/textures/에, floor_texture.json을 floor_photo.json으로
```

`sim-assets` 저장소 뿌리에서(`BL` = Blender 5.2.4):

```bash
python tools/room_i104/make_textures.py                       # 절차적 텍스처 -> tools/room_i104/textures/
cp <R>/objects/objects.json room_i104/room_i104_objects.json   # (source의 경로는 빼고)
cp tools/room_i104/room_spec.json room_i104/room_i104_spec.json
$BL -b --factory-startup -P tools/room_i104/build_objects.py -- room_i104/room_i104_objects.json room_i104
$BL -b --factory-startup -P tools/room_i104/build_room.py -- room_i104 --objects room_i104/room_i104_objects.json
$BL -b --factory-startup -P tools/room_i104/render_room.py -- room_i104/room_i104_flat.usda <render_dir>   # Cycles 확인
```

Isaac에서(`sim` 저장소): `scripts/check_world.py --usd <assets>/room_i104/room_i104_flat.usda --start x,y,yaw --drive v,steer,s
--ref-cloud <R>/shell/room_cloud_aligned.npz --out <dir>`(2D 스캔 대 실제 지도), `scripts/render_world.py`(RTX 그림),
스택과는 `ros2_sim.py --world room_i104 --map <가상 트랙 yaml>`.

## USD 구조

- 바닥 덕트(2026-11-26 지도의 배치)는 기본으로 넣지 않는다: 트랙은 사용자가 원하는 대로 깐다(`--track`). 그 배치가
  필요하면 `build_objects.py ... --ducts`, `build_room.py ... --ducts`.
- 바닥: 사진 타일(위 5번). 절차적 무늬는 `build_room.py --procedural-floor`. 책상 구역의 다른 바닥(무늬 있는 회색 타일,
  프레임 f_040, f_135–f_165)은 아직 구분하지 않았다(경계를 정할 자료가 없음; 아이폰 영상으로).
- `/root/visual`: 바닥, 벽(문 자리 비움, 걸레받이), 기둥 14개(벽 기둥 10, 홀로 선 기둥 2, 안쪽 모서리 기둥 2), 천장 판,
  `objects/<이름>`(물체 USD의 `/<이름>/visual`을 참조, translate + rotateZ), `--ducts`이면 `objects/ducts`(방 좌표 그대로).
- `/root/collision`: 정적 삼각형 메시(purpose guide, CollisionAPI, approximation none): `floor_col`, 벽, 기둥, 물체의
  `/<이름>/collision`(책상은 상판·다리·가림판, 선반은 기둥과 맨 아래 판, 상자는 더미 모양 그대로). 바닥 덕트는
  캡슐 사슬(0.3 m마다, sim의 덕트 트랙과 같은 방식; 삼각형 관이면 차가 튕겨 올라탔다).
- `/root/lights`: 형광등 57개(1.2 × 0.06 m RectLight, 2.4 m 간격, z 3.05 m). 세기는 RTX용 3000(`--tube-intensity`).

## 물체 모델 (build_objects.py)

| 종류 | 모양 | 크기를 정한 것 |
|---|---|---|
| `desk_block` | 책상 줄: 상판(3 cm), 검은 다리, 뒤 가림판, 책상마다 모니터 하나, 줄 가운데를 보고 등을 맞댐 | 상판 높이 = 0.6–0.95 m 점의 봉우리(0.73–0.75 m), 줄 수 = 짧은 변 / 0.8 m |
| `cabinet` | 회색 강철 몸체, 0.9 m 문짝(두 장), 손잡이, 받침 | 높이 = 칸 높이(p90)의 p95, 앞면 = 벽에 붙은 쪽의 반대 |
| `unit` | 흰 닫힌 덩어리 + 검은 띠 (무엇인지 프레임에서 확인 못 함) | 같음 |
| `shelf` | 철제 선반: 1 m 이하 간격 기둥, 판, 판 위 골판지 상자(같은 이름이면 같은 배치) | 판 높이 = 높이 분포의 봉우리; 아래가 가려 안 보였으면 0.4 m 간격 |
| `partition` | 천 칸막이 4 cm + 알루미늄 테 | |
| `boxes` / `clutter` | 0.25 m 격자의 상자 더미(골판지) / 정체 모를 것(의자, 수레, 더미): 차지한 칸만, 높이 하나(어두운 회색) | 격자 칸마다의 높이 |
| `duct_roll` | 세워 둔 알루미늄 덕트 묶음: 속 빈 원기둥, 주름 텍스처 | 고리 칸의 중앙 거리 = 반지름 |
| 바닥 덕트 | 지름 0.22–0.30 m 알루미늄 주름관, 중심선을 Chaikin으로 다듬음, 0.5 m당 주름 16개 | 지도 낮은 층의 골격(Zhang-Suen), 지름 = 점 높이 p97 |

알려진 한계: 남쪽 절반(y < −3 m)은 걸어간 길에서 5 m 넘게 떨어져, 물체의 아래쪽이 책상에 가려 안 보였다(바닥부터 있다고
놓았다). 천장 설비(보, 덕트, 배관)는 평평한 판 하나다. 벽·바닥 색은 프레임을 보고 어림했다(보정 없음).
