# 카본 플레이트 차 (`car/chassis/carbon/carbon.usda`) 만드는 법

2026-11-25. 사용자가 보낸 부품 사진(각 사진에 무게 g, 옆에 자)으로 만든 차다. Traxxas Slash 4x4 구동계·서스펜션 부품을 연구실
카본 플레이트에 얹은 차. 시뮬레이터 쪽 모듈은 `sim`의 `unicorn_sim/vehicles/UNICORN_carbon.py`(`--chassis carbon`).

## 순서

```bash
# 0) 사진 -> 숫자 (sim2real, 결과는 SSD 결과 폴더; 사진은 저장소에 넣지 않는다)
python sim2real/scripts/car/ruler_scale.py <photo> --line ... --sweep 30      # 사진마다 1 mm 눈금으로 px/mm
python sim2real/scripts/car/plate_outline.py img01.jpg --scale 4.186 ...      # 플레이트 외곽, 구멍
python sim2real/scripts/car/plate_features.py img01.jpg ...                   # 포켓, 슬롯, 나사 구멍 후보
PY=python sim2real/scripts/car/extract_parts.sh <photos> <out>                 # 납작한 부품 11개의 외곽 (GrabCut / 파랑 / 검정)
# 결과 중 plate_outline.json, parts/*.json(.png)을 이 폴더로 옮기고, plate_features.json은 손으로 확인해 고친다

# 1) 판 두 층과 텍스처 (python + shapely)
python tools/carbon/make_plate.py
# 2) 보이는 메시 (Blender 5.2.4)
$BL -b --factory-startup -P tools/carbon/build_visuals.py -- car/chassis/carbon
# 3) 관절 차 USD (pxr): 질량·무게중심·관성은 부품을 합해서, 충돌체, 관절, 스프링 예압
python tools/carbon/build_usd.py car/chassis/carbon --report report.json
# 4) 확인: 렌더(Blender), 사진 위 겹침(sim2real scripts/car/fig_overlay.py), Isaac 주행(sim2real scripts/car/check_car.py)
$BL -b --factory-startup -P tools/carbon/render_views.py -- car/chassis/carbon/carbon.usda <out> [--hide nuc,mid360,...]
```

## 파일

| 파일 | 무엇 |
|---|---|
| `carbon_spec.py` | 부품마다 모양, 크기, 위치, 질량, 붙는 몸체, 출처(`photo:` 사진의 무게, `derived:` 계산, `assumed:` 가정). 숫자를 바꿀 곳은 여기 하나 |
| `plate_outline.json`, `plate_features.json`, `plate_geometry.json` | 플레이트 외곽(사진), 포켓·슬롯·나사 구멍(사진, 손 확인), 두 층 다각형(`make_plate.py`) |
| `parts/*.json`, `parts/*.png` | 납작한 부품의 외곽과 구멍(mm, 사진 기준 u 오른쪽 v 위), 사진 조각(참고용, 렌더에는 쓰지 않음) |
| `textures/` | 카본 2x2 능직(albedo, normal, roughness), 가공 면, 모터 줄무늬: 모두 절차 생성 |
| `build_visuals.py`, `build_usd.py`, `make_plate.py`, `render_views.py` | 위 순서의 스크립트 |

## 무엇이 사진에서 왔고 무엇이 가정인가

- 사진: 플레이트(외곽, 창, 둥근 구멍, 슬롯 4, 나사 구멍 20, 포켓 7, 175 g), 휠베이스(325 mm ±10), 앞뒤 기어박스와 벌크헤드의 위치와
  윗면 외곽, 디프 마운트, 모터 마운트, 레일, 포스트, L 브래킷, 벨크랭크, A암(외곽, 창), 모터(303 g, 37×70 mm), 스퍼(43.5 mm), 센터 샤프트.
- 계산: 앞 기어박스 조립 406 g(680 g 조립 사진에서 다른 부품을 뺌), 알루미늄 부품 두께(무게 ÷ 2.70 g/cm³ ÷ 면적), 판 두께 3.2 mm.
- 가정: 바퀴(UNICORN_5와 같게), 윤거 290 mm(±20), 지상고, 스프링·댐퍼, 기어박스·벌크헤드 높이, 쇼크, 너클, 배터리, VESC, 서보,
  센서와 컴퓨터(1.2 kg, UNICORN_5 장착 위치), H 브래킷 위치. 질량의 72 %가 가정이다(`python carbon_spec.py`).
- 재질: 사진은 모양에만 쓰고, 표면은 PBR(비드 블라스트 알루미늄, 파란 아노다이징, 검정 플라스틱, 카본 능직)로 한다. 사진을 붙이면 사진의 조명과
  반사가 같이 붙어 금속처럼 보이지 않는다.
