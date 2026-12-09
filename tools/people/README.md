# tools/people: 사람 아바타 (unicorn_sim.worlds.people 용)

| 스크립트 | 무엇 |
|---|---|
| `build_avatar.py` | 키와 옷 색만으로 만드는 단순 아바타(관절 나무 + Skin 모디파이어, 뼈 17개). 외부 도구 없음 |
| `build_mpfb_avatar.py` | MPFB2(MakeHuman for Blender)로 실제 사람 같은 몸 + game_engine 뼈대, 체격 조절값, 옷(부풀린 재킷·바지·신발), 머리카락 껍질, 안경, 정면 사진을 기준점 맞춤 + 얼굴 워핑으로 구워 넣기 |

둘 다 UsdSkel USD를 쓰고, customLayerData에 걷기 모듈이 읽는 값(관절 위치, 뼈 이름 대응 `joint_map`, 라이다용 캡슐, `arm_down_deg`)을 넣는다.

## MPFB2 준비 (한 번)

MPFB2는 GPL-3 코드, 몸 메시·타깃·뼈대는 CC0다(github.com/makehumancommunity/mpfb2). 사용자 Blender 설정을 건드리지 않도록
별도 폴더에 확장으로 설치한다.

```bash
curl -L -o mpfb2.zip https://github.com/makehumancommunity/mpfb2/archive/refs/tags/v2.0.18.zip && unzip mpfb2.zip
(cd mpfb2-2.0.18/src && zip -r ../../mpfb-ext.zip mpfb -x "*/__pycache__/*")
BLENDER_USER_RESOURCES=<separate folder> $BL -b --command extension install-file --repo user_default --enable mpfb-ext.zip
BLENDER_USER_RESOURCES=<separate folder> $BL -b -P tools/people/build_mpfb_avatar.py -- <spec.json> <out_dir>
```

명세(spec.json)의 예와 각 항목은 `build_mpfb_avatar.py` 머리말. 실제 사람의 사진과 그로 만든 아바타는 이 저장소에 넣지 않는다.

## 얼굴 맞춤

정면 사진에서 눈 중심, 눈꼬리, 코끝, 콧방울, 입꼬리, 입 가운데, 아랫입술, 턱끝, 입 높이의 얼굴 윤곽을 픽셀로 읽어 넣으면:
1. 카메라(고개 숙임/돌림 격자 + 2D 아핀)를 눈·코·입꼬리로 맞추고,
2. 모든 기준점이 사진 위치에 오도록 얼굴 메시를 Gaussian RBF(σ 3 cm, 뒤통수·목에 고정점)로 변형하고(두 번),
3. 맞춘 카메라로 사진을 피부 텍스처(MakeHuman UV)에 구워 넣는다(카메라를 똑바로 보는 면일수록 사진 비중이 큼).
