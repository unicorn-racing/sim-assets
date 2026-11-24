# 라이선스와 제3자 고지

## 이 저장소

연구실이 만든 파일(홀 트윈 v2 전체, 차 조립 USD, 차대 USD, 타이어 물성 USD, 만드는 스크립트)은 MIT 라이선스다
(`LICENSE`, Copyright (c) 2026 UNICORN Racing (HMCLab, UNIST)). 아래 제3자 것은 MIT가 아니라 각자의 조건을 따른다.
파일마다의 출처와 확인한 근거는 `PROVENANCE.md`에 있다.

## 제3자 것

| 파일 | 무엇 | 출처 | 라이선스·조건 |
|---|---|---|---|
| `car/devices/mid360/patterns/mid360-real-centr.csv` | Livox Mid-360 스캔 패턴(80만 개 광선의 시각·방위·천정각) | Livox-SDK/livox_laser_simulation, `scan_mode/mid360.csv` (https://github.com/Livox-SDK/livox_laser_simulation). 방위각에서 180°를 뺀 것(`tools/make_mid360_pattern.py`로 바이트까지 똑같이 다시 만든다) | MIT, "Copyright (c) 2021 livox". 전문은 같은 폴더의 `LICENSE.livox` |
| `car/devices/cam/SG2_AR0233C_5200_G2A_H100F1A.usd` | 카메라 SENSING SG2-AR0233C-5200-G2A-H100F1A 외형 메시 | SENSING Technology가 공개한 USD (https://github.com/SENSING-Technology/nvidia-omniverse, `Camera Models/`; Isaac Sim 에셋 `Sensors/Sensing/SG2/H100F1A`에도 있음). 부품 10개를 메시 하나로 합침 | 공개 저장소에 라이선스가 없다(모든 권리 유보). Isaac Sim 에셋 사본은 NVIDIA Isaac Sim Additional Software and Materials License(재배포·변형 금지). **재배포 허락이 확인되지 않았다.** "Camera model © SENSING Technology" |
| `car/devices/mid360/Mid360.usd` | Livox Mid-360 외형 메시 | Livox 공식 다운로드 "Mid-360 3D Model" (STEP, https://www.livoxtech.com/mid-360/downloads)을 메시로 바꾼 것 | Livox 웹사이트 이용 약관(https://www.livoxtech.com/terms): 명시적 허락 없이 사용 불가, 모든 권리 유보. 3D 모델에 따로 붙은 조건은 없다. **재배포 허락이 확인되지 않았다.** "Livox Mid-360 3D model © Livox" |
| `car/devices/nuc/NUC14PRO_slim.usd` | ASUS NUC 14 Pro (slim, NUC14RVK) 외형 메시 | ASUS 공개 기구 도면 `NUC14RVK_SYS_Chassis_STEP.zip` (https://www.asus.com/support/faq/1052528/)의 STEP을 메시로 바꾼 것 | ASUS: "as-is, with no express or implied warranties"만 있고 사용·배포 허락 문구는 없다. **재배포 허락이 확인되지 않았다.** "NUC 14 Pro model © ASUSTeK" |

위 세 메시(카메라, Mid-360, NUC)는 보이는 모양과 충돌체로만 쓰인다. 센서 모델(레이 캐스트, 카메라 렌즈)은 이 메시와 상관없다.
충돌체는 차 몸체의 관성에 들어가므로, 이것을 우리가 만든 상자로 바꾸면 동역학을 다시 확인해야 한다.

## 이 저장소에 없는 것

- Isaac Sim이 런타임에 주는 MDL 재질(`OmniPBR.mdl`)은 묶음에 들어 있지 않다. USD가 이름으로 가리킬 뿐이다.
- 사람, 얼굴, 글자가 보이는 텍스처는 없다(2026-11-24 눈으로 확인). 홀 영상 원본과 Blender 원본(`.blend`)은 넣지 않았다.
