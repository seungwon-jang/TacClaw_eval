# TacClaw 시연 → 단일 Franka 정책

전처리 레포의 에피소드당 `handoff.json` v1을 입력으로 쓴다. 1번 레포는 전체 녹화의 SLAM·시간 정합·촉각 처리를 수행한다. 2번 레포는 선택한 손의 관측과 미래 행동을 만든다. 기준 리더와 데이터 형식은 [1번 레포 인계 문서 @793d419](https://github.com/seungwon-jang/TacClaw_preprocess/blob/793d419/docs/HANDOFF_EVAL.md)에 있다.

## 신규 수집은 같은 AprilGrid를 양손이 관측한다

1. 보드를 작업대나 벽에 고정하고 녹화를 켠 뒤, 각 손의 스테레오 카메라로 같은 보드를 약 30 cm 거리에서 2초 이상 선명하게 본다. 작업 시작을 표시한 다음 시연하고, 종료를 표시한다. 시작할 때만 보드를 보여도 된다. 첫 시연은 종료 표시 뒤 같은 보드를 다시 찍어서 끝 시점의 드리프트를 평가할 자료도 남긴다.
2. 1번 레포에서 전체 녹화를 `process_episode.py RAW OUTPUT --board-id <배치ID> --task-crop`으로 처리한다. 보드의 위치나 방향이 바뀌면 새 ID를 사용한다. 같은 절대 상태로 학습할 때는 배치별 보드→Franka base 보정이 필요하다. [수집 및 내보내기](https://github.com/seungwon-jang/TacClaw_preprocess/blob/793d419/README.md)
3. 2번 로더는 보드 양쪽 궤적의 `trajectory_status=success`, `quality_verdict=usable`, `coordinate_frame=apriltag_frame`과 manifest·행·보정 파일의 배치 ID를 확인한다. 작업 구간은 원본 녹화의 UNIX 초 마크, 잘린 결과의 join 보고서, 각 행의 나노초 시각을 대조한다. 전체 녹화를 넘기면 마크 안에 든 행을 고른다. 구간을 더 좁힐 수 있다. 관측부터 마지막 미래 목표까지 선택한 손의 자세가 연속으로 유효해야 한다. 보드를 보는 준비·복귀 동작은 표시한 작업 밖에 둔다.

## 0004를 같은 PC 또는 다른 PC에서 재현

전처리 체크아웃은 `793d419`를 기준으로 한다. 이 커밋의 리더 코드는 기존 0004 검증 커밋 `4335770`과 같다. 다른 PC에서는 에피소드 tar 전체를 풀고 풀린 디렉터리의 `handoff.json`을 쓴다. 영상·Parquet·보고서는 manifest 기준 상대경로다. 아래 Python 환경은 로봇 SDK 환경과 독립적으로 만든다. tar는 최상위에 파일을 담고 있으므로 수신 PC에서는 빈 에피소드 폴더에서 푼다.

```bash
mkdir episode_20261201_0004
tar -xf /path/to/episode_20261201_0004.tar -C episode_20261201_0004
```

```bash
cd /home/kist/TacClaw_eval
PRE=/home/kist/TacClaw_preprocess
EP=/data/tacclaw_preprocess_exports/episode_20261201_0004
python3.10 -m venv .venv/handoff
.venv/handoff/bin/python -m pip install -r "$PRE/requirements-reader.txt" -r requirements-handoff.txt
(cd "$EP" && sha256sum --quiet -c handoff.sha256)
.venv/handoff/bin/python "$PRE/read_episode.py" "$EP/handoff.json" --frame 125
.venv/handoff/bin/python -m tacclaw_eval.check_handoff "$EP/handoff.json" \
  --reader "$PRE/read_episode.py" --frame 125 \
  --manifest configs/policies/openpi/handoff_delta_ee.example.json \
  --calibration configs/handoff/0004_left.audit.json
```

`check_handoff`는 1번의 전체 리더로 별도로 읽은 125번 샘플에서 온라인 `Observation`을 만들어 오프라인 입력과 비교한다. 미래 구간의 첫 행과 끝 행도 전체 리더로 대조한다. 이어 모의 Franka의 시작 자세를 바꾼 뒤 서빙의 행동 디코더를 거쳐 모의 팔과 그리퍼에 명령한다. 검증은 동일하게 디코딩한 센서 값에서 정책 경계까지이며, 새 JPEG 압축이나 실제 장치의 측정 오차는 포함하지 않는다.

| 0004에서 확인한 값 | 결과 |
|---|---|
| 30 Hz 에피소드 / 왼손·오른손·동시 유효 | 622행 / 569·441·388행 |
| 125번 전체 리더 / 선택 입력 | 영상·촉각 18개와 state/action 2개 / 왼손 손목, 왼손의 좌·우 패드 |
| 0004 tar 및 보관 파일 | 에피소드 폴더 기준 체크섬 45개 통과 |
| 125번 입력 대조 | `uint8[224,224,3]` 세 장, `float32[7]` 상태 원소별 일치, 지시문 일치 |
| 125번 원본 촉각 별도 대조 | 같은 export를 만든 원본 NPZ의 왼손 처리 프레임 292·301에서 온라인 입력을 재구성했다. 오프라인 패드 텐서와 다른 원소 각각 0개 |
| 행동 | 프레임 126~175의 `float32[50,7]`, 현재 EE 한 좌표계 기준. 모의 장치에는 실행 구간의 앞 4개 적용 |
| 전 구간에서 자세만 검사한 H=50 시작점 | 왼손 469개, 오른손 131개. 오른손은 138번에서 공통 자세가 비어 125번 시작 불가 |
| 작업 표시 | 0 / 0. 125번은 통합 시험용. 아래 두 작업에서 H=50 학습 샘플은 0개 |

양쪽 손목 영상을 검토하여 아래 범위를 지정했다. 번호는 0부터 시작하고 양 끝을 포함한다. 두 구간 사이의 양손 인계 동작을 단일 팔 학습에서 제외한다. [0004 손별 작업 구간과 지시문](configs/handoff/0004_segments.json)

| 손 | 영상상의 작업 | 프레임 | 시간 | H=50 유효 시작 |
|---|---|---|---|---|
| 왼손 | 테이블 위 노란 머그에 접근해서 집어 들기 | 20–125 | 0.67–4.17 s | 0 |
| 오른손 | 들고 있는 머그를 나무 걸이에 걸고 놓기 | 270–424 | 9.00–14.13 s | 0 |

0004의 제조사 양손 로컬 자세는 622행 모두 있다. `frozen_map` 좌표의 빈 행은 작업대 맵에 재위치 추정이 실패한 구간이다. 이 구간을 독립 SLAM 좌표로 채우면 좌표계가 바뀐다. 새 보드 방식은 제조사의 SLAM 궤적을 같은 배치에 정합한다. 작업 중에는 매 프레임 기존 맵을 인식할 필요가 없다.

보드 로더는 별도 모의 인수 시험에서 생성한 `apriltag_frame`과 작업 마크를 읽고, 전체 622행 중 마크가 지정한 60–330번 안의 H=50 시작점 221개를 골랐다. 이 수치는 실제 태그로 수집한 궤적의 정합률을 측정한 값이 아니다.

## 이후 에피소드를 학습 코드에서 읽기

다음은 보드 마크로 작업 구간을 고르는 예다. 하드웨어 실측값이 들어간 calibration JSON과 학습 전처리 규격을 넘긴다. 프레임 번호로 더 좁힐 때는 `frame_range=(첫프레임, 끝프레임)`을 지정한다. 기존 맵 녹화에서 학습하려면 영상으로 확인한 범위를 명시한다. 학습용 데이터는 에피소드별 `data_uuid`를 기준으로 train/validation을 나눈 뒤 train에서만 정규화 통계를 낸다.

```python
import json
from pathlib import Path
from tacclaw_eval.handoff import HandoffDataset
from tacclaw_eval.policy import PolicyManifest

manifest = PolicyManifest.load("configs/local/delta_policy.json")
calibration = json.loads(Path("configs/local/left_measured.json").read_text())
dataset = HandoffDataset(
    "/data/my_board_episode/handoff.json",
    reader_path="/home/kist/TacClaw_preprocess/read_episode.py",
    hand="left", manifest=manifest, calibration=calibration,
    prompt="Pick up the yellow mug from the table.",
)
print(len(dataset), dataset.frame_range)
if len(dataset):
    item = dataset[0]  # images, state, prompt, actions
    source = dataset.sample(dataset.frames[0])  # 원시 입력, 시각 차이, 공통 자세, 미래 프레임 번호
```

샘플의 손목 영상과 두 촉각 패드는 같은 손에서 나온다. 현재 상태는 `[x,y,z,rx,ry,rz,width]`로, Franka base 기준 Desk EE의 위치(m), principal rotation vector(rad), 패드 전폭(m)이다. 시연 자세는 리더의 `common_pose[hand].base_xyz_xyzw`를 사용한다. 변환 순서는 다음과 같다.

```text
T_base_EE = T_franka_base_from_world · T_world_posebase · T_posebase_from_vendorbase · T_vendorbase_from_ee
label[k]  = pose6(inv(T_base_EE(t)) · T_base_EE(t+k)), width(t+k)
target[k] = T_franka_base_EE(observed t) · T_delta[k]
```

모든 미래 행의 원점은 같은 관측 시점이다. 30 Hz, offset=1, horizon=50이면 k=1…50이다. 폭은 각 미래 틱의 절대 목표다. 제조사 Parquet의 동시각 `action`은 사용하지 않는다. OpenPI의 학습·서빙 transform은 이 6개 EE 성분에 delta 변환을 또 적용하지 않아야 한다. 역정규화한 출력은 `action.mode=delta_ee_pose`, `action.frame=observation_EE` 계약으로 클라이언트에 전달한다. [계약 예제](configs/policies/openpi/handoff_delta_ee.example.json)

## 실측값과 검증 범위

- **폭**. 시연 그리퍼별 엔코더 각도(rad)와 양 패드 사이 실측 전폭(m)의 단조 대응표를 넣는다. eval TacClaw의 모터 raw 값과 같은 전폭의 대응표도 필요하다. 학습 로더는 각도의 보정 범위 밖에서 외삽하지 않는다.
- **도구·월드 좌표**. 시연 그리퍼 베이스→실제 장착된 Desk EE 변환과, 현재 절대 상태를 위한 AprilGrid→Franka base 변환을 넣는다. 고정 보드를 옮기면 배치 ID와 변환을 함께 관리한다. 월드 변환은 상대 라벨에서 소거되지만 도구 오프셋은 회전에 따른 병진에도 영향을 준다.
- **센서**. 손목 RGB의 1920×1080 중심 크롭과 실기 카메라의 광축·화각, 패드 시리얼·장착 방향·무부하 기준·변형량의 실기 대응을 확인한다. 시연의 FFV1 변형장 저장 순서는 GBR이며 이 에피소드에서는 R/G가 X/Y다. 저장 코드의 영점은 30000, 1000 코드당 SDK 명목 1 mm다. 0004에서는 크기 0.020 mm 미만이 0으로 저장되는 것을 원본 양자화 필드와 대조했다. `handoff_q1000_deadzone20_v1`는 입력을 성분별 [−2, 3] mm로 제한하고 0.001 mm 격자에 반올림한 뒤 두 성분의 정수 제곱합이 400 미만이면 0으로 만든다. 학습과 서빙에 같은 처리를 적용한다. 실기 float 입력의 정확히 반 단위 값은 ties-to-even으로 정의했다. 제조사의 양자화 전 float 원본과 실기 장치 간 물리 보정은 별도 확인 대상이다.
- **시각**. 오프라인 30 Hz는 최근접 센서 샘플을 쓴다. 125번 왼손의 원본 격자와 행의 시차는 손목 −5.739 ms, 두 패드 +3.323 / +1.445 ms, 엔코더 −0.198 ms, 자세 −17.897 ms였다. 이는 정합표의 시차이며 재인코딩된 RGB의 실제 노출 ID는 확인되지 않는다. 배포 시점까지 도착한 관측만 사용하는 정책을 학습한다면 데이터 생산 시에도 같은 과거 방향 선택·허용 지연을 적용해야 한다.
- **배포 전 확인**. 학습 데이터 인덱싱에는 실제 정책 계약(`example_only=false`)과 같은 `contract_sha256`을 가진 실측 `verified=true` 보정이 필요하다. 0004의 audit JSON은 모의 좌표 변환과 시험용 폭을 담고 있다. 첫 보드 시연에서는 시작 관측으로 정합한 궤적을 유지하고, 종료 재관측 프레임에서 태그로 독립적으로 계산한 손별 자세와 같은 시각의 SLAM 자세를 대조한다. 이때 종료 재관측 프레임은 시작 정합 계산에서 제외한다. 종료 때 손을 시작과 똑같은 위치에 놓을 필요는 없다. 10 mm 손끝 추종 목표는 별도의 실측 기준으로 평가한다.
