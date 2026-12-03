# Franka–TacClaw 평가 콘솔

TacClaw 어안 RGB 한 뷰, 같은 그리퍼의 두 손가락 변형장, Franka 단일 팔의 실측 자세와 그리퍼 폭을 입력으로 사용한다. 기본 모드에서 하드웨어 연결 없이 모의 평가가 가능하다. 기존 Franka 평가 저장소나 NUC 소스를 교체하지 않는다. [구현 계획](../plan/단일팔_촉각_정책_평가_구현계획.md)

## 이 PC에서 시작

```bash
cd /home/kist/tacclaw_ws/TacClaw_eval
/usr/bin/python3 -m venv --system-site-packages --without-pip .venv
.venv/bin/python -m unittest -v
.venv/bin/python -m tacclaw_eval --headless --seconds 5
.venv/bin/python -m tacclaw_eval
```

이 PC에서는 Python 3.10과 호스트의 NumPy, SciPy, OpenCV, Pillow, LZ4와 Tk를 읽는 별도 `.venv`를 사용한다. 환경이 설치된 경우에는 바로 마지막 세 줄을 쓸 수 있다. Tk 창은 Ubuntu 그래픽 세션에서 실행한다. `--headless`는 모의 정책을 배포·시작해 시간 제한 동안 수행한 후 지연·오류와 발행 통계를 JSON으로 출력한다. 터미널에서 창을 열 수 없는 경우에도 이 경로와 테스트로 동작을 확인할 수 있다.

[화면 미리보기](ui-preview.png)는 모의 평가를 실행해 얻은 프레임과 상태를 UI 레이아웃에 렌더링한 이미지다.

| 모드 | 센서와 장치 | 평가·Home |
| --- | --- | --- |
| `mock` 기본 | 카메라, 양손가락, 팔, 그리퍼, 정책 모두 프로세스 내 모의 객체 | 모의 배포·시작·정지·Home·재연결. 설정에 실제 모델이 들어 있어도 이 모드는 모의 정책을 쓴다. |
| `observe` | 실제 센서 TCP, 팔 UDP 조회, 그리퍼 SDK의 위치 읽기 | 모션 비활성. 훈련 모델을 설정했다면 Deploy로 정책 서버 계약과 입력을 검증할 수 있다. |
| `live` + `--enable-motion` | 실제 장치와 명시적으로 설정한 정책·캘리브레이션 | `Start`, `Home arm`, `Home gripper`는 각각 화면에서 확인하고 실행한다. |

## 화면과 동작

1. 손목 RGB, 왼쪽·오른쪽 손가락 촉각을 확인한다. 한 팔이 장착한 그리퍼의 좌우 패드를 모두 표시한다. 화면의 촉각은 변형장 크기 시각화다. 정책에는 학습 manifest에서 정의한 인코딩을 따로 사용한다. 하단에는 팔 TCP와 관절, 그리퍼 폭과 raw 위치, 각 스트림의 나이·연결·오류·재시도가 표시된다.
2. 지시문을 넣고 **Deploy**로 정책과 입출력 계약을 준비한다. OpenPI는 정렬된 입력으로 먼저 예열 추론을 수행하고 결과를 폐기한다. **Start**는 세 센서와 두 장치 상태가 유효하고 배포가 완료되면 활성화된다. **Stop** 또는 **F8**은 새로운 목표와 대기 중인 명령을 폐기하고 이미 동작 중인 팔에는 RT HOLD를 요청한다. **Timing & connection details**에서 작업자별 접속 오류와 지연을 자세히 볼 수 있다.
3. **Home arm**은 정책이 멈춘 상태에서 팔만 이동시킨다. 새 관절값, 서버 모드와 설정된 목표의 일치를 확인한다. **Home gripper**는 압축 SDK로 연결한 그리퍼의 영점을 잡는다. NUC의 네이티브 Home은 일단 접수되면 일반 HOLD로 중단할 수 없다. 그리퍼 SDK도 이미 접수한 운동을 취소하는 API를 제공하지 않는다. 즉시 물리 중단이 필요하면 장비의 정지 수단을 사용한다.
4. 장치 또는 필수 센서가 끊기면 평가가 정지한다. 연결 작업자는 재시도하며 **Reconnect Franka**와 **Reconnect Gripper**로 해당 장치의 재접속을 요청할 수 있다. 제한 시간을 넘긴 그리퍼 SDK 프로세스는 정리하고, 새 프로세스가 상태부터 확인한다. 기기가 받은 이동 명령을 다시 제출하지 않는다. 상태가 회복돼도 정책은 사용자가 **Start**를 누를 때 다시 시작한다. Franka 반사 정지나 사용자 정지로 NUC 서버가 종료된 경우 Desk/NUC 상태를 확인하고 서버를 복구한 후 **Reconnect Franka**를 누른다.

## UI에서 체크포인트 선택

실기나 관측 모드에서 로컬 체크포인트를 고르려면 실행 프로필의 `policy.local`을 설정한다. `python`에는 OpenPI와 GPU 의존성이 설치된 Python 실행 파일, `openpi_root`에는 해당 OpenPI 체크아웃, `train_config`에는 학습 때 사용한 등록 설정 이름을 지정한다. 예시의 값은 자신의 환경에 맞게 바꾼다.

```json
{
  "policy": {
    "local": {
      "python": "/path/to/openpi/.venv/bin/python",
      "openpi_root": "/path/to/openpi",
      "train_config": "pi05_franka_tacclaw",
      "port": 8001,
      "startup_timeout_s": 90
    }
  }
}
```

1. **Choose checkpoint…**에서 OpenPI 체크포인트 폴더를 고른다. 폴더에는 가중치 `params/` 또는 `model.safetensors`, 학습 정규화 값이 든 `assets/`, `tacclaw_eval.json`과 `tacclaw_parity.npz`가 있어야 한다. 두 파일은 아래에서 설명하는 manifest와 기준 샘플이다.
2. **Deploy**를 누르면 선택한 경로의 가중치를 로컬 OpenPI 자식 프로세스로 시작한다. 이 프로세스는 `127.0.0.1`에 연결한다. `train_config.policy_metadata["tacclaw_eval"]`에는 학습 manifest의 `server_metadata()` 값을 넣어야 한다. 서버 환경 또는 체크포인트가 잘못되면 화면에 오류가 표시된다.
3. 준비 완료 후 **Start**로 평가한다. 다른 체크포인트는 **Stop**을 누른 뒤 선택하고 다시 **Deploy**한다. 기존 외부 서버를 쓰는 경우에는 `policy.manifest`, `policy.parity_fixture`, `policy.uri`를 사용한다. `mock`에서 폴더 선택은 구조를 검사하고 모의 정책으로 실행한다.

## 정책과 학습 데이터 경계

TacClaw-Infinity는 수집 동기화에 30 Hz를 사용하고, 실험에 π₀.₅와 StarVLA를 사용했다. 양팔 실험에서 촉각을 영상 입력으로 넣었으며 저자 공개 코드에는 로봇별 재생·기구학 검사가 포함된다. 정확한 정책 전처리·학습·실기 평가 코드는 공개 저장소에서 제공되지 않는다. 이 콘솔은 π₀.₅의 세 영상 슬롯을 손목 RGB와 두 손가락 영상에 할당하며, 같은 매핑으로 훈련한 단일 팔 체크포인트를 전제로 한다. [논문 §III-B, §V-D](https://arxiv.org/html/2610.20320v2) · [논문 저장소](https://github.com/tacclaw-infinity/TacClaw-Infinity) · [OpenPI 모델 입력](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/models/model.py)

현재 보드가 공급하는 촉각 값은 두 패드의 `deformation_2d` float32 배열과 선택적 6축 값이다. 배포 입력은 한 시점의 양쪽 deformation을 지원한다. 논문 데이터에는 shear, depth, 원시 촉각 영상도 있으므로, 이 채널이나 힘 벡터를 필수로 사용한 체크포인트에는 해당 센서 스트림과 전처리 어댑터가 추가로 필요하다. 공개 데이터 파일을 읽을 때는 `episode_index`와 `frame_index`를 기준으로 영상을 정렬하고, 기록 포맷의 `uint16` 변환을 해당 자료의 스케일·오프셋으로 복원하며, `9930` 패딩을 유효 물리량과 구분한다. [데이터 카드](https://huggingface.co/datasets/daimonrobotics/Daimon-Infinity#training-recommendations) · [DM-Flux 메뉴얼](../manual/DM-Flux-소프트웨어-플랫폼-개발-매뉴얼-v2.0-한국어.md)

### 학습·서빙에 전달할 항목

- [예제 manifest](configs/policies/openpi/single_arm_flow_v1.example.json)는 필요한 키를 보여준다. `example_only`가 켜져 있어서 정책 서버에 배포할 수 없다. 체크포인트가 사용하는 실제 이미지 크롭, 보간, 단위, 축, 기준점, 고정 스케일, 모델·전처리 버전과 행동 규약을 작성한다. 이미지의 카메라 입력은 JPEG 디코드 후 `RGB uint8 HWC`다. 촉각은 현재 `signed_xy_magnitude_v1`을 지원하며 저장된 스케일로 두 벡터 성분과 크기를 색상 채널로 바꾼다. 학습 측에서 `PolicyManifest`와 `preprocess_inputs()`를 동일하게 사용하면 변환 코드가 일치한다. [입력 변환 구현](tacclaw_eval/policy.py)
- `observation.state`와 실행 목표의 유효 상태는 각각 `x,y,z,rx,ry,rz,width` 7개다. `x,y,z`는 m, principal rotation vector는 rad, `width`는 양 패드 사이 전폭 m다. UMI/VIO 궤적이나 캘리브레이션 보드 좌표의 TCP를 학습 전에 Franka base와 Desk `O_T_EE`로 변환한다. 기본 모델이 사용하는 패딩·토큰화와 체크포인트 정규화는 서버의 학습 설정이 처리한다. 평가는 정규화가 해제된 `float32 [action.horizon,7]`을 받는다. 기존 `absolute` 계약은 Franka 절대 목표를, 신규 시연의 `delta_ee_pose` 계약은 관측 EE에서 본 각 미래 EE의 위치·회전과 미래 절대 전폭을 전달한다. 평가 클라이언트가 추론에 사용한 Franka 자세를 기준으로 각 상대 자세를 절대 목표로 복원한다. [시연 로더와 모의 검증](HANDOFF.md)
- 시간축은 체크포인트의 `control_hz`, `action.exec_horizon`, `action.first_step_offset_ticks`에 맞춘다. `first_step_offset_ticks=1`은 첫 행이 센서 관측 한 틱 후 목표임을 뜻한다. 마감이 지난 행은 버리며 앞쪽 행을 재생하기 위해 시간축을 이동시키지 않는다. GPU 지연과 수신 시간에 맞는 실행 horizon을 학습·서빙 계약에서 지정한다.
- 학습팀은 같은 한 쌍을 담은 `.npz` 기준 샘플을 제공한다. 키는 `contract_sha256`, `camera_jpeg`, `left`, `right`, `state`, `prompt`, `expected_camera`, `expected_left`, `expected_right`, `expected_state`다. 원본 JPEG와 좌우 float32 변형장, `float32` 물리 상태, 스칼라 문자열 지시문 및 학습 경로에서 생성한 세 영상·상태를 저장한다. `PolicyManifest.load(path).contract_sha256` 값은 서버와 기준 샘플에도 저장한다. 시작 전에 배열의 축·크기·dtype·내용과 정책 서버의 계약 ID를 검사한다.

### OpenPI 서버 연결

별도 GPU 환경에서 OpenPI와 자신이 훈련한 π₀.₅ config 및 체크포인트를 준비한다. 훈련 config의 serving transform은 manifest의 중첩 `images` 내 `wrist_rgb`, `left_pad`, `right_pad`를 각각 OpenPI의 `base_0_rgb`, `left_wrist_0_rgb`, `right_wrist_0_rgb`로 매핑한다. 각 입력이 유효하도록 image mask를 지정하고, 훈련 체크포인트의 정규화와 프롬프트 토큰화를 서버에서 실행한다. 서버 `metadata["tacclaw_eval"]`에 동일한 manifest의 `server_metadata()`를 넣는다. OpenPI 서버는 같은 PC에서 구동할 경우 `127.0.0.1:8000`에 바인딩한다. 평가 Python에는 OpenPI의 `openpi-client`와 `websockets>=11`이 추가로 필요하다. [서버 설정](https://github.com/Physical-Intelligence/openpi/blob/main/docs/remote_inference.md) · [훈련 config와 정규화 로드](https://github.com/Physical-Intelligence/openpi/blob/main/src/openpi/policies/policy_config.py)

OpenPI 체크아웃 경로를 지정해 이 PC의 평가 환경에 클라이언트를 추가한다. 이 설치는 모의 실행에 필요하지 않다. `policy.warmup_timeout_s`는 첫 GPU 예열에 적용되며 기본은 30초다. 이후 추론은 별도 `timeout_s`와 행동 마감의 적용을 받는다.

```bash
OPENPI_SRC=/path/to/your/openpi
/home/kist/anaconda3/bin/python -m pip --python .venv/bin/python install \
  "$OPENPI_SRC/packages/openpi-client" 'websockets>=11' 'numpy>=1.22.4,<1.25'
```

## 실제 장비 설정

```bash
cd /home/kist/tacclaw_ws/TacClaw_eval
mkdir -p configs/local data/captures data/eval checkpoints runs
cp -n configs/profiles/franka_tacclaw.example.json configs/local/franka_tacclaw.json
# configs/local/franka_tacclaw.json에 이 장비의 값 적용
.venv/bin/python -m tacclaw_eval --mode observe --config configs/local/franka_tacclaw.json
```

- TacClaw 보드 기본 주소는 `192.168.127.10`, PC 직결 주소는 `192.168.127.20/24`다. 기존 보드 스트림의 `50090`·`50091`·`50092`로부터 각각 어안 JPEG·왼쪽 촉각·오른쪽 촉각을 읽는다. 보드 서비스와 PC의 연결은 기존 수신기 문서를 따른다. 첫 프레임에는 `startup_read_timeout` (기본 4초)을 사용하고, 이후 프레임에는 `read_timeout` (기본 0.4초)을 사용한다. 촉각의 기준 프레임 준비가 더 길면 시작 제한시간만 조정한다. [보드 수신기](README.md#설치와-연결-확인)
- Franka NUC는 기본 `192.168.1.14:50100` RT UDP다. 센서와 팔 상태는 서로 다른 시계다. 보드 `boot_id`와 `exposure_ns`로 센서끼리 정렬한다. 팔 상태는 NUC 시각이 실제로 진행한 패킷만 받아 호스트 단조시계에 수신된 시점으로 비교한다. 현재 지연 추정은 상대 시계와 도착 시각을 기준으로 한다. 처음부터 일정한 네트워크 지연과 실제 하드웨어 캡처 지연은 별도 계측 대상이다.
- 그리퍼의 기본 gRPC CAN 주소는 `192.168.127.10:55551`이다. 압축한 제조사 V2 SDK는 아래 절차로 선택한다. SDK 경로를 생략하면 기존 `dm_lingkong_grip_sdk.LingkongGrip` 환경을 사용한다. 정책에 쓸 그리퍼 폭은 영점 설정 후의 SDK 위치(0–1000)와 실측한 두 손가락 사이 전폭(m)의 쌍을 `gripper.width_calibration`에 저장한다. [제품 설명서 §3.4.2](../manual/DM-TacClaw-시촉각-그리퍼-제품-설명서-V1.0-한국어.pdf)
- 실기에서는 Desk EE, 툴 하중/무게중심, 작업대와 팔 베이스 좌표, 작업 높이와 간섭을 확인한다. `motion`의 `desk_ee_verified`에 결과를 표시하고 `xyz_min`, `xyz_max` (m), `max_linear_m_s`, `max_angular_rad_s`, `width_min_m`, `width_max_m`, `max_width_m_s`를 실측·시험 조건에 맞게 추가한다. 소프트웨어 폭 변화율과 SDK 하드웨어 속도 설정은 적용 위치가 다르다. 실기 Home은 확인한 NUC 내장 목표에 `home_joints`가 일치할 때 `native_home_enabled`로 활성화한다. Home 관절 궤적에는 정책의 Cartesian 경계가 적용되지 않는다.
- 보정과 정책 manifest·NPZ 설정을 마친 후 `--mode live --enable-motion --config configs/local/franka_tacclaw.json`으로 화면을 열 수 있다. 이 명령은 장치에 접속한다. 모션은 화면에서 해당 동작을 확인한 뒤 시작한다.

### 압축 SDK로 그리퍼 제어

Eval PC의 저장소 루트에서 평가용 Python 환경을 활성화한다. 아래는 기존에 전달한 ZIP 기준이다. 이미 풀어 둔 경우 `SDK_DIR`만 해당 위치로 지정한다.

```bash
git pull --ff-only
mkdir -p configs/local
unzip -n ~/Downloads/TacClaw_eval_PC_fdc4c11.zip -d configs/local
SDK_DIR="$PWD/configs/local/TacClaw_eval_PC_fdc4c11"
python -m pip install 'grpcio>=1.75.1' 'protobuf>=6.32.1'
cp -n configs/profiles/franka_tacclaw.example.json configs/local/franka_tacclaw.json
python -m tacclaw_eval --mode observe --config configs/local/franka_tacclaw.json --gripper-sdk-path "$SDK_DIR"
```

`SDK_DIR`는 `$SDK_DIR/gripper/__init__.py`가 존재하는 경로다. 같은 경로를 프로필의 `gripper.sdk_path`에 저장해도 된다. 프로필의 상대경로는 JSON 파일 위치를 기준으로 해석한다. 이 SDK는 연결 직후 엔코더 카운트를 제공한다. `observe`에서 개폐 명령은 비활성이다.

실기 프로필에 해당 장비의 Desk EE와 동작 한계를 설정한 후 관측 창을 닫고 실행한다.

```bash
python -m tacclaw_eval --mode live --enable-motion --config configs/local/franka_tacclaw.json --gripper-sdk-path "$SDK_DIR"
```

1. 정책 배포 전에 엔코더 카운트가 표시되는지 확인한다. 손가락의 전체 이동 경로를 비우고 **Home gripper**를 선택해 확인한다. SDK는 턱을 닫고 열어 양 끝을 찾고, 토크 설정을 바꾼 뒤 SDK 위치 100으로 이동 명령을 보낸다.
2. 마지막 목표 100에 대해 새 위치 피드백이 두 번 연속 95–105에 들어오면 화면이 SDK 위치(0–1000)로 바뀐다. 보정표가 이 시작 범위와 정책이 쓸 개폐 범위를 포함하는지 확인한다. 실측 범위 밖에서는 폭을 추정하지 않는다. 실측 폭 보정과 정책이 준비되면 **Deploy → Start**를 사용한다. 정책의 목표 전폭(m)은 보정표로 SDK 목표 위치로 변환되고, 화면의 현재 위치는 모터 피드백에서 읽는다.
3. 앱을 다시 열거나 그리퍼가 재연결되면 새 SDK 세션에서 엔코더 카운트부터 표시한다. 개폐를 재개하려면 **Home gripper**를 다시 확인한다. **Stop (F8)**은 새 명령을 차단한다. 모터가 이미 수락한 동작은 계속될 수 있다.

장치 없이 같은 SDK로 관측, 영점, 개폐, 재연결 경로를 확인하려면 로컬 모의 CAN 서버 테스트를 실행한다.

```bash
TACCLAW_TEST_GRIPPER_SDK="$SDK_DIR" python -m unittest tests.test_gripper_sdk_loopback -v
```

## 실제 측정 시각 기준 30 Hz 관측 (읽기 전용)

기존 `observe`/`live` 실행의 제어 경로와 별도로, `tacclaw_eval.sync_observe`는 보드의 monotonic 시각을 PC monotonic으로 변환하고 RGB, 좌우 촉각, 신규 모터 SDK 위치 응답을 고정 30 Hz 시간축에서 선택한다. 원본 타임스탬프·시계·수신 시각·변환 시각·불확실성과 누락을 보존한다. 각 센서 주기를 인위적으로 30 Hz로 제한하지 않는다.

기존 TacClaw 보드에 `dataclaw-clock.service`를 별도로 설치했다. 포트 `50103`은 시계 교환 전용이며 다른 스트림 서비스나 시스템 시계를 변경하지 않는다. 다른 보드에 같은 설정을 설치하려면 eval PC에서 다음을 실행한다(보드 관리용 SSH 인증 사용).

```bash
scp board/clock_server.py board/dataclaw-clock.service root@192.168.127.10:/tmp/
ssh root@192.168.127.10
install -m 0644 /tmp/clock_server.py /opt/dataclaw/tacclaw-exposure/clock_server.py
install -m 0644 /tmp/dataclaw-clock.service /etc/systemd/system/dataclaw-clock.service
systemctl daemon-reload
systemctl enable --now dataclaw-clock.service
systemctl is-active dataclaw-clock.service
```

신규 제조사 `gripper` 패키지(내부 코드가 변경된 1.0.0)를 별도 로컬 폴더에 준비한다. 기존 장치 SDK는 그대로 유지하며, `grip_init()`과 운동·토크 명령을 호출하지 않는다. 평가 Python에 신규 SDK가 요구하는 `grpcio>=1.75.1`, `protobuf>=6.32.1`이 있어야 한다. 아래 예시는 현재 PC의 로컬 경로다.

```bash
.venv-eval/bin/python -m tacclaw_eval.sync_observe \
  --sdk-path configs/local/vendor-sdk --seconds 10 \
  --output "runs/sync-observe-$(date +%Y%m%d-%H%M%S).jsonl"
```

기본 관측 생성은 고정 30 Hz 기준보다 100 ms 늦게 실행되며 기준 시각 이후의 측정은 사용하지 않는다. 최대 샘플 나이는 50 ms, 허용 변환 불확실성은 5 ms다. 시간 교환은 약 10 Hz로 반복하고 최근 저 RTT 샘플과 200 ppm 드리프트 가정으로 변환 오차를 추정한다. 보드 재부팅, 벽시계 급변, 만료된 시계 추정, 누락을 수신 시각으로 대체하지 않는다. 실행 로그는 메타데이터만 저장하며 `GridObservation.samples`에는 선택한 실제 데이터 객체가 들어 있다.

- **센서:** `exposure_ns`는 보드 monotonic 노출 시작 시각이다.
- **모터:** `device_timestamp`는 검증된 CAN 수신 시각 근사(보드 wall-clock ms)이다. 알려진 서버/커널 시각 차이에 2 ms 여유를 추가한다. 모터 내부 엔코더 채취 순간까지 보증하지 않는다. 영점 탐색을 하지 않아 물리 위치는 raw count로만 나타난다.
- **FR3:** NUC가 보고한 원본 시각은 `ArmState.source_timestamp_ns`에 보존한다. 측정 시각의 의미·NUC-PC 시계 변환·TCP 보정은 아직 실기 검증되지 않았으므로 공통 시각에 임의로 연결하지 않는다. 폭 보정과 FR3 검증 전에는 `policy_ready=false`이며 정책이나 모션을 시작하지 않는다.

실측 10초에 300/300개의 RGB·좌우 촉각·모터 관측을 만들었다. 변환 불확실성 p95는 영상·촉각 약 0.26 ms, 모터 CAN 수신 근사 약 2.26 ms였다. 이는 실제 센서 관측 시각 차이(p95 약 24.59 ms)와 별개다. 이 임시 관측 지연을 제어 지연으로 승인한 것은 아니다.

## 지연과 스레드 배치

NUC는 Franka 실시간 제어를 담당한다. 평가 PC는 센서별 수신·JPEG/LZ4 처리, 상태와 명령, 정책 I/O, UI와 스케줄러를 분리한다. RGB를 기준으로 같은 부팅 ID의 가까운 촉각을 골라 계측 시점 편차를 제한한다. 스케줄러는 이전 실행 세대와 만료된 행동을 폐기한다. 장치 작업자는 발행 직전에 세대, 상태와 한계를 재확인한다. 센서와 장치의 bounded buffer는 최신 데이터에 우선권을 주고, UI는 기본 12 Hz에서 독립 갱신한다.

`cpus`에는 현재 프로세스에 허용된 Linux CPU 번호를 역할별로 적을 수 있다. 기본값 `{}`는 호스트 스케줄러에 맡긴다. 허용 코어가 0–13인 이 PC에서 측정 비교를 시작할 수 있는 예는 다음과 같다. `arm`과 `gripper` 코어에는 GUI나 GPU 서버 전처리를 같이 고정하지 않는다. `camera`·`left`·`right`는 실제 센서 프로필에서 각각 적용된다.

```json
{"arm":[2],"gripper":[3],"camera":[4],"left":[5],"right":[6],"policy":[7,8],"scheduler":[1],"ui":[9]}
```

`--headless` 보고서는 관측 나이, 프레임 간 편차, 상태 정렬, 추론, 행동 마감과 모의 작업자의 명령 큐·발행 지연을 제공한다. 오프라인 30 Hz 모의 평가 6초에서 기본 배치의 명령 주기 p95는 33.617 ms, 예약 지각 p95는 0.172 ms였다. 역할별 코어 고정에서는 각각 33.651 ms와 0.191 ms였다. 두 설정 모두 명령 만료와 오류는 0건이어서 기본값은 호스트 스케줄러 배치로 두었다. 센서, GPU, NUC의 실기 지연은 장비 연결 후 별도로 측정한다.

명령 제출 수는 스케줄러가 큐에 넣은 횟수이며, 장치별 `sent`는 로컬 전송 호출이 성공한 횟수다. 팔 UDP 전송 후 대응하는 그리퍼 행동을 처리한다. 팔 전송이 만료되면 해당 그리퍼 행동도 폐기한다. 장치 진행이 `command_watchdog_s`를 넘겨 멈추면 평가를 중단한다. 이 카운터는 NUC의 목표 도달 시간이나 물리 동작 완료 여부를 측정하지 않는다.

콘솔을 닫으면 장치 명령이 차단되고 GPU로부터 늦게 온 결과는 폐기된다. 다른 Python 프로그램에 런타임을 삽입해 사용하는 경우에는 진행 중인 OpenPI 요청의 스레드가 설정된 WebSocket 제한시간까지 남을 수 있다.
