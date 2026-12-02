# TacClaw Eval

Franka 단일 팔과 DM-TacClaw를 위한 독립 평가 콘솔이 있습니다. 기본 실행은 가상 카메라, 촉각, 팔과 그리퍼를 사용합니다. 이 PC에서 설치와 실행, 정책 서버 연결, 실기 설정은 [평가 콘솔 사용법](EVAL_GUIDE.md)을 참고하세요.

## 폴더 구조와 로컬 저장 위치

| 경로 | 내용 |
| --- | --- |
| `tacclaw_eval/` | 실제 평가 진입점, 장치·센서 연결, 정책 어댑터, 실행과 UI |
| `tests/` | 센서 프레임, 장치 제어, 정책 계약, UI 및 실행을 모의 환경에서 확인하는 테스트 |
| `configs/profiles/` | 하드웨어·추론·실행 설정 예제 |
| `configs/policies/<backend>/` | 백엔드별 모델 입력·출력 및 전처리 계약 예제 |
| `configs/local/` | PC와 로봇마다 다른 주소, 측정한 보정값, 실행 프로필 |
| `data/captures/<session>/` | 센서 원본과 수집 메타데이터를 보관할 위치 |
| `data/eval/<dataset>/<version>/` | 평가에 재사용하는 에피소드와 작업 목록을 보관할 위치 |
| `checkpoints/<backend>/<model>/<revision>/` | 학습한 가중치, 정규화 값, 실제 정책 계약과 기준 입력 샘플 |
| `runs/<run-id>/` | 실행별 시간 통계, 평가 결과, 로그, 영상 |

`configs/local/`, `data/`, `checkpoints/`, `runs/`는 Git에서 제외합니다. 새 체크아웃에서 필요한 경우 다음처럼 로컬 폴더를 만드세요.

```bash
mkdir -p configs/local data/captures data/eval checkpoints runs
cp -n configs/profiles/franka_tacclaw.example.json configs/local/franka_tacclaw.json
```

프로필에 적는 상대 경로는 그 JSON 파일의 디렉터리를 기준으로 해석합니다. `configs/local/franka_tacclaw.json`에서 로컬 체크포인트를 직접 참조할 경우 경로는 `../../checkpoints/`로 시작합니다. **Choose checkpoint…**는 선택된 폴더가 있으면 그곳을, 처음 열 때는 `checkpoints/`가 존재하면 그곳을 열며 외부 디스크 폴더도 선택할 수 있습니다. 루트의 `eval_config.example.json`과 패키지의 `policy_manifest.example.json`은 이전 예제 경로에서도 열 수 있도록 심볼릭 링크로 제공합니다.

평가에서 생성하는 headless 시간 보고서는 stdout으로 출력됩니다. 실행별로 보관하려면 `runs/<run-id>/timing.json`에 리디렉션할 수 있습니다. 원시 센서 수집과 평가 데이터셋 저장 경로는 이후 해당 기능에서 사용합니다.

### 모델을 바꿀 때

같은 OpenPI 백엔드에서 가중치만 바꾸는 경우에는 새 체크포인트 디렉터리를 만들고 UI에서 해당 폴더를 선택합니다. 체크포인트와 함께 배포한 manifest, 기준 NPZ, 학습 정규화 값과 등록된 학습 설정이 서로 맞아야 합니다. 학습 설정이 달라지면 `configs/local/`에 해당 `policy.local.train_config`를 지정한 프로필을 별도로 둡니다. 새 백엔드가 필요하면 평가 코드의 정책 경계에 어댑터와 예제 계약을 추가합니다. 센서·장치 제어와 UI는 공통 `Observation`과 `Action` 계약을 사용합니다. [체크포인트 선택](EVAL_GUIDE.md#ui에서-체크포인트-선택) · [OpenPI 원격 추론](https://github.com/Physical-Intelligence/openpi/blob/main/docs/remote_inference.md) · [LeRobot 정책 확장](https://huggingface.co/docs/lerobot/main/en/bring_your_own_policies)

## 독립 센서 수신기

외부 eval PC에서 DM-TacClaw의 어안 카메라와 좌우 촉각을 받는 Python 수신기입니다. 보드의 독립 센서 스트림 서비스는 아래 [자동 시작 설정](#보드-전원-켜면-스트림-자동-시작)이 적용되어 있으면 전원을 켤 때 자동으로 실행됩니다.

## 설치와 연결 확인

```bash
git clone https://github.com/seungwon-jang/TacClaw_eval.git
cd TacClaw_eval
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

기존 eval 가상환경을 사용한다면 그 환경에서 `python -m pip install -r requirements.txt`만 실행하면 됩니다. `uv` 환경에서는 `uv venv .venv`와 `uv pip install -r requirements.txt`로 설치할 수 있습니다.

직결 설정에서 보드 주소는 `192.168.127.10`입니다. 현재 보드 설정은 eval PC의 직결 인터페이스 주소로 `192.168.127.20/24`를 사용합니다. 다른 PC를 같은 보드에 붙이면 보드에 등록된 허용 주소와 맞춰 주세요. 세 포트는 각각 별도 TCP 연결입니다.

### Eval PC 고정 IP 자동 설정 (Ubuntu / NetworkManager)

그리퍼와 직결하는 **전용 LAN 포트**에 고정 IP 프로파일을 한 번만 등록합니다. 이후 PC 재부팅이나 그리퍼 전원 재시작으로 링크가 끊겼다가 복구되면 NetworkManager가 자동으로 `192.168.127.20/24`를 적용합니다.

1. 그리퍼의 LAN 케이블(또는 USB LAN 어댑터)을 연결한 뒤 인터페이스 이름을 확인합니다.

   ```bash
   nmcli device status
   ip -br link
   ```

2. 아래 `IFACE`를 실제 그리퍼 전용 인터페이스 이름으로 변경하고 프로파일을 생성합니다. **인터넷이나 FR3에 사용하는 LAN 포트에는 적용하지 않습니다.** PC마다 인터페이스 이름이 다를 수 있습니다.

   ```bash
   IFACE=enx123456789abc  # 예시: 실제 그리퍼 전용 LAN 인터페이스로 변경
   sudo nmcli connection add type ethernet ifname "$IFACE" con-name tacclaw-direct \
     ipv4.method manual ipv4.addresses 192.168.127.20/24 \
     ipv4.never-default yes ipv6.method disabled \
     connection.autoconnect yes connection.autoconnect-priority 100
   sudo nmcli connection up tacclaw-direct
   ```

   - `ipv4.never-default yes`: 그리퍼 전용 LAN을 인터넷 기본 경로로 사용하지 않습니다. 게이트웨이와 DNS는 설정하지 않습니다.
   - `connection.autoconnect yes`: 부팅 및 케이블 재연결 시 자동 활성화합니다. 우선순위 `100`으로 같은 포트의 일반 DHCP 프로파일보다 우선 연결하도록 합니다.
   - 이미 `tacclaw-direct` 프로파일을 생성했다면 중복 생성하지 말고 아래 명령으로 설정을 갱신합니다(`IFACE`는 위와 동일하게 지정).

   ```bash
   sudo nmcli connection modify tacclaw-direct connection.interface-name "$IFACE" \
     ipv4.method manual ipv4.addresses 192.168.127.20/24 \
     ipv4.gateway "" ipv4.dns "" ipv4.never-default yes ipv6.method disabled \
     connection.autoconnect yes connection.autoconnect-priority 100
   sudo nmcli connection up tacclaw-direct
   ```

3. 고정 IP와 연결 경로를 확인합니다. `ip route get` 출력에서 `dev`가 그리퍼 전용 인터페이스, `src`가 `192.168.127.20`인지 확인합니다.

   ```bash
   nmcli -f connection.autoconnect,connection.autoconnect-priority,ipv4.method,ipv4.addresses,ipv4.never-default connection show tacclaw-direct
   ip -br -4 address
   ip route get 192.168.127.10
   ping -c 3 192.168.127.10
   ```

PC 또는 그리퍼 재부팅 후 IP가 자동으로 복구되지 않는다면 전용 포트의 링크와 프로파일을 확인하고 `sudo nmcli connection up tacclaw-direct`를 실행합니다. 같은 네트워크에 동시에 접속하는 두 PC에 동일한 `192.168.127.20` 주소를 지정하지 마세요.

### 센서 수신 확인

| 센서 | 포트 | 페이로드 |
| --- | ---: | --- |
| `camera` | `50090` | 어안 JPEG |
| `left` | `50091` | 왼쪽 촉각 변형장과 6축 힘 |
| `right` | `50092` | 오른쪽 촉각 변형장과 6축 힘 |

```bash
python tacclaw_exposure.py read-sensor camera --count 10
python tacclaw_exposure.py read-sensor left --count 10
python tacclaw_exposure.py read-sensor right --count 10
```

세 스트림의 동시 수신을 확인하려면 각 명령을 별도 터미널에서 실행하세요. 촉각 연결 직후 SDK가 기준 프레임을 준비하는 동안 패드에 하중을 가하지 마세요. 보드에서 같은 카메라를 사용하는 다른 녹화나 미리보기는 수신 전에 종료하세요.

## 보드 전원 켜면 스트림 자동 시작

기존 TacClaw 보드에는 `/opt/dataclaw/tacclaw-exposure`에 설치된 프로그램을 사용하도록 영구 systemd 서비스를 등록했습니다. 전원을 켜면 카메라와 좌우 촉각 서비스가 자동으로 시작되고 eval PC 접속을 기다립니다. 프로그램 재설치, 제조사 USB, 매번 SSH 접속은 필요하지 않습니다. 오류로 서비스 프로세스가 종료되면 3초 후 자동으로 재시작합니다.

### 처음 설정하거나 자동 시작 설정을 복구하는 방법

이 절은 보드용 프로그램(`tacclaw_exposure.py`, `tacclaw_camv.py`, 컴파일된 `tacclaw_v4l2_capture`)이 `/opt/dataclaw/tacclaw-exposure`에 이미 설치되어 있고 보드에 `cftc` 계정이 있는 경우에 적용됩니다. 다른 보드나 초기화된 보드는 먼저 보드용 프로그램을 별도로 설치해야 합니다. 기존에 설정한 보드에서는 아래 작업을 반복할 필요가 없습니다.

1. eval PC에서 저장소를 최신 상태로 만든 뒤, 서비스 파일을 보드로 복사하고 보드 관리용 SSH 인증 정보로 접속합니다. 직결 인터페이스 주소는 `192.168.127.20/24`입니다.

   ```bash
   git pull
   scp board/dataclaw-tacclaw@.service root@192.168.127.10:/tmp/dataclaw-tacclaw@.service
   ssh root@192.168.127.10
   ```

2. **보드의 SSH 터미널**에서 기존 임시 서비스가 실행 중이면 종료하고, 영구 서비스를 설치·활성화합니다. 적용 전에 다른 녹화나 미리보기는 종료합니다.

   ```bash
   for sensor in camera left right; do
     if systemctl is-active --quiet "dataclaw-tacclaw-$sensor.service"; then
       systemctl stop "dataclaw-tacclaw-$sensor.service"
     fi
   done
   install -m 0644 /tmp/dataclaw-tacclaw@.service /etc/systemd/system/dataclaw-tacclaw@.service
   systemd-analyze verify /etc/systemd/system/dataclaw-tacclaw@.service
   systemctl daemon-reload
   systemctl enable --now dataclaw-tacclaw@{camera,left,right}.service
   ```

3. 보드에서 자동 시작 등록 상태와 현재 실행 상태를 확인합니다. 각각 `enabled`와 `active`가 세 줄씩 나와야 합니다.

   ```bash
   systemctl is-enabled dataclaw-tacclaw@{camera,left,right}.service
   systemctl is-active dataclaw-tacclaw@{camera,left,right}.service
   ```

4. `exit`로 SSH를 종료하고 eval PC에서 앞 절의 `read-sensor` 명령으로 수신을 확인합니다. 전원을 다시 켰을 때도 위 상태 확인과 수신 테스트만 하면 됩니다. 카메라는 PC가 해당 스트림에 접속한 동안 열립니다.

### 수동 관리 (필요할 때만)

보드의 SSH 터미널에서 실행합니다. 자동 시작은 기본적으로 켜진 상태로 유지합니다.

```bash
# 서비스 다시 시작 (수신 중인 eval 연결은 끊어짐)
systemctl restart dataclaw-tacclaw@{camera,left,right}.service
# 서비스 로그 확인
journalctl -u 'dataclaw-tacclaw@*.service' -n 50 --no-pager
# 자동 시작을 해제하고 서비스를 종료해야 하는 경우
systemctl disable --now dataclaw-tacclaw@{camera,left,right}.service
```

## 공통 시각 기준 관측

보드-PC 시계 교환과 고정 30 Hz 읽기 전용 관측 생성기는 [평가 콘솔 사용법](EVAL_GUIDE.md#실제-측정-시각-기준-30-hz-관측-읽기-전용)을 참고하세요. FR3·모터 폭의 시간/물리 보정 전에는 정책 실행을 허용하지 않습니다.

## Eval에서 사용

```python
import socket
from tacclaw_exposure import SENSOR_PORTS, read_sensor_frame

with socket.create_connection(("192.168.127.10", SENSOR_PORTS["left"]), timeout=5) as connection:
    connection.settimeout(30)
    metadata, data = read_sensor_frame(connection)
    print(metadata["exposure_ns"], metadata["shape"], metadata["force"])
```

- **정렬하는 시각**은 `exposure_ns`입니다. 보드 `CLOCK_MONOTONIC` 기준의 노출 시작 시각을 나노초로 기록합니다. `boot_id`가 같은 스트림끼리 비교하고, eval에서 사용할 기준 시각에 가까운 샘플을 고르세요. 보드 재부팅으로 `boot_id`가 바뀌면 이전 버퍼를 비우세요.
- **촉각 배열**은 little-endian float32인 `flow_f32le`입니다. `read_sensor_frame()`이 LZ4 압축을 풀고, 일반적인 변형장 모양은 `[288, 384, 2]`입니다. NumPy를 쓰는 eval 코드에서는 `numpy.frombuffer(data, dtype="<f4").reshape(metadata["shape"])`로 읽을 수 있습니다. 6축 힘은 `metadata["force"]`에 들어 있습니다.
- **누락과 처리 지연**은 `sequence`와 `encoded_ns`로 확인합니다. 프레임 번호는 건너뛸 수 있습니다. `encoded_ns - exposure_ns`는 보드에서 관측부터 전송 준비까지의 시간입니다. 프레임 정렬에는 `exposure_ns`를 사용하세요.

센서 의존성만 설치한 환경에서는 저장소 루트에서 센서 수신기 테스트를 실행합니다.

```bash
.venv/bin/python -B -m unittest tests.test_tacclaw_exposure -v
```

[평가 환경](EVAL_GUIDE.md)이 준비되면 전체 테스트도 같은 위치에서 실행할 수 있습니다.

```bash
.venv/bin/python -B -m unittest -v
```
