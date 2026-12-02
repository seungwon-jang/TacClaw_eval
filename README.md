# TacClaw Eval

외부 eval PC에서 DM-TacClaw의 어안 카메라와 좌우 촉각을 받는 Python 수신기입니다. 보드의 독립 센서 스트림 서비스는 아래 자동 시작 설정이 적용되어 있으면 전원을 켤 때 자동으로 실행됩니다.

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

자동 테스트는 `python -m unittest -v`로 실행합니다.
