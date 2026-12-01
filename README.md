# TacClaw Eval

외부 eval PC에서 DM-TacClaw의 어안 카메라와 좌우 촉각을 받는 Python 수신기입니다. 보드의 독립 센서 스트림 서비스를 먼저 실행하세요.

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
