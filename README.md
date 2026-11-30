# Electrolytic Tilt Sensor Reading

Raspberry Pi 4 + ADS125H02 HAT 로 electrolytic tilt sensor 를 읽는 C 프로그램입니다.
GPIO18 하드웨어 PWM 으로 센서를 1 kHz 구형파 여기(excitation)하고, 반주기마다 한 번씩
변환한 HIGH / LOW 샘플의 차이(VDIFF)로 각도를 계산합니다.

## 폴더 구성

| 경로 | 내용 |
|------|------|
| `src/read_pi4_hat_final.c` | **현재 버전.** Pi 4 용, 최종 HAT 펌웨어 (소스 헤더 기준 Rev 3 HAT) |
| `legacy/` | 이전 PCB / 실험용 코드 (`read_pi3.c`, `read_pi4.c`, `v0.1c.c`, `pi4_ads_reset_error.c`, `cmd_telnet_multi.c`, `temp_spike_reduction.c`) |

## 하드웨어 연결

| Pi GPIO | 신호 | 설명 |
|---------|------|------|
| GPIO18 | LEFT (PWM) | 하드웨어 PWM, 정확히 50 % duty. RIGHT 는 보드의 U44 (1G04)가 반전해서 생성 |
| GPIO19 | LEFT_FB | LEFT 논리 레벨 피드백(입력). 커널 타임스탬프 엣지로 각 변환의 위상(HIGH/LOW)을 판별 |
| GPIO22 / 23 | CS1# / CS2# | CS2 는 고전압 쪽 MODE4 레지스터 |
| GPIO24 | DRDY# | ADS125H02 데이터 준비(falling edge) |
| SPI0.0 | SPI | `/dev/spidev0.0`, 8 MHz, MODE 1 |

LEFT 엣지마다 XOR 엣지 검출기(1G86)가 ADS125H02 START 를 만들어 반주기당 한 번 변환합니다.
LEFT 토글이 멈추면 EXC_EN 워치독(1G123, 100 ms)이 하드웨어적으로 두 여기 출력을 Hi-Z 로 만듭니다.

## 동작 요약

- ADC: ADS125H02, 40 kSPS(sinc5), MODE1.DELAY 로 settling 대기 (기본 189 µs)
- 채널 CH1 / CH2 를 50 쌍 단위로 번갈아 측정
- 쌍마다 HIGH/LOW 를 짝지어 VDIFF 계산, MAD 기반 이상치 제거 후 평균
- 약 0.1 s 마다 리포트 생성, LPF(τ = 5 s) 후 5차 보정식 적용
- ADC 정지/통신 오류 감지 시 설정 자동 복구, 복구 불가 시 TCP 응답은 `STALE`
- 측정 스레드는 SCHED_FIFO. CSV 출력, 통계, TCP 서버, 온도 읽기는 별도 I/O 스레드에서 처리

## 빌드

```bash
gcc -O2 -Wall -Wextra -o tilt_reader src/read_pi4_hat_final.c -lm -lpthread
```

컴파일 옵션 (`-D` 로 지정):

| 매크로 | 기본값 | 의미 |
|--------|--------|------|
| `USE_REF5040` | `0` | `0` = AVDD 비율 측정(5 V 여기 전원 기준), `1` = REF5040 4.096 V 기준 |
| `ADS_GAIN_CODE` | `0x04` (게인 1) | PGA 게인 코드. 바꾸면 `ADS_GAIN_NUM`, `ADS_GAIN_DEN` 도 같이 정의해야 함 |
| `ADS_DELAY_CODE` | `0x06` (189 µs) | START 이후 settling 지연 |

## 실행

```bash
sudo ./tilt_reader [tcp_port] [freq_hz]
# 예: sudo ./tilt_reader 5005 1000   (기본값: 5005, 1000 Hz)
```

- `freq_hz` 범위는 50 ~ 2000 Hz. 27 MHz / f 가 짝수 정수여야 하고, 지연 + 변환 시간이 반주기에 들어가야 합니다.
- root 권한 필요(`/dev/mem`, GPIO, SPI, 실시간 스케줄링).

### 실행 전 Pi 설정

- SPI 활성화
- `config.txt` 에서 `dtparam=audio=off` (오디오 드라이버가 PWM 클럭을 바꿉니다)
- `dtoverlay=pwm*` 사용 금지 (커널 PWM 드라이버와 충돌)

위 조건이 맞지 않으면 프로그램이 시작을 거부합니다.

## 출력

- **stdout**: CSV (헤더 포함). 시간, 보드 온도, CH1/CH2 의 HIGH/LOW raw, VDIFF [µV], 각도 [mdeg], LPF/보정/오프셋 적용값, 스파이크 통계
- **stderr**: 시작 메시지, 샘플/오류 통계(`missed`, `drdy_to`, `tag_fail`, `adc_stall` 등), 경고

## TCP 명령 (기본 포트 5005)

`telnet <Pi 주소> 5005` 등으로 접속합니다. 최대 8 클라이언트.

| 명령 | 응답 |
|------|------|
| `#deg?` | `CH1=… mdeg,CH2=… mdeg` (LPF + 5차 보정 + 오프셋) |
| `#vol?` | `CH1=… mV,CH2=… mV` (LPF 출력) |
| `quit` / `exit` | `BYE` 후 연결 종료 |

그 밖의 응답: `NODATA`(첫 리포트 전), `STALE`(유효한 리포트가 일정 시간 없음), `BUSY`(클라이언트 초과), `ERR`(알 수 없는 명령).
