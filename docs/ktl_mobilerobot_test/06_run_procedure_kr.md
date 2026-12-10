# 06. 실행 절차 (2026-12-10)

세 시험 모두 운영 화면(웹 UI, `http://192.168.1.100:8080`)의 **Scripts 탭**에서 실행한다.
스크립트 파일 위쪽의 상수를 고치고 **RUN SCRIPT** 를 누르면 된다. 파일은 누를 때마다 다시
읽는다. 목록에 스크립트가 보이지 않으면 **Refresh** 를 누른다.

| 시험 | 스크립트 | 파일 |
|---|---|---|
| 항목 1 반복위치 | `ktl_repeatability` | `src/robot_ui/plugins/ktl_repeatability.py` |
| 항목 2 위치추정 | `ktl_localization` | `src/robot_ui/plugins/ktl_localization.py` |
| 항목 3 최고속도 | `ktl_speed_test` | `src/robot_ui/plugins/ktl_speed_test.py` |

**상태: 오프라인 검사만 통과했고 로봇에서 실행한 적은 없다.** 항목 1, 2 는 지금 실행 중인
스택에서 바로 쓸 수 있다. 항목 3 은 스택을 한 번 재시작해야 한다
(`sudo systemctl restart mobile-manipulator`). 재시작 전에는 스크립트가 거절하고 그 이유를
알려 준다.

## 1. 항목 1: 반복위치 (`ktl_repeatability`)

1. 상수를 확인한다: `TAG_A = 105`, `TAG_B = 106`, `COUNT = 10`.
2. RUN. 로봇이 `TAG_A` 로 간 뒤 (세지 않음) 두 태그 사이를 왕복한다.
3. 로그에 도착마다 한 줄이 나온다:
   `#3 105 -> 106: offset (+1.2, -0.8) mm, d 1.4 mm  [2/10]`
4. 끝나면 태그별 결과와 `item 1: PASS` 또는 `FAIL` 이 나온다.

- 로봇이 충전 중이면 먼저 UNDOCK 을 보낸다.
- 먼저 측정만 해 보려면 `DRY_RUN = True`. 지금 화면에 보이는 태그의 값을 한 번 읽고
  움직이지 않는다.
- Stop 을 누르면 진행 중인 이동이 끝난 뒤 멈춘다. 바로 세우려면 STOP ALL.
- 소요 시간: 약 15 분 (추정).

## 2. 항목 2: 위치추정 (`ktl_localization`)

1. `TAGS` 에 태그 10 개를 적는다. 기본값은 작업 통로 양쪽 5 개씩이다.
2. RUN. 적힌 순서대로 한 번씩 간다.
3. 로그: `3/10 tag 107: recognised 107, offset (+0.4, +2.1) mm, d 2.1 mm`
4. 끝나면 평균과 `item 2: PASS` 또는 `FAIL` 이 나온다.

- 소요 시간: 기본 목록으로 약 30 ~ 40 분 (추정. 통로를 바꾸는 이동이 길다).

## 3. 항목 3: 최고속도 (`ktl_speed_test`)

⚠️ 이 로봇은 0.1 m/s 보다 빠르게 달린 적이 없다. 실행마다 한 사람이 비상정지 옆에 선다.

### 3.1 실행마다 하는 일

1. 로봇을 출발 지점에 둔다. 달릴 방향을 향하게 한다. 로봇 팔은 홈 자세, 리프트는 원점.
2. 로봇 **앞면**에서 앞쪽으로 빈 직선 바닥의 길이를 재서 `FREE_STRAIGHT_M` 에 적는다.
   필요한 길이는 `02` 4.5절의 표.
3. `TARGET_SPEED_MPS` 를 이번 단계의 속도로 적는다. `HOLD_S` 는 최고속도에 닿은 뒤 그
   속도를 유지할 시간(초)이다 (0 이면 닿자마자 감속, 최대 3). `ARMED = False` 인 채로 RUN.
   계획과 점검 결과가 나오고 로봇은 움직이지 않는다.
4. 경로와 그 연장선, 양옆 1 m 안에 사람과 물건이 없는지 확인한다.
5. `ARMED = True` 로 바꾸고 RUN. 5 초 카운트다운 뒤 출발한다.
6. 멈추면 줄자로 실제 이동 거리를 재서
   `log/apriltag_nav/ktl_test/speed/speed_runs.csv` 의 그 줄 `tape_distance_m` 칸에 적는다.
7. 흔들림, 소리, 로봇 팔의 요동 같은 이상이 보였으면 로그에 나온 실행 번호를
   `REJECT_RUNS` 에 적는다. 속도를 올리지 않는다.
8. 다음 실행 전에 `ARMED = False` 로 되돌려 두는 것을 권한다.

### 3.2 속도 순서

| 순서 | `TARGET_SPEED_MPS` | 횟수 |
|---|---|---|
| 1 | 0.3 | 1 회 |
| 2 | 0.5 | 2 회 |
| 3 | 0.7 | 2 회 |
| 4 | 0.85 | 2 회 |
| 5 | 1.0 | 본시험 3 회 |

앞 단계가 끝나지 않았는데 높은 속도를 적으면 스크립트가 거절한다. 실행이 끝날 때마다
로그에 다음 단계가 나온다: `next: 0.50 m/s needs 2 more clean run(s)`.

### 3.3 멈추는 방법

- Scripts 탭의 **Stop script**
- 화면의 STOP ALL
- 비상정지 버튼

셋 다 즉시 0 을 명령한다. STOP ALL 을 쓴 뒤에는 Mobile 탭의 **Clear stop latch** 를 눌러야
다음 실행이 된다.

### 3.4 결과 읽기

로그의 마지막 부분:

```
speed test 0.50 m/s: reached — measured peak 0.544 m/s, travelled 1.19 m, lateral max 3 mm
run 20261211_101500: measured peak 0.544 m/s (odom twist 0.546), travelled 1.19 m, ...
run 20261211_101500: CLEAN — counts toward the next step
```

- `reached`: 측정 속도가 목표에 닿았다.
- `at or above 1.00 m/s for 1.40 s without a break`: 측정 속도가 목표 이상이었던 가장 긴
  연속 시간. `speed_runs.csv` 의 `t_at_target_s` 칸에도 남는다.
- `NOT reached (not_reached)`: 명령을 목표의 110 % 까지 올렸는데도 닿지 못했다. 구동부가 그
  속도를 내지 못한다는 뜻이다. Navifra 에 확인이 필요하다 (O-10).
- `NOT reached (distance_limit)`: 허용 거리가 모자랐다. 빈 직선을 더 확보하거나
  `ACCEL_MPS2` 를 올린다 (0.6 까지).
- `ABORTED (yaw)` / `(lateral)`: 직선에서 벗어났다.
- `ABORTED (stop_requested)`: 누군가 멈췄다.

## 4. 시험 전에 한 번 확인할 것

| 번호 | 확인 | 방법 |
|---|---|---|
| V-01 | front_cam 의 mm 눈금 | 태그 위에 서 있는 상태에서 `ktl_repeatability` 를 `DRY_RUN = True` 로 실행해 값을 읽는다. 바퀴 옆 바닥에 표시를 하고 Mobile 탭으로 로봇을 2 ~ 3 cm 전진시킨 뒤 다시 읽는다. 표시에서 실제로 움직인 거리를 자로 재서 x 가 줄어든 양과 비교한다 (작은 이동은 명령한 만큼 가지 않으므로 명령값이 아니라 자로 잰 값과 비교한다) |
| V-02 | 주행 기록계의 눈금 | 항목 3 의 매 실행에서 줄자 거리와 `distance_m` 을 비교한다 |

## 5. 오프라인 검사

코드를 고친 뒤에는 아래 두 검사를 돌린다. 로봇 없이 돈다.

```
python3 src/apriltag_nav/tools/check_speed_test.py                              # 44
source devel/setup.bash && python3 src/robot_ui/tools/check_ktl_test.py         # 59
```
