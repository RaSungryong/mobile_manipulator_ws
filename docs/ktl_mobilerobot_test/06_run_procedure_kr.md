# 06. 실행 절차 (2026-12-14 세 항목 실행 확인)

세 시험 모두 운영 화면(웹 UI, `http://192.168.1.100:8080`)의 **Scripts 탭**에서 실행한다.
스크립트 파일 위쪽의 상수를 고치고 **RUN SCRIPT** 를 누르면 된다. 파일은 누를 때마다 다시
읽는다. 목록에 스크립트가 보이지 않으면 **Refresh** 를 누른다.

| 시험 | 스크립트 | 파일 |
|---|---|---|
| 항목 1 반복위치 | `ktl_repeatability` | `src/robot_ui/plugins/ktl_repeatability.py` |
| 항목 2 위치추정 | `ktl_localization` | `src/robot_ui/plugins/ktl_localization.py` |
| 항목 3 최고속도 | `ktl_speed_test` | `src/robot_ui/plugins/ktl_speed_test.py` |

**상태: 세 스크립트 모두 로봇에서 실행했다 (항목 3 은 2026-12-10 과 12-14, 항목 1, 2 는 12-14).**
시험이 끝나면 결과 문서가 만들어지고 `http://<로봇 주소>:8080/ktl/` 에서 열린다 (1.4, 2.1, 3.5절).
ㄱ자 자세 경유 규칙과 `/ktl/` 주소는 2026-12-14 의 스택 재시작으로 적용돼 있다.

## 1. 항목 1: 이송 반복위치 (`ktl_repeatability`)

2026-12-14 에 방식이 바뀌어 스크립트를 다시 썼고 (`05` D-11 ~ D-13, `02` 2절) 그날 로봇에서
실행했다. **팔이 움직이는 스크립트다.** 정반 위의 물건이 바뀌었으면 한 사람이 비상정지 옆에 선다.

### 1.1 한 번만 하는 준비

1. 접힌 홈 자세와 작업 자세 사이를 ㄱ자 직각 자세로 거쳐 가는 규칙(D-13)이 적용돼 있는지 본다.
   `arm_node` 로그에 `home via pose … every move out of / back into the folded home passes
   through it` 가 있으면 적용된 것이다 (2026-12-14 16:05 의 재시작부터 적용돼 있다).
2. 정반 위에 측정용 태그 두 장(25, 26 번, 60 mm)을 움직이지 않게 고정한다.
3. P1 을 저장한다.
   - `GOTO 106` (또는 105) 로 로봇을 세운다. front_cam 화면에 그 태그가 보여야 한다.
   - Arm 탭에서 팔을 조그로 옮겨 hand_cam 화면 가운데쯤에 25 번 태그가 오게 한다.
   - Claude 에게 "지금 자세를 P1 지점으로 지정해줘" 라고 하거나 직접 실행한다:
     `source devel/setup.bash && python3 src/robot_ui/tools/ktl_teach_point.py P1`
   - 저장된 내용(정지 태그, 팔 끝 위치, 태그가 보인 위치와 거리)이 출력된다.
4. 같은 방법으로 26 번 태그 위에서 P2 를 저장한다 (`… ktl_teach_point.py P2`).
5. 저장된 지점은 `python3 src/robot_ui/tools/ktl_teach_point.py --show` 로 본다. 파일은
   `src/apriltag_nav/config/ktl_tcp_points.yaml` 이다. 다시 저장하면 덮어쓴다.

저장 도구는 듣기만 하고 아무것도 움직이지 않는다. 팔이 홈 자세이거나, 로봇이 움직이고
있거나, front_cam 에 정지 태그가 안 보이거나, hand_cam 에 해당 태그가 안 보이면 저장하지
않고 이유를 알려 준다.

리프트 높이를 바꾸거나 태그를 옮기면 지점을 다시 저장한다.

### 1.2 실행

1. 팔은 어디에 있어도 된다. 홈 자세가 아니면 스크립트가 먼저 이동 높이(저장된 지점 + 50 mm)까지
   수직으로 올린 뒤 홈 자세로 보낸다 (ㄱ자 자세 경유). 이 이동이 실패하면 주행하지 않고 끝난다
   (2026-12-14, D-17). `DRY_RUN = True` 에서는 팔을 움직이지 않는다.
2. `DRY_RUN = True` (기본값) 로 RUN. 아무것도 움직이지 않고 아래가 나온다.
   - 저장된 P1, P2
   - 105, 106 각각에서 팔 끝이 가야 할 위치와 팔 범위 점검 결과 (`OK` / `OUT OF BOUNDS`)
3. `DRY_RUN = False` 로 바꾸고 RUN. 로봇이 105 로 간 뒤 (세지 않음) 106, 105, 106 … 순서로
   다섯 번씩 방문한다. 정지할 때마다 팔이 홈 → ㄱ자 자세 → P1 → P2 → ㄱ자 자세 → 홈으로 움직인다.
4. 로그에 측정마다 한 줄이 나온다:
   `visit 3 stop 106 P1: tag 25 at (+12.31, -19.84) mm, range 144 mm  [2/5]`
5. 끝나면 지점별 결과와 `item 1: PASS` 또는 `FAIL` 이 나온다:
   `P1: n 10, deviation 1.84 mm (max 3.10); stop 106 alone 0.61 mm, stop 105 alone 0.72 mm, between the two stops' means 3.4 mm`

- 로봇이 충전 중이면 먼저 UNDOCK 을 보낸다.
- Stop 을 누르면 진행 중인 동작이 끝난 뒤 멈추고, 그 뒤로는 아무것도 움직이지 않는다
  (팔이 정반 위에 남을 수 있다). 바로 세우려면 STOP ALL.
- 팔 이동이 실패하면 시험이 끝나고 팔은 그 자리에 남는다. Arm 탭에서 상태를 보고
  Arm home pose 로 되돌린다.
- 소요 시간: 약 12 분 (2026-12-14, 10 번 방문).

### 1.3 결과 읽기

- `deviation`: 그 지점의 10 개 값이 평균 위치에서 떨어진 거리의 평균. 두 지점의 평균이
  10 mm 이하면 합격.
- `stop 106 alone` / `stop 105 alone`: 한 정지 위치에서만 본 흩어짐.
- `between the two stops' means`: 106 에서 갔을 때와 105 에서 갔을 때 팔 끝이 놓이는 위치의
  차이. 이 값이 크고 정지 위치별 값이 작으면, 오차는 반복성이 아니라 정지 위치에 따라
  달라지는 일정한 오차다.

### 1.4 결과를 보여 주는 문서 (사진에서 다시 계산)

시험이 끝나면 스크립트가 스스로 문서를 만들고 로그에 주소를 적는다
(`report: … (browser: http://<robot>:8080/ktl/<시험 이름>/report.html)`). 브라우저에서
**`http://<로봇 주소>:8080/ktl/`** 를 열면 만든 문서의 목록이 나온다 (웹 UI 와 같은 주소, 같은 포트).

지난 시험의 문서를 다시 만들 때는 로봇 PC 에서:

```bash
source devel/setup.bash
python3 src/robot_ui/tools/ktl_tcp_report.py            # 가장 최근의 항목 1 시험
python3 src/robot_ui/tools/ktl_tcp_report.py <사진 폴더>  # 지정한 시험
```

사진 폴더(`results/ktl_test/<시험 이름>/`)에 `report.html` 한 파일과 `report_values.csv` 가 생긴다.
`report.html` 은 인터넷 없이 브라우저로 열리고, 다른 PC 로 복사해도 그대로 보인다. 들어 있는 것:
판정, 지점별 편차 표, 태그 중심의 분포 그림 (기준 10 mm 원과 함께, 확대 그림 따로), 검출한 태그를
그려 넣은 사진 전부, 사진별 값.

문서는 시험 중에 로봇이 적은 숫자를 쓰지 않는다. 저장된 사진마다 태그를 다시 검출해 계산한다
(렌즈 왜곡 보정 포함, 태그 한 변 60 mm 기준). 시험 기록이 있으면 사진별로 "시험 중 기록" 과의 차이를
함께 보여 준다. 2026-12-14 시험: 다시 계산한 결과 1.10 mm, 사진별 차이 최대 0.03 mm.
태그 크기가 다르면 `--tag-size`, 기준이 다르면 `--limit`.

`/ktl/` 주소는 2026-12-14 에 웹 UI 에 추가했다. 그 뒤 스택을 한 번 재시작해야 열린다.

## 2. 항목 2: 위치추정 (`ktl_localization`)

1. `TAGS` 에 태그 10 개를 적는다. 기본값은 작업 통로 양쪽 5 개씩이다.
2. RUN. 적힌 순서대로 한 번씩 간다.
3. 로그: `3/10 tag 107: recognised 107, offset (+0.4, +2.1) mm, d 2.1 mm`
4. 끝나면 평균과 `item 2: PASS` 또는 `FAIL` 이 나온다.

- 소요 시간: 한 통로의 이웃한 태그 10 개로 약 5 분 (2026-12-14). 통로를 바꾸는 태그를 넣으면 더 걸린다.

### 2.1 결과를 보여 주는 문서 (사진에서 다시 계산)

2026-12-14 부터 시험은 태그마다 정지한 뒤 front_cam 사진 한 장을 저장한다
(`results/ktl_test/<시험 이름>/t03_tag107.png` = 세 번째로 간, 명령한 태그 107). 같은 폴더의
`camera.yaml` 은 그때의 카메라 값(초점거리, 렌즈 왜곡, 기울기 보정값)이다. 문서는 이 둘로 만든다.

시험이 끝나면 스크립트가 스스로 문서를 만들고 로그에 주소를 적는다. 브라우저에서
**`http://<로봇 주소>:8080/ktl/`** 를 열면 목록에 나온다 (1.4절과 같다).

지난 시험의 문서를 다시 만들 때는 로봇 PC 에서:

```bash
source devel/setup.bash
python3 src/robot_ui/tools/ktl_loc_report.py            # 가장 최근의 항목 2 시험
python3 src/robot_ui/tools/ktl_loc_report.py <사진 폴더>  # 지정한 시험
```

들어 있는 것: 판정 (거리 평균, 기준, 인식한 태그 = 명령한 태그의 수), 태그별 거리 막대 그림, 시야
중심을 원점으로 한 태그 중심의 위치 그림 (기준 10 mm 원과 함께, 확대 그림 따로), 사진 전부 (시야 중심
십자, 기준 10 mm 원, 검출한 태그를 그려 넣음), 태그별 값.

문서는 시험 중에 로봇이 적은 숫자를 쓰지 않는다. 사진마다 태그를 다시 검출하고, 스택이 하는 것과 같은
보정(렌즈 왜곡, 카메라 기울기, 렌즈 높이)을 거쳐 시야 중심에서 태그 중심까지의 거리를 구한다. 시야
중심에 가장 가까운 태그의 번호를 "인식한 태그" 로 본다. 2026-12-14 에 실제 카메라로 확인했다: 같은
순간의 사진에 대해 스택이 낸 값과 0.0001 mm 안에서 같다 (6 장).

`camera.yaml` 이 없는 폴더(2026-12-14 이전의 시험, 사진을 저장하지 않은 시험)로는 문서를 만들 수 없다.

## 3. 항목 3: 최고속도 (`ktl_speed_test`)

⚠️ 평소 운용 속도(0.1 m/s)의 10 배로 달린다. 실행마다 한 사람이 비상정지 옆에 선다. 주행 중 Stop 이나
비상정지를 눌렀을 때의 정지 거리는 아직 재지 않았다.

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
| 4 | 1.0 | 본시험 3 회 |

(처음 계획에는 0.85 m/s 단계가 있었다. 2026-12-10 에 건너뛰기로 했다, D-09. 위 순서는 모두 마쳤다.)

1.0 m/s 를 1 초 유지(`HOLD_S = 1.0`)하려면 `FREE_STRAIGHT_M` 이 7.3 이상이어야 한다. 그보다 작으면
거절된다.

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

### 3.5 주행 로그와 속도 그래프 (시험관 확인용)

2026-12-14 부터 주행이 끝나면 스크립트가 두 가지를 한다.

1. **주행 로그를 로그 창에 출력한다.** 0.5 초 간격으로 시각, 구간, 명령 속도, 측정 속도, 이동 거리가
   나오고, 측정 속도가 1 m/s 이상인 줄에는 `*` 가 붙는다. 마지막 줄에 측정 최고속도, 1 m/s 이상으로
   끊김 없이 달린 시간, `1 m/s REACHED` 또는 `NOT reached` 가 나온다.
2. **결과 문서를 만든다.** `results/ktl_test/<주행 이름>_speed/report.html`. 브라우저에서
   **`http://<로봇 주소>:8080/ktl/`** 의 목록에 "항목 3 — 최고속도" 로 나온다. 들어 있는 것: 측정 최고속도와
   판정 (1 m/s 달성 / 미달), 속도 그래프 (측정 속도와 명령 속도, 기준 1 m/s 점선, 기준 이상이었던 구간을
   칠함, 가속 · 유지 · 감속 구간 표시, 마우스를 올리면 그 순간의 값), 주행 요약, 0.1 초 간격의 주행 로그 표,
   전체 기록 파일(`drive_log.csv`, 0.02 초 간격) 링크.

측정 속도는 주행 기록계(바퀴 회전으로 잰 위치)가 0.2 초 동안 나아간 거리를 그 시간으로 나눈 값이다.
명령 속도가 아니다.

지난 주행의 문서를 다시 만들거나 로그를 다시 볼 때는 로봇 PC 에서:

```bash
source devel/setup.bash
python3 src/robot_ui/tools/ktl_speed_report.py                   # 가장 최근 주행
python3 src/robot_ui/tools/ktl_speed_report.py 20261210_203929   # 지정한 주행
python3 src/robot_ui/tools/ktl_speed_report.py --all             # 기록된 모든 주행
```

2026-12-10 의 1.0 m/s 주행 두 번은 문서를 만들어 두었다 (`…_202953_v1.00_speed`: 최고 1.073 m/s,
`…_203929_v1.00_speed`: 최고 1.065 m/s, 1 m/s 이상 1.36 초).

## 4. 시험 전에 한 번 확인할 것

| 번호 | 확인 | 방법 |
|---|---|---|
| V-01 | front_cam 의 mm 눈금 | 태그 위에 서 있는 상태에서 운영 화면 front_cam 영상의 `offset: (x mm, y mm)` 을 읽는다. 바퀴 옆 바닥에 표시를 하고 Mobile 탭으로 로봇을 2 ~ 3 cm 전진시킨 뒤 다시 읽는다. 표시에서 실제로 움직인 거리를 자로 재서 x 가 줄어든 양과 비교한다 (작은 이동은 명령한 만큼 가지 않으므로 명령값이 아니라 자로 잰 값과 비교한다) |
| V-02 | 주행 기록계의 눈금 | 항목 3 의 매 실행에서 줄자 거리와 `distance_m` 을 비교한다 |

## 5. 오프라인 검사

코드를 고친 뒤에는 아래 검사를 돌린다. 로봇 없이 돈다.

```
python3 src/apriltag_nav/tools/check_speed_test.py                              # 44
source devel/setup.bash && python3 src/robot_ui/tools/check_ktl_test.py         # 73 (항목 2, 3, 결과 문서)
python3 src/robot_ui/tools/check_ktl_tcp_repeat.py                              # 37 (항목 1)
python3 src/apriltag_nav/tools/check_scan_progress.py                           # 285 (ㄱ자 자세 경유 포함)
python3 src/robot_ui/tools/check_web_ui.py                                      # 186 (운영 화면)
```
