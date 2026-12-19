# Project · TurtleBot3 자율 운반과 로봇팔 제어

[전체 실습](../README.md) · [재현 환경](../docs/REPRODUCIBILITY.md) · [검증 근거](../docs/EVIDENCE.md) · [미션 노드](ire_final_project/ire_final_project/mission.py) · [시연 실행 스크립트](ire_final_project/field_run.bash)

12월 12일 서로 다른 상자 위치에서 세 번 연속 완주했다. 그리퍼 개방 후 2초까지 113.32–133.28초가 걸렸다. [시연 영상과 시간표](#결과)

## 목표

- 13강 기말 프로젝트의 시나리오 A를 실물 TurtleBot3 Manipulation(OpenMANIPULATOR-X)으로 수행한다. 순서는 다음과 같다.
  1. 출발 전에 한국어 글 명령 두 개(“A 지점으로 가”, “C 지점으로 가”)를 로컬 LLM으로 해석한다.
  2. Start에서 A로 자율주행하고, ArUco 마커로 물체를 찾아 MoveIt으로 집는다.
  3. C로 이동해 마커 앞에 정렬하고 물체를 세워 놓는다.
- 가산점 조건 세 가지를 한 번의 시도에서 모두 노린다.
  - 인식한 목표로 MoveIt Pick·Place를 한다.
  - LLM 글 명령을 두 번 받는다.
  - Place 후 2초까지 2분 50초 안에 끝낸다.
- 시연 당일에는 명령 몇 개만으로 로봇을 띄우고 출발 전 상태를 점검한다. 실패하기 쉬운 상태(전원·컨트롤러·수신율)는 출발 전에 걸러 낸다.

## 과정

### 1. 구성

<a href="docs/project-prep/field_team_125840_candidate.yaml"><picture><source media="(prefers-color-scheme: dark)" srcset="screenshots/mission-route-dark.png"><img src="screenshots/mission-route.png" width="100%" alt="SLAM 지도에 표시한 출발점, A, 경유점 2개와 C"></picture></a>

지도는 [실물 경기장의 점유격자](ire_final_project/maps/field_125840/map.yaml)다. 점선은 주행 설정의 관측 위치와 경유점을 순서대로 연결한 안내선이다. 주행 중 실제 경로는 Nav2가 장애물을 반영해 계획한다.

| 역할 | 사용한 것 | 이 프로젝트에서 작성한 부분 |
| --- | --- | --- |
| 지도·위치 | 직접 SLAM한 12:58:40 경기장 지도, AMCL | 정지 LiDAR 스캔을 지도 벽에 맞춰 AMCL을 다시 맞추는 `relocalize()` (Start, A 출발 전, C 경유점) |
| 주행 | Nav2 (RPP 컨트롤러) | 방별 도착 좌표·경유점, 도착 재확인, C 실패 시 재시도, costmap 팽창 조정 |
| 인식 | ROBOTIS ArUco 검출기 (DICT_4X4_50, 25/50 mm), LDS-01 LiDAR | 마커 TF + LiDAR 면으로 정면 도킹, A 받침 발(foot)의 LiDAR 기울기로 직각 맞춤 |
| 조작 | MoveIt (계획) + 팔·그리퍼 컨트롤러 (실행) | 매 시도 관측값으로 파지·놓기 자세 계산, 빈손 감지와 재시도 |
| 명령 | Ollama `llama3.2:3b` | 글 → JSON 명령 변환과 단계별 검증 ([ai/command.py](ire_final_project/ai/command.py)) |
| 시연 화면 | tmux 4분할 | 브링업·카메라·스택·시작 칸, 출발 전 점검, 컨트롤러 복구 |

코스 B(SAM 2 클릭으로 물병·컵 선택)도 같은 노드에 구현했지만 최종 시연은 A로 정했다. 이 문서의 실물 근거는 A만 정리했다.

```mermaid
flowchart LR
    S["출발<br/>명령 해석"] --> A["A 파지<br/>정렬 후 집기"]
    A --> C["C 이동<br/>위치 재확인"]
    C --> D["C 놓기<br/>개방 후 2초 대기"]
```

시연 당시에는 C 접근에도 별도 점수가 있어 A 파지에 실패해도 C로 갈 수 있었다. 그래서 기록의 `DONE`만으로는 운반 성공을 판정하지 않았다. [실물 로그 판정 기준](#운반-기록-판정-기준)

**파지 실패 시 동작**

시연 후 [실물 운반 설정](docs/project-prep/field_team_125840_candidate.yaml)에서 `continue_after_a_failure`를 `false`로 지정했다. A에서 주행이나 파지에 실패하면 C로 출발하지 않는다.

| A에서 그리퍼를 닫은 뒤 | [파지 판정](ire_final_project/ire_final_project/grasp.py)과 다음 동작 |
| --- | --- |
| 관절값이 −0.20 mm 이상 | 현재 파지점에서 들어 올린다. |
| 첫 측정값이 −0.20 mm 미만 | 집게를 열고 LiDAR로 파지점을 다시 확인한 뒤 한 번 더 집는다. |
| 재시도 후에도 기준 미달 | 들어 올리기 전에 중단하고 `FAILED`로 전환한다. |
| 유효한 측정값이 없거나 수신 시간 초과 | 파지 성공으로 처리하지 않고 중단한다. |

변경한 판정은 [모의 입력과 저장 로그](test_check_mission.py)로 검사했다. 아래 실물 기록은 변경 전 주행이다.

### 2. 주요 코드

[실행 순서](ire_final_project/ire_final_project/mission.py#L2825-L2942)에서 A와 C의 주행, 관측, 도킹, 팔 동작을 차례로 호출한다. [도착 판정](ire_final_project/ire_final_project/mission.py#L567-L580)은 지도 좌표를 받았을 때 목표까지의 거리를 검사한다. 좌표를 받지 못하면 이 검사를 건너뛴다.

| 파일 | 내용 |
| --- | --- |
| [mission.py](ire_final_project/ire_final_project/mission.py) | 상태 기계, Nav2·MoveIt·그리퍼 호출, 마커·LiDAR 도킹, AMCL 재맞춤, A 직각 맞춤(`square_to_a_foot`) |
| [geometry.py](ire_final_project/ire_final_project/geometry.py) · [tracker.py](ire_final_project/ire_final_project/tracker.py) | 마커 자세·법선 계산, 관측 유지 |
| [project.launch.py](ire_final_project/launch/project.launch.py) | 지도·Nav2(RPP)·MoveIt·RViz 실행, 프로필의 costmap 값 적용 |
| [field_team_125840_candidate.yaml](docs/project-prep/field_team_125840_candidate.yaml) | 실물 경기장 프로필: 방 좌표, 경유점, 팽창 반경 0.20 m, 마커 크기, 그리퍼 값 ([기본 실측값](docs/project-prep/field_team_measured.yaml)을 이어받음) |
| [demo_check.py](ire_final_project/tools/demo_check.py) | 출발 전 점검: Pi 저전압, 컨트롤러 5개, 토픽 수신율, LiDAR 흔들림, Nav2, Ollama |
| [demo/](ire_final_project/demo/) | 4분할 화면, Pi 브링업·카메라 SSH, 꺼진 컨트롤러만 다시 켜는 [fix_controllers.sh](ire_final_project/demo/fix_controllers.sh), 선택형 [카메라 창](ire_final_project/demo/camera_view.py) |
| [sim_demo.bash](ire_final_project/sim_demo.bash) · [sim/](ire_final_project/sim/) | 같은 지도로 만든 Gazebo 연습장, 물체 위치 추첨과 결과 판정 |

### 3. 실물에서 고친 문제

| 증상 | 원인 | 처리 |
| --- | --- | --- |
| 브링업이 중간에 죽고 LiDAR가 느리게 돈다 | Pi 5 V 저전압 (`throttled` 0x1/0x4) | 전원 연결을 바꾸고, 점검에서 5회 중 과반이 저전압이면 FAIL |
| 일부 컨트롤러가 꺼진 채 남는다 | 느린 Pi·Wi-Fi에서 spawner가 시간 초과로 종료 | `field_run.bash fix`: 꺼진 것만 load → configure → activate |
| 노트북 카메라 창을 켜면 C 주행이 120 s 시간 초과 | 구독자마다 Pi가 영상을 한 번 더 보내 joint/odom이 2.5 → 1.0 Hz로 떨어짐 | 카메라 창은 `IRE_VIEW=1`일 때만 켬 |
| Start→A에서 0.3 ms 만에 “도착” | Nav2가 출발 직후 성공을 돌려줌 (원인 미확인) | 성공 후 지도 위치가 목표에서 0.45 m 넘게 떨어져 있으면 다시 보냄 |
| 칸막이 틈에서 C로 가며 제자리 회전 반복 | costmap 팽창 영역이 통로를 거의 막음 | 팽창 반경 0.20 m, cost scaling 6.0 |
| C 주행 시간 초과·중단 | AMCL 오차 누적 | 정지 → 정지 스캔으로 AMCL 재맞춤 → 경유점 없이 한 번 더 |
| A에서 몸체가 기울어 한쪽 집게가 물체에 걸릴 뻔함 | 마커 법선만으로는 몇 도 오차가 남음 | LiDAR로 받침 발의 앞면 기울기를 구해 2–8.6°이면 제자리에서 돌려 맞춤 |
| 집은 줄 알았는데 빈손으로 C까지 감 | LiDAR 노이즈·물체 배치로 파지점이 어긋남, 빈손 판정 기준이 느슨함 | 닫힌 집게 관절값으로 빈손을 감지해 다시 집고, A의 빈손 판정값을 −1.2 mm에서 −0.2 mm로 조정 |
| A 파지 직후 후진 단계에서 `FAILED`로 멈춤 | 보조배터리 선이 LiDAR 뒤쪽에 잡혔고, 빔 하나만 가까워도 뒤가 막혔다고 판정 | 선을 묶고, 뒤쪽 빔이 두 개 이상 가까울 때만 막힘으로 판정 |
| A→C 주행에서 앞뒤로 느리게 움직임 (RPP 충돌 경고 148회) | 몸체에 붙은 같은 선이 costmap 장애물로 들어감 | LiDAR에서 0.25 m 안의 점은 costmap 장애물에서 제외 (`obstacle_min_range`) |
| RViz 2D Pose Estimate가 첫 주행에서만 정확함 | 손으로 찍는 자세의 위치·각도 오차 | 출발 직전 정지 스캔을 지도 벽에 맞춰 AMCL을 다시 설정 (`relocalize_start`) |
| 주행 중 odometry 시간 초과로 미션 중단 | Wi-Fi로 오던 로봇 데이터가 몇 초 끊김 | 실물에서는 멈춘 뒤 최대 8초 더 기다렸다가 이어서 진행 (`data_gap_wait`) |

<details>
<summary>설치·빌드·실행 방법</summary>

### 4. 빌드와 실행

**사전 조건**

- Ubuntu 22.04, ROS 2 Humble
- `~/ire_ws` 작업공간: ROBOTIS `turtlebot3_manipulation`과 `turtlebot3_home_service_challenge`(ArUco 검출기·도구)를 빌드해 둔다.
- AI 환경은 노트북에서 Ollama `llama3.2:3b`와 프로젝트 Python 의존성을 사용한다. 실물 실행기는 기본으로 `~/Desktop/mission4/week12_env.bash`를 읽는다. 다른 PC에서는 시연 창을 열기 전에 `export IRE_AI_ENV="/실제/경로/활성화.bash"`로 준비한 환경 스크립트를 지정한다.
- Gazebo에서 `--text-route`로 연습할 때는 [sim_demo.bash](ire_final_project/sim_demo.bash)가 `~/miniconda3`의 conda 환경 `ire_ai`를 활성화한다. YOLO·SAM 2 가중치는 기본으로 `~/ai_weights`에서 읽는다.
- Pi: SSH 별칭 `mapping-robot`. 다르면 `IRE_PI_HOST`로 지정한다. Pi 홈에 카메라 보정 파일 `pi_camera_320x240.yaml`을 둔다.
- Pi 브링업([pi_bringup.sh](ire_final_project/demo/pi_bringup.sh))은 팀 키트에 있던 `~/turtlebot3_ws`, `~/lecture05-repair_ws`, `~/lecture05-setup/preflight-robot.sh`를 사용한다. 다른 로봇에서는 이 스크립트의 명령을 해당 로봇의 브링업으로 바꾼다.

저장소 루트에서 아래 명령을 실행한다. 이어지는 실물·Gazebo 명령도 같은 패키지 디렉터리에서 실행한다. 실물 프로필은 패키지 옆의 `../docs/project-prep/`에서 읽는다.

```bash
cd week13_project/ire_final_project
source /opt/ros/humble/setup.bash
source ~/ire_ws/install/setup.bash
colcon build --base-paths . --packages-select ire_final_project --symlink-install
```

**실물 시연 (4분할 화면)**

```bash
bash ./field_run.bash panes
```

| 칸 | Enter를 누르면 | 다음으로 넘어가는 조건 |
| --- | --- | --- |
| ① PI BRINGUP | Pi에 SSH 접속 → preflight → 브링업 | 팔이 접히고 컨트롤러 5개 active |
| ② PI CAMERA | 카메라 15 fps (노트북 창은 기본으로 끔) | 영상 수신 |
| ③ NAV2·MOVEIT·RVIZ | 스택과 RViz | RViz **2D Pose Estimate**로 Start 자세 지정 |
| ④ START | 출발 전 점검 → `A 지점으로 가` → `C 지점으로 가` → 출발 | 빨간 `[FAIL]`이 없으면 진행 (노란 `[주의]`는 진행 가능) |

점검에 `[FAIL] 컨트롤러`가 나오면 ④에서 `bash field_run.bash fix`를 실행한다. 화면을 완전히 끄려면 `tmux -L ire_demo kill-server`를 실행한다(브링업을 끌 때는 팔을 받친다).

**Gazebo 연습 (로봇 없이)**

```bash
IRE_DEMO_ARENA=field_125840 bash ./sim_demo.bash A --text-route
```

ROS 도메인 83과 Gazebo 포트 11467을 사용하며, 실물 도메인(4)과 분리된다. 장애물 위치, A·C 상자의 좌우 ±10 cm 이동은 매번 새로 추첨한다.

</details>

## 결과

### 촬영한 두 주행

| 2026-12-09 12:05 · 117.01 s | 2026-12-07 12:13 · 125.42 s |
| :---: | :---: |
| [<img src="screenshots/sequence-20261209.jpg" width="420" alt="12-09 주행: 출발, A 파지, 운반, C 놓기">](results/videos/run_20261209.mp4?raw=true) | [<img src="screenshots/sequence-20261207.jpg" width="420" alt="12-07 주행: A 파지에서 C 놓기까지">](results/videos/run_20261207.mp4?raw=true) |
| [MP4 받기 (720×1280, 2:01)](results/videos/run_20261209.mp4?raw=true) · [로그](results/logs/run_20261209_1205.log) | [MP4 받기 (720×1280, 2:12)](results/videos/run_20261207.mp4?raw=true) · [로그](results/logs/run_20261207_1213.log) |

12-09 오후에 넣은 도착 재확인·C 재시도·팽창 반경 축소·A 직각 맞춤은 영상 뒤에 추가했다. 12월 12일에는 출발 자세 보정과 통신 끊김 대기 등을 추가했다. 이 버전의 실물 결과는 아래 로그 세 건에 남아 있다.

원본 MOV(1080p HEVC)는 [GitHub Release `project-final`](https://github.com/ktw25079/Intelligent_Robot_Practice/releases/tag/project-final)에 올렸다.

| A 마커 앞 파지 | 운반 | C 놓기 |
| :---: | :---: | :---: |
| <img src="screenshots/a-grasp.jpg" width="220" alt="A 받침의 물체를 집는 그리퍼"> | <img src="screenshots/carry.jpg" width="220" alt="물체를 들고 C로 가는 로봇"> | <img src="screenshots/c-place.jpg" width="220" alt="C 상자 위에 세운 물체"> |

### 운반 기록 판정 기준

시연 당시 두 번째 파지에도 실패하면 경고를 남기고 이동할 수 있었다. 파지를 생략했거나 재시도 후에도 빈손인 기록은 운반 시간표에서 제외했다. [시연 당시 코드](https://github.com/ktw25079/Intelligent_Robot_Practice/blob/c3ff7751e71e76f75cf12921e3d8a93ebc74a2ff/week13_project/ire_final_project/ire_final_project/mission.py#L2704-L2723)

[로그 검사](check_mission.py)는 파지 확인 → 들어 올리기 → C 이동 → 놓기 자세 → 그리퍼 열기 → 2초 대기 → 후퇴 순서를 검사한다. 제한 시간은 그리퍼 개방 후 2초까지다. 아래 관절값은 집게를 닫은 뒤 기록한 값으로, 양쪽 손가락 사이의 실제 폭과 다르다.

| 12월 12일 상자 위치 | 파지 시 관절값 | 개방 후 2초까지 | 170초까지 여유 |
| --- | ---: | ---: | ---: |
| [바깥쪽](results/logs/run_20261212_2126.log) | 0.71 mm | 133.28초 | 36.72초 |
| [가운데](results/logs/run_20261212_2129.log) | 0.76 mm | 127.20초 | 42.80초 |
| [안쪽](results/logs/run_20261212_2134.log) | 0.78 mm | 113.32초 | 56.68초 |

[실물 설정](docs/project-prep/field_team_125840_candidate.yaml#L27)에서 빈손 판정 기준은 −0.20 mm다. 세 번 모두 첫 파지의 관절값이 이 기준보다 0.91~0.98 mm 높아 [재시도](ire_final_project/ire_final_project/mission.py#L2707-L2720)를 실행하지 않았다. 이 세 건으로는 재시도의 성공률이나 물체를 놓은 뒤의 직립 상태를 판단할 수 없다.

<details>
<summary>저장된 6건과 실패 사례 검사</summary>

이 폴더에서 Python 3.10 이상으로 실행한다. ROS나 실물 장비는 필요 없다. 이전 버전의 로그도 최종 빈손 기준으로 다시 비교한다.

~~~bash
python3 check_mission.py
python3 test_check_mission.py
~~~

[회귀 테스트](test_check_mission.py)는 첫 파지 성공, 재시도 성공과 실패, 판정 경계값, 잘못된 관절값과 수신 시간 초과를 모의한다. 저장 로그에서는 재시도 시 닫기 → 빈손 판정 → 열기 → 다시 닫기 순서를 요구한다. 들기·개방 누락, 제한 시간 초과, ROS 시간과 시스템 경과 시간의 0.01초 초과 차이도 검사한다.

</details>

### 시간 (미션 노드 로그)

<a href="results/mission_timing.json"><picture><source media="(prefers-color-scheme: dark)" srcset="screenshots/mission-time-dark.png"><img src="screenshots/mission-time.png" width="100%" alt="TurtleBot3 자율 운반 6건의 구간별 시간 및 170초 제한선"></picture></a>

모든 시간의 단위는 초(s)다. 팔을 접고 미션 타이머를 시작한 시점부터 그리퍼를 열고 2초가 지날 때까지를 제한 시간 170초와 비교했다. 후퇴 완료는 같은 시작점부터 팔을 다시 접기까지다.

| 실행 | 개방 후 2초 | 후퇴 완료 | A 이동 | A 파지 | C 이동 | C 놓기 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [12-07 12:13 (영상)](results/logs/run_20261207_1213.log) | **125.42** | 129.84 | 13.5 | 37.1 | 40.6 | 32.2 |
| [12-09 12:05 (영상)](results/logs/run_20261209_1205.log) | **117.01** | 121.23 | 13.8 | 50.0 | 14.3 | 36.9 |
| [12-09 13:30 (최종 점검)](results/logs/run_20261209_1330.log) | **124.55** | 131.91 | 13.8 | 57.5 | 22.4 | 28.9 |
| [12-12 21:26 (상자 바깥쪽)](results/logs/run_20261212_2126.log) | **133.28** | 137.73 | 15.8 | 46.7 | 41.8 | 27.0 |
| [12-12 21:29 (상자 가운데)](results/logs/run_20261212_2129.log) | **127.20** | 131.19 | 15.7 | 50.2 | 28.6 | 30.7 |
| [12-12 21:34 (상자 안쪽)](results/logs/run_20261212_2134.log) | **113.32** | 117.78 | 15.8 | 44.5 | 22.0 | 29.0 |

A 이동은 타이머 시작부터 A 탐색 직전까지로, 12월 12일에는 출발 위치 보정이 포함된다. A 파지와 C 놓기는 각각 탐색과 도킹을 포함한다. A 파지에는 C로 출발하기 전 자세 보정과 회전도 들어간다. 구간별 시간은 로그의 시각 차이를 구한 뒤 반올림했고, 개방 후 대기 약 2초는 그래프에 따로 표시했다.

### 12월 12일에 어느 단계에서 시간이 달라졌나

상자 위치를 바꾼 세 주행에서 단계별 소요 시간의 최솟값과 최댓값을 비교했다.

| 구간 | 최단 (s) | 최장 (s) | 차이 (s) |
| --- | ---: | ---: | ---: |
| 위치 보정과 A 이동 | 15.72 | 15.83 | 0.10 |
| A 파지 | 44.55 | 50.15 | 5.60 |
| C 이동 | 21.95 | 41.82 | **19.86** |
| C 놓기 | 26.97 | 30.71 | 3.75 |

차이는 반올림 전 시각으로 계산했다. 세 번 모두 A 파지에 가장 오래 걸렸고, 최장·최단 시간 차이는 C 이동에서 가장 컸다. 상자 위치와 경로가 달라 주행 시간 차이만으로 보정 효과를 추정할 수 없다.

[단계별 기록](results/mission_timing.json) · [원본 로그로 시간 계산](plot_mission.py)

<details>
<summary>로그와 지도에서 그림 다시 만들기</summary>

이 폴더에서 맑은 고딕 또는 Noto Sans CJK KR 등 한글 글꼴을 사용할 수 있는 Python 환경으로 실행한다.

~~~bash
python3 -m pip install matplotlib numpy Pillow PyYAML
python3 plot_mission.py
~~~

</details>

12월 9일 13시 30분에는 A에서 −7.2° 회전해 정렬했다. 파지 후 그리퍼 관절값(0.90 mm)이 빈손 기준보다 커서 물체를 쥔 것으로 판정했다. 12-12 세 실행에서는 출발 전 AMCL 재설정이 매번 적용됐다(지도 벽에 맞는 LiDAR 점의 비율이 차례로 66% → 96%, 63% → 96%, 68% → 94%). 바깥쪽·안쪽 실행은 받침 발 기울기(−10.9°, −20.6°)가 직각 맞춤 한계 9°를 넘어 맞춤을 건너뛰었지만 파지는 성공했다.

### 해석 범위

- 12-09에는 7번 실행해 4번 완주했다. 실패 3번의 원인은 다음과 같고, 각각 위 표의 처리를 넣은 뒤 다시 실행했다.
  - Nav2의 가짜 도착으로 A를 건너뜀.
  - 카메라 창 때문에 C 주행이 시간 초과.
  - 빈손으로 C까지 감.
- 12-12에는 A·C 상자를 바깥쪽 → 가운데 → 안쪽으로 옮겨 가며 세 번 연속 완주했다. 그 전 같은 날 시도에서는 위 표의 후진 막힘과 데이터 끊김으로 멈춘 적이 있다.
- 반복 성공률을 따로 측정하지는 않았다.
- 영상과 로그는 프레임 단위로 동기화하지 않았다. 물체가 C에서 2초 동안 서 있었는지는 영상으로 판정한다.
- 시연 때는 A 물체를 마커보다 약간 오른쪽에 두는 것이 안전하다. 최종 실행에서도 왼쪽 집게의 여유가 작았다.
- Gazebo 연습장은 실물 지도의 벽과 사진으로 추정한 상자 치수로 만들었다. 질량·마찰은 실물과 다르다.
