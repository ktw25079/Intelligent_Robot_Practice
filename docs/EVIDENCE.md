# 검증 근거와 해석 범위

[저장소 첫 화면](../README.md) · [재현 안내](REPRODUCIBILITY.md)

화면은 실행 상태, 로그·데이터는 관찰값, 테스트는 정해진 조건에서의 코드 동작을 보여 준다. 서로 다른 실습·입력·환경의 결과를 같은 검증으로 취급하지 않는다.

공개본에서는 실습 PC의 계정·개인 경로와 기기명을 생략했다. 캡처는 해당 제목 표시줄을 잘랐고, 사각 순찰 영상은 터미널의 기기명 부분을 가렸다.

## 실습별 근거

| 실습 | 확인 방법과 원본 | 확인한 내용 | 해석 범위 |
| --- | --- | --- | --- |
| week02 | [동시 실행 화면](../week02/screenshots/talker-listener.png) · [9월 발행 로그](../week02/results/talker.log) · [9월 수신 로그](../week02/results/listener.log) | 12월 재실행에서 메시지 1~5가 두 터미널에 같은 순서로 표시됐다. | 두 날짜 모두 ROS 2 기본 데모를 실행했다. |
| week03 | [로그](../week03/results/listener.log), [rqt_graph](../week03/screenshots/rqt_graph_202302200.png) | 학번 노드·토픽으로 메시지 전달 | 지연·처리량 벤치마크는 수행하지 않음 |
| Mission 1 | [검사 JSON](../week04_mission1/results/patrol_demo_verification.json), [시연 영상](../week04_mission1/results/patrol_demo_2laps.mkv?raw=true), [수치 시험](../week04_mission1/mission1_202302200/test/test_square_motion.py) | 두 바퀴, 직진·회전 중 정지·재개; 각 2초 정지 관측 | 서비스 응답 후 0.4초 안정화 뒤 측정. 정지 응답 지연이나 실물 성능은 측정하지 않음 |
| Mission 2 | [컨트롤러 화면](../week05_mission2/screenshots/bringup-five-active.png), [주행 영상](../week05_mission2/results/path-driving.mp4?raw=true), [자세 사진](../week05_mission2/screenshots/target-pose.jpg) | 5개 active, 수동 주행·팔 자세 변경 | 주행 영상은 약 10.8초다. 약 15초 직진 후 45° 이상 회전하고 복귀하는 전 과정은 미확인 |
| week06 | [통합 화면](../week06/screenshots/mission_capture.png), [컨트롤러](../week06/results/controllers.txt), [관찰 기록](../week06/results/observations.md) | 시뮬레이션 센서·주행·명령 그래프 | 그래프는 실제 속도가 아닌 명령값. 캡처 전 로봇 자세 복원 |
| week07 | [URDF 검사](../week07/results/check_urdf.txt), [TF 값](../week07/results/tf2_echo_moved.txt), [TF 트리](../week07/results/frames_2026-10-26_13.41.44.pdf) | 4링크·3관절, 직선 이동 및 소각도 회전 | RViz 운동학 모델. 관성·동역학·실물 검증 아님 |
| week08 | [검사 JSON](../week08/results/verification.json), [bag DB](../week08/results/aruco_bag/aruco_bag_0.db3), [화면](../week08/screenshots/02_rosbag_play_aruco_pose.png) | CSI 카메라 ID 0, bag 영상 28개·CameraInfo 32개, 재생 pose 28개 | 강의 제공 보정값과 약 13cm 마커. 절대 거리 정확도 미검증; C920 보정 별도 |
| week09 | [PGM](../week09/results/map.pgm)·[YAML](../week09/results/map.yaml), [로그](../week09/results/cartographer_excerpt.log), [화면](../week09/screenshots/02_low_speed_mapping.png) | 실물 지도 저장, map_server 읽기·활성화, 저속화 후 벽 겹침 감소 관찰 | 일부 번짐·미관측 영역 존재. 같은 경로의 통제 비교·전체 폐루프·실측 오차 검증 아님 |
| Mission 3 | [일반 주행 로그](../week10_mission3/results/logs/no_obstacle_01.jsonl)·[장애물 주행 로그](../week10_mission3/results/logs/with_obstacle_04.jsonl), [실물 영상·RViz](../week10_mission3/README.md#결과) | 두 실행에서 A·B 성공 로그, 촬영 구간의 이동·회피 | 영상·로그 시각 동기화, 전 구간 무충돌 및 주행 중 장애물 투입 조건 전체는 미검증 |
| Mission 4 | [정지형 시연 영상](../week11_mission4/results/mission4_202302200.mp4?raw=true) · [실행 로그](../week11_mission4/results/run.log) | 한 번 실행해 6단계 완료. 영상에서 A 파지, 무낙하 이송, B 직립 배치와 후퇴 확인 | 약 160초는 첫 개방부터 브링업 복귀까지의 로그 경과 시간이다. 물체의 실제 상승 높이는 측정하지 않았다. |
| week12 | [카메라 원본](../week12/results/cup-input.png) · [7장 검출값](../week12/results/cup-detections.json) · [분할 화면](../week12/screenshots/cup-detection-mask.png) · [음성 전사](../week12/screenshots/whisper.png) · [ROS 명령](../week12/screenshots/llama.png) | YOLOv8s(임계값 0.3)가 7장 모두에서 컵을 검출했다. 첫 장의 SAM 2 마스크는 14,496픽셀이었다. | 한 장에서 병도 중복 검출됐다. 비교 설정은 모델과 임계값이 함께 달랐다. 음성 전사와 텍스트 명령 발행은 각각 실행했다. |
| 이동형 부록 | [run11 로그](../week11_mission4/mobile_pick_place/results/continuous_run_11.log)·[요약](../week11_mission4/mobile_pick_place/results/continuous_run_11_result.json), [시연 영상](../week11_mission4/mobile_pick_place/README.md#실물-시연), [14개 시험](../week11_mission4/mobile_pick_place/tests/) | 영상의 직립 배치·후퇴, 6단계 완료, B 추정 오차 0.04126m, odom 후퇴 0.09864m | 제어기 오류 후 조건부 수용 구간 포함. 영상·로그 프레임 동기화, 반복 성공률·외부 실측 오차 미검증 |
| 기말 프로젝트 | [12-09 영상](../week13_project/results/videos/run_20261209.mp4?raw=true)·[로그](../week13_project/results/logs/run_20261209_1205.log), [12-07 영상](../week13_project/results/videos/run_20261207.mp4?raw=true)·[로그](../week13_project/results/logs/run_20261207_1213.log), [최종 점검 로그](../week13_project/results/logs/run_20261209_1330.log), 12-12 로그 [바깥쪽](../week13_project/results/logs/run_20261212_2126.log)·[가운데](../week13_project/results/logs/run_20261212_2129.log)·[안쪽](../week13_project/results/logs/run_20261212_2134.log), [단계별 시간](../week13_project/results/mission_timing.json) | 여섯 실행에서 LLM 명령 2회 → A 파지 → C 놓기 완료, Place 후 2초까지 12-07·12-09는 125.42·117.01·124.55 s, 현재 코드(12-12)는 133.28·127.20·113.32 s | 시간은 미션 노드의 ROS 시각. 12-09 7회 중 4회 완주, 12-12 수정 후 연속 3회 완주(실패 원인과 보완은 README). 12-12 실행은 영상 없음. 영상·로그 프레임 동기화와 반복 성공률은 미측정 |

## 자동 검사

[Repository checks](../.github/workflows/verify.yml)는 push·pull request마다 다음을 실행한다. 로컬에서도 같은 명령을 사용할 수 있다.

```bash
python3 .github/scripts/check_repository.py
python3 week13_project/check_mission.py
python3 week13_project/test_check_mission.py
PYTHONPATH=week04_mission1/mission1_202302200 \
  python3 -m unittest discover -s week04_mission1/mission1_202302200/test -v
```

- [기말 프로젝트의 6개 로그](../week13_project/check_mission.py)에서 파지·이송·놓기 순서와 170초 제한 확인, [불완전한 실행을 제외하는 테스트](../week13_project/test_check_mission.py)
- 주차·미션 README, 코드, 사진과 결과 파일의 존재 여부
- 직접 관리하는 Markdown의 상대경로 링크·이미지 참조와 추적 파일 여부
- Python 구문, Bash 구문, XML·JSON 파싱과 PNG/JPEG/PDF 파일 표식
- 보존 작업공간 `SHA256SUMS`와 ZIP의 CRC 검사
- rosbag SQLite 무결성·토픽별 메시지 수와 메타데이터 일치
- PGM 크기·픽셀 수와 YAML·검증 기록의 연결
- Nav2 실행 로그와 목표 설정의 일치, A→B 성공 순서, 실물 영상 SHA-256
- 이동형 부록의 상태 전환·실패 시 중단·기하 계산, 최종 실행본/설정 일치 및 로그 수치 검증 (NumPy 필요)
- 사각 순찰의 반복 경로·각도 경계·속도 제한·직진 재개 수치 시험

외부 웹 링크 가용성, 영상 내용의 진위, 카메라 보정 정확도, ROS 노드 실행과 실물 동작은 CI 범위 밖이다. Mission 2 원본 패키지 내부 README와 SDK의 과거 Python 코드는 당시 소스 보존 대상이므로 현재 문서·Python 구문 검사에서는 제외하고 원본 해시로 확인한다.

이동형 부록 시험은 `python3 -m unittest discover -s week11_mission4/mobile_pick_place/tests -v`로 실행한다. NumPy를 먼저 설치한다. 보존 파일은 `week11_mission4/mobile_pick_place/`에서 `sha256sum -c SHA256SUMS`로 확인한다.

## 결과를 추가할 때

새 결과는 기존 원본을 덮어쓰지 않는 별도 경로에 저장하고 실행 환경, 입력, 설정과 관찰 범위를 함께 기록한다. 캡처에 보이는 현상과 수치 측정값을 구분한다. 비교 실험에서는 경로·속도·입력·시간 조건을 맞추거나 달라진 조건을 명시한다.
