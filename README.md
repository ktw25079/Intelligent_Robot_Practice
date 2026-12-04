# 지능로봇실습 · TurtleBot3 주행과 조작

Ubuntu 22.04와 ROS 2 Humble에서 TurtleBot3의 주행, OpenMANIPULATOR-X의 상자 이송, Pi 카메라의 물체 인식을 각각 실험했다. 강의·ROBOTIS 패키지를 바탕으로 목표 전송 순서와 팔 동작을 코드로 구성하고, 센서 입력과 실행 결과를 로그·영상으로 기록했다. [코드 출처와 담당 범위](docs/PROVENANCE.md)

## 대표 실습

| 실습 | 직접 구현하고 확인한 내용 | 실행 결과 |
| --- | --- | :---: |
| [10 · Nav2 두 지점 주행](mission3/README.md) | A의 성공 응답을 받은 뒤 B를 보내도록 구현했다. 일반 주행과 상자를 둔 주행에서 각각 두 목표가 성공했다. [목표 전송 코드](mission3/src/ire_week10_nav_demo/ire_week10_nav_demo/go_to_pose_202302200.py) · [목표별 로그 요약](mission3/results/navigation_timing.json) | [<img src="mission3/screenshots/a_obstacle_b.jpg" width="160" alt="장애물 옆을 지나는 실물 로봇">](mission3/results/videos/a_obstacle_b.mp4) [장애물 주행 영상](mission3/results/videos/a_obstacle_b.mp4) |
| [11 · 로봇 팔 상자 이송](mission4/README.md) | 실물에서 교시한 관절각으로 팔과 그리퍼를 순차 제어했다. 베이스를 고정한 한 번의 시연에서 상자를 A에서 B로 옮겼고, 그리퍼가 후퇴한 뒤에도 상자가 서 있었다. [팔·그리퍼 제어 코드](mission4/src/ire_week11_moveit/scripts/pick_demo_202302200.py) · [6단계 실행 로그](mission4/results/run.log) | [<img src="mission4/screenshots/placement.jpg" width="160" alt="B에 상자를 놓고 물러난 그리퍼">](mission4/results/mission4_202302200.mp4) [상자 이송 영상](mission4/results/mission4_202302200.mp4) |
| [12 · 카메라 물체 인식](week12/README.md) | 같은 컵을 촬영한 7장을 비교하고, 첫 장에서 YOLOv8s의 컵 박스를 SAM 2에 전달했다. 320 × 240 영상에서 마스크 중심은 (164, 165), 면적은 14,496픽셀이었다. [재현 코드](week12/cup_mask.py) · [프레임별 검출값](week12/results/cup-detections.json) | [<img src="week12/screenshots/cup-detection-mask.png" width="160" alt="같은 컵의 탐지 박스와 분할 마스크">](week12/screenshots/cup-detection-mask.png) [탐지와 분할 비교](week12/screenshots/cup-detection-mask.png) |

11주차를 확장한 별도 실험에서는 상자를 든 상태로 베이스를 이동한 뒤 배치했다. [이동형 상자 이송 코드와 실물 시연](appendix/mobile_pick_place/README.md)

## 기초 실습 · 2–9주차

| 주차 · 실습 | 구현과 결과 | 대표 장면 |
| --- | --- | :---: |
| [02 · 토픽 통신](week02/README.md) | 기본 데모에서 talker가 보낸 `Hello World: 3`을 listener가 같은 번호로 받았다. | [<img src="week02/screenshots/talker-listener.png" width="148" alt="발행·수신 터미널의 동일한 번호">](week02/screenshots/talker-listener.png) |
| [03 · Python 노드 연결](week03/README.md) | 발행자와 구독자를 패키지로 만들고 이름을 바꿨다. rqt_graph에 두 노드가 같은 토픽으로 연결됐다. | [<img src="week03/screenshots/topic-graph.png" width="148" alt="발행자와 구독자를 잇는 토픽">](week03/screenshots/rqt_graph_202302200.png) |
| [04 · turtlesim 사각 순찰](mission1/README.md) | 서비스로 정지·재개한 뒤 사각형을 두 바퀴 돌았다. 두 차례의 정지 시험에서 각각 2초간 위치와 방향이 그대로였다. | [<img src="mission1/screenshots/square-path.png" width="148" alt="거북이가 완주한 사각형">](mission1/screenshots/patrol_demo_stopped.png) |
| [05 · TurtleBot3 실물 구동](mission2/README.md) | 팀 작업공간에 노트북을 연결해 바퀴와 팔을 조작했다. 컨트롤러 5개가 활성화됐다. | [<img src="mission2/screenshots/robot-preview.jpg" width="148" alt="바퀴와 팔을 장착한 실물 로봇">](mission2/screenshots/robot-hardware.png) |
| [06 · Gazebo 모의 주행](week06/README.md) | 키보드로 직진·회전·정지를 지시하고 RViz에서 센서 출력, RQt에서 속도 명령 변화를 확인했다. | [<img src="week06/screenshots/gazebo-scene.jpg" width="148" alt="Gazebo 주행 장면">](week06/screenshots/mission_capture.png) |
| [07 · URDF와 좌표 변환](week07/README.md) | 링크 4개를 회전·직선·고정 관절로 연결했다. 슬라이더를 움직여 RViz 형상과 끝점 좌표의 변화를 확인했다. | [<img src="week07/screenshots/urdf-model.png" width="148" alt="RViz에 표시한 4링크 로봇">](week07/screenshots/rviz_202302200.png) |
| [08 · ArUco 마커 인식](week08/README.md) | 실시간 카메라 입력을 멈추고 rosbag을 재생하자 ID 0이 다시 검출되고 자세 메시지 28개가 수신됐다. | [<img src="week08/screenshots/marker-detection.png" width="148" alt="검출한 마커와 자세 축">](week08/screenshots/02_rosbag_play_aruco_pose.png) |
| [09 · 실물 지도 작성](week09/README.md) | 저속으로 주행하며 만든 지도를 저장하고 다시 불러왔다. 지도는 157 × 165셀, 해상도는 0.05 m/셀이다. | [<img src="week09/results/map_preview.png" width="148" alt="저장한 점유격자 지도">](week09/results/map_preview.png) |

[실습별 실행 환경](docs/REPRODUCIBILITY.md) · [검증 자료와 측정 범위](docs/EVIDENCE.md)
