# TurtleBot3 자율 운반과 로봇팔 제어

“A 지점으로 가”, “C 지점으로 가”라는 두 명령을 받으면 로봇이 A에서 물체를 집어 C로 옮깁니다. ROS 2에서 Nav2 주행과 MoveIt 팔 동작을 연결했습니다. 실물 시험에서 빈손으로 출발하는 문제가 생겨, 그리퍼를 닫은 뒤 관절값을 읽고 파지를 한 번 더 시도하도록 했습니다.

**상자 위치를 바꾼 실물 시험에서 3회 연속 완주했습니다.** 12월 12일 세 주행 모두 첫 시도에 물체를 잡았습니다. 주행 시작부터 C에서 그리퍼를 열고 2초가 지날 때까지 113.32~133.28초가 걸려, 가장 긴 주행도 제한 시간 170초보다 36.72초 빨랐습니다.

[실물 시연 MP4 · 12월 9일](week13_project/results/videos/run_20261209.mp4?raw=true) · [기말 프로젝트](week13_project/README.md) · [미션 코드](week13_project/ire_final_project/ire_final_project/mission.py) · [코드 출처와 담당 범위](docs/PROVENANCE.md)

<table>
  <tr>
    <td><img src="week13_project/screenshots/run1209-start.jpg" width="360" alt="빈 그리퍼를 든 TurtleBot3가 출발 구간을 지나는 모습"><br><b>1. 출발점</b> · A로 주행을 시작한다.</td>
    <td><img src="week13_project/screenshots/run1209-a-grasp.jpg" width="360" alt="A 받침 앞에서 그리퍼가 흰 물체를 양쪽에서 잡는 모습"><br><b>2. A 지점 파지</b> · 그리퍼로 흰 물체를 잡는다.</td>
  </tr>
  <tr>
    <td><img src="week13_project/screenshots/run1209-carry-to-c.jpg" width="360" alt="로봇이 흰 물체를 들어 올린 채 경기장 통로를 지나는 모습"><br><b>3. C로 운반</b> · 물체를 들어 올린 채 통로를 지난다.</td>
    <td><img src="week13_project/screenshots/run1209-c-place.jpg" width="360" alt="C 받침 위에 흰 물체가 서 있고 열린 그리퍼가 물러난 모습"><br><b>4. C 지점에 놓기</b> · 물체를 받침에 세우고 그리퍼를 연다.</td>
  </tr>
</table>

사진은 **12월 9일 시연 영상**의 네 장면입니다. 이때 기록은 117.01초였습니다. 이후 도착 판정과 출발 위치 보정을 개선했습니다. 12월 12일에는 [실행 로그](week13_project/README.md#결과)로 파지와 개방 순서를 확인했고, 놓은 물체의 직립 상태는 촬영하지 않았습니다.

## 실물에서 발견한 문제와 대응

| 관찰한 문제 | 적용한 방법 |
| --- | --- |
| 로봇이 출발하자마자 도착 신호를 받음 | [도착 위치 재확인](week13_project/ire_final_project/ire_final_project/mission.py#L567-L580) 후 목표까지 0.45 m 넘게 남으면 최대 두 번 재시도 |
| 물체를 잡지 못한 채 운반을 시작함 | 닫힌 그리퍼의 [관절값이 −0.2 mm 미만](week13_project/ire_final_project/ire_final_project/mission.py#L2707-L2720)이면 한 번 더 파지 |
| 카메라 화면을 켜면 C로 가는 중 시간 초과 | 영상 전송 중 관절·주행 데이터 수신이 2.5 Hz에서 1.0 Hz로 떨어져 화면을 선택 실행으로 변경 |
| 출발 위치 오차가 주행에 누적됨 | [정지 상태의 LiDAR 스캔과 지도 벽을 정렬](week13_project/ire_final_project/ire_final_project/mission.py#L1086-L1138)해 출발 위치 보정 |

시연에서는 파지에 실패해도 C 접근 점수를 받을 수 있어 이동을 허용했습니다. 이후 실물 운반 설정을 바꿔 **재시도에도 빈손이면 물체를 들어 올리기 전에 멈추도록** 했습니다. 변경한 판정은 [모의 테스트](week13_project/test_check_mission.py)로 확인했습니다. [실물 기록과 판정 기준](week13_project/README.md#운반-기록-판정-기준)

<a href="week13_project/results/mission_timing.json"><picture><source media="(prefers-color-scheme: dark)" srcset="week13_project/screenshots/mission-time-dark.png"><img src="week13_project/screenshots/mission-time.png" width="100%" alt="TurtleBot3 자율 운반 6건의 구간별 시간 및 170초 제한선"></picture></a>

청록색 막대의 숫자는 C까지 이동한 시간, 오른쪽은 그리퍼 개방 후 2초까지의 전체 시간입니다. 12월 12일 세 주행에서 가장 큰 차이는 **C 이동 구간의 19.86초**였습니다.

그래프에는 [파지부터 개방 후 대기까지 확인한 기록 6건](week13_project/README.md#운반-기록-판정-기준)을 담았습니다. 12월 9일에는 7회 중 4회 완주했습니다. 12월 12일의 마지막 세 번은 모두 완주했지만, 같은 날 앞선 시도 중에는 후진이 막히거나 데이터 수신이 끊겨 멈춘 경우도 있었습니다. [조건별 분석과 실패 사례](week13_project/README.md#결과) · [검증 범위](docs/EVIDENCE.md)

## 주차별 실습 기록

Ubuntu 22.04와 ROS 2 Humble에서 진행했습니다. 주차를 누르면 구현 과정과 실행 방법을, 오른쪽 링크를 누르면 원본 화면이나 영상을 볼 수 있습니다.

| 실습 | 구현과 결과 | 자료 |
| --- | --- | :---: |
| [week02](week02/README.md) | **토픽 통신** · 기본 데모에서 talker가 보낸 `Hello World: 3`을 listener가 같은 번호로 받았습니다. | [화면](week02/screenshots/talker-listener.png) |
| [week03](week03/README.md) | **Python 노드 연결** · 발행자와 구독자를 패키지로 만들고 이름을 바꿨습니다. rqt_graph에 두 노드가 같은 토픽으로 연결됐습니다. | [화면](week03/screenshots/rqt_graph_202302200.png) |
| [week04 (mission1)](week04_mission1/README.md) | **turtlesim 사각 순찰** · 서비스로 정지·재개한 뒤 사각형을 두 바퀴 돌았습니다. 두 차례의 정지 시험에서 각각 2초간 위치와 방향이 그대로였습니다. | [화면](week04_mission1/screenshots/patrol_demo_stopped.png) |
| [week05 (mission2)](week05_mission2/README.md) | **TurtleBot3 실물 구동** · 팀 작업공간에 노트북을 연결해 바퀴와 팔을 조작했습니다. 컨트롤러 5개가 활성화됐습니다. | [화면](week05_mission2/screenshots/robot-hardware.png) |
| [week06](week06/README.md) | **Gazebo 모의 주행** · 키보드로 직진·회전·정지를 지시하고 RViz에서 센서 출력, RQt에서 속도 명령 변화를 확인했습니다. | [화면](week06/screenshots/mission_capture.png) |
| [week07](week07/README.md) | **URDF와 좌표 변환** · 링크 4개를 회전·직선·고정 관절로 연결했습니다. 슬라이더를 움직여 RViz 형상과 끝점 좌표의 변화를 확인했습니다. | [화면](week07/screenshots/rviz_202302200.png) |
| [week08](week08/README.md) | **ArUco 마커 인식** · 실시간 카메라 입력을 멈추고 rosbag을 재생하자 ID 0이 다시 검출되고 자세 메시지 28개가 수신됐습니다. | [화면](week08/screenshots/02_rosbag_play_aruco_pose.png) |
| [week09](week09/README.md) | **실물 지도 작성** · 저속으로 주행하며 만든 지도를 저장하고 다시 불러왔습니다. 지도는 157 × 165셀, 해상도는 0.05 m/셀입니다. | [화면](week09/results/map_preview.png) |
| [week10 (mission3)](week10_mission3/README.md) | **Nav2 두 지점 주행** · A의 성공 응답을 받은 뒤 B를 보내도록 구현했습니다. 일반 주행과 상자를 둔 주행에서 각각 두 목표가 성공했습니다. [목표 전송 코드](week10_mission3/src/ire_week10_nav_demo/ire_week10_nav_demo/go_to_pose_202302200.py) · [목표별 로그 요약](week10_mission3/results/navigation_timing.json) | [영상](week10_mission3/results/videos/a_obstacle_b.mp4?raw=true) |
| [week11 (mission4)](week11_mission4/README.md) | **로봇 팔 상자 이송** · 실물에서 교시한 관절각으로 팔과 그리퍼를 순차 제어했습니다. 베이스를 고정한 한 번의 시연에서 상자를 A에서 B로 옮겼고, 그리퍼가 후퇴한 뒤에도 상자가 서 있었습니다. [팔·그리퍼 제어 코드](week11_mission4/src/ire_week11_moveit/scripts/pick_demo_202302200.py) · [6단계 실행 로그](week11_mission4/results/run.log) · [이동형 확장 실험](week11_mission4/mobile_pick_place/README.md) | [영상](week11_mission4/results/mission4_202302200.mp4?raw=true) |
| [week12](week12/README.md) | **카메라 물체 인식** · 같은 컵을 촬영한 7장을 비교하고, 첫 장에서 YOLOv8s의 컵 박스를 SAM 2에 전달했습니다. 320 × 240 영상에서 마스크 중심은 (164, 165), 면적은 14,496픽셀이었습니다. [재현 코드](week12/cup_mask.py) · [프레임별 검출값](week12/results/cup-detections.json) | [화면](week12/screenshots/cup-detection-mask.png) |
| [week13 (project)](week13_project/README.md) | **기말 프로젝트** · 글 명령 두 개로 A에서 물체를 집고 C로 운반했습니다. [단계별 시간](week13_project/results/mission_timing.json) | [영상](week13_project/results/videos/run_20261209.mp4?raw=true) · [로그](week13_project/results/logs/run_20261209_1205.log) |

[iCIR 강의 저장소](https://github.com/iCIRLab/icir_ire_lecture/tree/a3ddb05a3e8a4bcaf7dfeb0962a57664bbd9d699) · [실습별 실행 환경](docs/REPRODUCIBILITY.md) · [검증 자료와 측정 범위](docs/EVIDENCE.md)
