# Mission 4 · OpenMANIPULATOR-X 상자 파지·이송

## 목표

베이스를 고정한 상태에서 A의 5 × 5 × 10 cm 상자를 들어 B까지 옮긴다. 한 번 실행해 여섯 단계를 연속 수행하고, B에 상자를 세운 뒤 그리퍼를 후퇴시킨다.

## 과정

실물에서 찾은 네 관절의 목표각을 `POSES`에 기록했다. 팔은 `FollowJointTrajectory`, 그리퍼는 `GripperCommand` 액션으로 제어한다. 접근 → 하강 → 파지 → 상승 → 이송 → 배치·후퇴 순으로 액션 결과를 기다린다. 이송할 때 첫 번째 관절을 약 40° 돌리고, B에서 개방·상승 후 팔을 접어 초기 자세로 돌아간다. [실행 코드](src/ire_week11_moveit/scripts/pick_demo_202302200.py)

<details>
<summary>실물에서 실행하기</summary>

피킹 위치와 관절각은 촬영 당시의 로봇·상자 배치에 맞춰져 있다. 팔 주변을 비우고 Pi에서 실물 브링업을 시작한다. 이 장비는 기본 작업공간 위에 보정 드라이버를 불러온다. [Pi 준비·브링업](../week05_mission2/docs/setup-and-run.md)

PC를 Pi와 같은 핫스팟에 연결한다. ROS 2 Humble이 설치된 PC의 저장소 루트에서 다음 명령을 실행한다. 컨트롤러 목록에서 `arm_controller`와 `gripper_controller`가 모두 `active`이고, 팔이 브링업 자세에 있으며 상자가 A에 있을 때 마지막 줄을 실행한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0
ros2 control list_controllers
python3 week11_mission4/src/ire_week11_moveit/scripts/pick_demo_202302200.py
```

패키지로 실행하려면 같은 환경에서 저장소의 `week11_mission4/`를 별도 작업공간으로 빌드한다.

```bash
cd week11_mission4
colcon build --base-paths src --packages-select ire_week11_moveit
source install/setup.bash
ros2 run ire_week11_moveit pick_demo_202302200
```

</details>

## 결과

11월 26일 실물 1회 실행에서 첫 그리퍼 개방 명령부터 초기 자세 복귀 완료까지 약 160초가 걸렸다. 영상에서 흰 상자가 그리퍼를 따라 A에서 B로 이동하고, 그리퍼가 열린 뒤에도 B에 세워져 있다. [실행 로그](results/run.log) · [시연 영상 다운로드 · 2분 35초](results/mission4_202302200.mp4?raw=true)

[![상자를 파지해 B로 옮기고 그리퍼를 들어 올리는 모습](screenshots/pick-place.gif)](results/mission4_202302200.mp4?raw=true)

원본 0:30~2:00 구간의 12배속 영상이다. [1분 55초의 배치 사진](screenshots/placement.jpg)

상자를 든 채 베이스도 이동한 확장 실험은 별도로 기록했다. [이동형 상자 이송 코드와 실물 시연](mobile_pick_place/README.md)
