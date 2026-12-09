# week12 실습 정리 · YOLOv8s 컵 탐지와 SAM 2 마스크 생성

[전체 실습](../README.md) · [코드 출처와 담당 범위](../docs/PROVENANCE.md)

## 목표

- Raspberry Pi 카메라에서 받은 영상으로 컵을 탐지하고, 컵의 윤곽을 분할한다.
- 한국어 음성의 전사 결과와 텍스트 명령을 변환한 ROS 메시지를 확인한다.

## 과정

### 같은 컵 영상에서 탐지와 분할 재현

재촬영 때 무선 ROS 수신이 지연되어 Pi에서 구독한 실제 프레임을 SSH로 가져왔다. 같은 7장에 YOLOv8n(신뢰도 하한 0.5)과 YOLOv8s(0.3)를 적용했다. 첫 장에서 얻은 컵 박스를 SAM 2.1 base의 박스 프롬프트로 전달했다. 재현 코드는 검출된 `cup` 중 신뢰도가 가장 높은 박스를 고르고, 마스크 픽셀의 평균 좌표와 개수를 구한다. 아래 명령은 iCIR의 Python 3.10 환경에 `ultralytics`가 설치되고 `~/ai_weights/`에 `yolov8s.pt`와 `sam2.1_b.pt`가 있는 상태에서, 이 저장소의 `week12/`에서 실행한다. [재현 코드](cup_mask.py) · [원본 프레임](results/cup-input.png)

```bash
conda activate ire_ai
python3 cup_mask.py results/cup-input.png /tmp/cup-mask.png
```

<details>
<summary>실시간 Pi 카메라, Whisper, Llama 실행 방법</summary>

Lecture12 8~9·22쪽의 학생용 입력은 Waffle Pi의 카메라다. Pi에서 IMX219를 320×240으로 송출하고 노트북에서 ROS 2 Humble, conda 환경 `ire_ai`(Python 3.10), PyTorch 2.7.1+cu128을 사용했다. 공식 설치 스크립트의 마지막 검사에서 CUDA와 네 도구가 통과했다. [iCIR 설치 및 예제](https://github.com/iCIRLab/icir_ire_lecture/tree/a3ddb05a3e8a4bcaf7dfeb0962a57664bbd9d699/ire_week12_ai_demo)

iCIR 8강의 [키트 보정 파일](https://github.com/iCIRLab/icir_ire_lecture/blob/a3ddb05a3e8a4bcaf7dfeb0962a57664bbd9d699/ire_week08_vision/config/pi_camera_320x240.yaml)을 Pi의 `~/.ros/camera_info/pi_camera_320x240.yaml`에 준비하고 카메라를 켠다.

```bash
source /opt/ros/humble/setup.bash
source ~/lecture08-camera_ws/install/setup.bash
export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0
ros2 run camera_ros camera_node --ros-args -p format:=RGB888 -p width:=320 -p height:=240 \
  -p frame_id:=camera_rgb_optical_frame \
  -p "camera_info_url:=file://$HOME/.ros/camera_info/pi_camera_320x240.yaml"
```

노트북은 노드별로 터미널을 열고 아래 환경을 사용한다. 최초 설치 절차와 모델 다운로드는 위 iCIR 문서를 따른다.

```bash
source /opt/ros/humble/setup.bash
source ~/ire_ws/install/setup.bash
source ~/miniconda3/etc/profile.d/conda.sh
conda activate ire_ai
export ROS_DOMAIN_ID=4 ROS_LOCALHOST_ONLY=0
cd ~/ire_ws/src/icir_ire_lecture/ire_week12_ai_demo/ire_week12_ai_demo
```

| 실행 | 입력과 확인 방법 |
| --- | --- |
| `python3 yolo_detect.py` | 기본 YOLOv8n이 `/camera/image_raw`를 받아 박스를 그린다. 검출 시 `/yolo/detections`에 클래스·신뢰도·중심을 발행한다. |
| `python3 sam_segment.py` | 창에서 컵을 클릭한다. `/sam/target`에 중심 x·y와 픽셀 수가 나온다. |
| `python3 whisper_mic.py --lang ko` | 노트북 마이크에 한 문장을 말하고 멈추면 터미널에 전사 결과가 출력된다. |
| `python3 llm_cmd.py` | Ollama의 `llama3.2:3b` 모델이 텍스트 명령을 처리한다. 다른 터미널에서 `ros2 topic echo /mission_goal`을 시작한 뒤 아래 명령을 발행한다. |

```bash
ros2 topic pub --once /voice_cmd std_msgs/msg/String "{data: '빨간 블록 가져와'}"
```

</details>

## 결과

![같은 컵 이미지에 표시한 YOLO 박스와 SAM 마스크](screenshots/cup-detection-mask.png)

- 노트북에서 압축 영상 2장을 320×240으로 디코딩하고 같은 실행에서 보정 메시지 5개를 수신했다. [카메라 수신값](results/camera-reception.json)
- 실시간 검사에서는 Pi 원본 영상 59장을 받았다. 강의 SAM 창에서 컵 몸통을 클릭했을 때 `/sam/target`은 `193 188 12201`이었다. 첫 구도에서 YOLOv8s는 컵을 `bottle 0.75`로 오분류했다.
- 재촬영한 커피 컵은 YOLOv8n 설정에서 0/7장, YOLOv8s 설정에서 7/7장에 `cup`이 나왔다. 네 번째 장에서는 거의 같은 위치에 `cup`(0.422)과 `bottle`(0.405)이 함께 나왔다. 두 설정은 모델과 임계값이 함께 달라 각각의 효과를 분리하기 어렵다. 첫 장의 컵 신뢰도는 0.796이었다. 그 박스로 분할한 마스크는 뚜껑과 몸통을 포함했고, 중심은 (164, 165), 면적은 14,496픽셀이었다. [프레임별 출력](results/cup-detections.json)
- Whisper가 내장 마이크로 받은 문장을 “빨간 블록 가져와”로 전사했다. Llama는 같은 문장을 별도로 `/voice_cmd`로 받아 `/mission_goal`에 `pick`을 발행했다. 아래 캡처는 각각 전사한 줄과 노트북 전용 ROS 도메인에서 수신한 JSON이다.

![Whisper 한국어 실제 전사](screenshots/whisper.png)

![Llama에 보낸 텍스트와 수신한 미션 JSON](screenshots/llama.png)
