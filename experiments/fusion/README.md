# 트랙터·트레일러 센서 융합 파일럿

이 실험은 기준 커밋 `052b6c6`에서 분리한 `experiment/pointdit-moge2` 작업 트리에 있다. 원본 `main`과 원격 저장소에는 변경을 보내지 않았다.

## 결과 찾기

- [실험 결과 및 기술 판단](report/RESULTS.md)
- [시나리오별 비교 CSV](report/comparison_by_scenario.csv), [오프라인 시드별 CSV](report/offline.csv), [폐루프 시드별 CSV](report/closed_loop.csv)
- [대응 비교 통계](report/paired_bootstrap.csv), [비교 그래프](report/comparison.png)
- 실패 그림 [라바콘 충돌](report/failure_cone_collision.png), [라바콘 센서 비교](report/failure_cones_101.png), [저상 전동차](report/failure_low_car_101.png), [반사체](report/failure_reflective_101.png)
- [실제 12월 1일 기록에서의 예측](report/field_predictions.png), [프레임별 로그](report/field_sample.csv)
- [실행 및 환경 로그](report/logs/), [PointDiT 보정 검증 JSON](report/calibration_verification.json)

## 기존 코드와 시험 구성

최종 미션은 전진하면서 왼쪽 두 정지차를 순차 관측하고, 범퍼 사이의 연속된 두 칸에 트랙터와 트레일러를 후진 평행주차하는 것이다. 공간 길이는 마주 보는 안쪽 면을 기준으로 측정하며, 완료는 두 차체 모두 실제 공간 안에 들어오고 정렬됐을 때만 인정한다. 관련 기준은 [미션 정의](../../docs/left_parallel_parking_mission.md)에 있다.

기존 `two_structure_parking_test.launch.py`에는 실측 보정이 필요한 카메라 결합 모드와 IMU 없는 손밀기 모드가 있다. `parking_object_diagnostic_node.py`와 `parking_objects.py`는 영상 박스에 대응하는 연속 LiDAR 반사점을 고른다. `camera_association.py`는 지도로 변환해 시간과 신뢰도를 검사하고, `two_structure_gap.py`는 두 구조물의 크기·각도·간격·내부 점유·미관측을 확인한다. 파일럿은 원래 ONNX detector, 스캔 투영/대응, 공간 검출기, 저장소의 보강 Hybrid A*, 기존 Controller, 관절각 보호, RAW 지도와 0.18m 경로 여유를 재사용했다. ROS 서비스와 실차 송신기는 생성하지 않는다.

기존 루트 `mission_sim.launch.py`는 Gazebo와 Prius 계열 메시/차량 플러그인에 결합돼 있다. 현재 PC에서 `gazebo`, `gz`, 실행 가능한 MVSim 시뮬레이터를 확인하지 못했다. 장면 자산이나 시나리오 아이디어는 재사용할 수 있지만, Prius 휠베이스·외형·관절 위치를 복사하면 차체 충돌과 진입성이 바뀐다. 이번에는 [vehicle_geometry.yaml](../../mvsim_slam_real/src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml)로 트랙터·트레일러 각 0.99×0.55m, 휠베이스 0.55m, 직선 차체 간격 0.21m, 히치–트레일러 축 0.86m를 설정한 수치 모델을 썼다. G6 높이는 0.687m, 피치는 +1.397°, E만 높이 0.30m다. 카메라 좌측 오프셋 0.275m와 90° yaw는 저장소 추정값이고, 높이 0.55m와 수평 FOV 65°는 시험용 가정이다. 실제 카메라 내부·외부 보정과 IMU 설치 방향은 이 시험으로 확인되지 않는다.

각 시나리오를 시드 101, 202, 303으로 반복했다. 실측 치수 기반의 차체와 단순 3D 구조물로 높은 구조물, 저상 차량, 라바콘, 복도, 열린 로비, 반사면, 조도, 가림을 구성했다. 반사 조건은 반사체 렌더링과 G6 누락 모형으로 구현했다. 현실 재질과 UVC 노출, 라이다 반사율, 물리 접촉력과 센서 클럭은 근사하지 않는다. 좌측 공간 길이는 3.6m 부근에서 시드별 변화한다. 각 시험은 동일한 직진 조사 동작을 기록해 초기 자세·RGB·양쪽 IMU yaw-rate·휠 증가량을 공유한다. E는 동일 광선과 잡음 표본에서 높이만 바꾼 G6 스캔을 받는다. 폐루프는 이 기록의 동일한 정지 시점에서 시작한다. 이후 실제 궤적이 달라지므로 각 차량 위치에서 센서 관측을 새로 만든다.

## 보정, 장애물 레이어, 지표

- 센서 파일은 `sensors/`, 평가 참값은 `truth/`에 저장한다. 추론은 RGB나 명시된 센서 설정을 읽으며, PointDiT 보정은 투영된 G6 반사점만 읽는다. 참값은 추정 이후 로드해 평가에 사용한다. 폐루프 시뮬레이터의 자세는 렌더링과 가상 엔코더·IMU 생성에 사용하며 제어기는 그 센서로 적분한 자세만 받는다.
- PointDiT 출력은 `X_metric = s·X_raw + t_xyz`로 보정한다. 같은 픽셀의 LiDAR 3D 반사점을 대응시키고, 불연속 빔 이웃과 중복 투영을 제거한다. 양수 스케일을 강제하고 강건 샘플링 뒤 합의점으로 재적합한다. 최소 20점과 깊이 변화가 필요하다. 빔 순서에서 별도로 보류한 25%의 p80 오차가 0.22m를 넘거나 지지가 부족하면 그 프레임을 거부한다. 이 검증은 상관된 빔의 검증이며 실차 일반화의 근거는 아니다.
- MoGe-2는 카메라 광학 좌표계의 미터 단위 점군을 사용한다. G6 관측은 여전히 독립 지도다. 모델은 유효 범위·높이·측면 필터와 프레임 누적 투표를 거쳐 AI 후보 레이어에만 기록된다. 제어용 지도에서 해당 후보는 보수적인 점유 후보로만 추가되며, 자유공간·차량 범퍼·실측 LiDAR 반환을 생성하지 않는다. 이 투표값을 통계적 신뢰 확률로 해석하지 않는다.
- 검출률의 분모는 시뮬레이터의 평가 장애물 수다. 평가 영역에서 장애물 외곽 10cm 근처의 추정 점유 셀이 3개 이상이면 검출로 센다. 오검출률은 실제 물체 외곽을 15cm 팽창시킨 영역 밖의 배경 셀 중 잘못 점유한 비율이다. 차량 중심 오차는 추정 점유 군집을 평가용 실차체 중심과 0.55m 내에서 대응한 조건부 값이다. 대응 수를 같이 봐야 한다.
- ATE는 공통 초기 좌표계에서 견인차 후축의 평면 RMSE, RPE는 연속 기록 사이 각자의 로컬 좌표계에서 상대 평면 이동과 yaw 차이의 RMSE다. 파일럿에는 GPS, GT 기반 위치 보정, Cartographer가 들어가지 않았다. 자세는 공동 가상 휠 엔코더 및 양 IMU 적분값이므로 A~E 간 SLAM 개선을 이 수치에서 추론할 수 없다.
- 주차 공간 오차는 후보가 있는 경우에만 센다. 깊이 기본값 1.10m는 장면 설정과 동일하므로 깊이 오차 0은 독립 검증이 아니다. 실제 성공 판정은 두 차체가 평가용 공간에 모두 들어오고, 최종 절대 방향 ±5°와 관절각 6.25° 이내에서 충돌 없이 정지하는 것이다. 충돌은 저장소 차체 폴리곤과 평가 물체의 기하 교차이며 접촉력 시뮬레이션은 아니다. 움직인 시험만 충돌률·최소거리 분모에 사용한다.
- 모델 지연은 YOLO CPU + GPU 추론(해당 시), 프레임 총 지연은 지도 및 공간 계산까지 더한 직렬 시간이다. 초기 모델 워밍업 비용이 로그에 일부 포함된다. GPU 메모리는 PyTorch 할당 최고치이며 시스템 VRAM 점유량이 아니다. 평가지표 단위는 파일마다 헤더에 있다. 부트스트랩은 장면을 대응시키고 세 시드 블록으로 10,000회 재표집한 탐색적 구간이다.

## 설치와 재현

Ubuntu/ROS Humble에서 프로젝트의 [워크스페이스 설정](../../mvsim_slam_real/README.md)대로 `real_parking`, `real_vehicle_bridge` 및 의존 패키지를 빌드한다. 이미 기준 프로젝트를 빌드했다면 실험 코드만 별도 작업 트리에서 실행해도 된다. `ROS_WS`에는 빌드된 워크스페이스 경로를 지정한다. 기존 전동차 ONNX는 [런타임 준비 절차](../../mvsim_slam_real/tools/TWO_STRUCTURE_TEST.md)에 따라 준비한다.

```bash
# 실험 저장소 루트에서 실행. Python 3.10과 uv를 사용한다.
python3 -m venv --system-site-packages .venv-fusion
uv pip install --python .venv-fusion/bin/python 'numpy==1.24.4' 'onnxruntime==1.20.1' \
    'scipy==1.8.0' 'matplotlib==3.5.1' 'PyYAML==6.0.2' 'Pillow==9.5.0'
# cv2가 시스템에 없다면 Python 3.10 환경에 opencv-python-headless를 함께 설치한다.

cache="$PWD/experiments/fusion/runs/models"
mkdir -p "$cache"
git clone https://github.com/microsoft/MoGe.git "$cache/MoGe"
git -C "$cache/MoGe" checkout 74fbce054ebed49800de42d0ad0e83495065719a
python3 -m venv "$cache/gpu"
uv pip install --python "$cache/gpu/bin/python" 'torch==2.11.0' --index-url https://download.pytorch.org/whl/cu130
uv pip install --python "$cache/gpu/bin/python" 'huggingface_hub==0.36.2' \
    'numpy==2.2.6' 'opencv-python-headless==5.1.0.95' 'scipy==1.15.3' 'einops==0.8.2' \
    'Pillow==9.5.0' \
    'utils3d_moge @ git+https://github.com/EasternJournalist/utils3d-moge.git@62f09d58509485564e24d5d9f6aac9ee9ebc0c37'
curl -fL https://huggingface.co/Ruicheng/moge-2-vits-normal/resolve/26b477f41595707c5db6770294c0d1721e8ed4ed/model.pt \
    -o "$cache/moge2-vits.pt"
echo "79a16621928c2bf0ed04659218c55c01075e950507f40bb3332fb4c873d3e1dc  $cache/moge2-vits.pt" | sha256sum -c -
export FUSION_PY="$PWD/.venv-fusion/bin/python" MOGE_PY="$cache/gpu/bin/python"
export MOGE_PYTHONPATH="$cache/MoGe" MOGE_WEIGHTS="$cache/moge2-vits.pt"
export ROS_WS=/home/heven/Trailer_autodrive/mvsim_slam_real
export YOLO_WEIGHTS=/home/heven/Trailer_autodrive/artifacts/ride_on_detector/ride_on_yolo11n.onnx
bash experiments/fusion/run_pilot.sh experiments/fusion/runs/reproduction
```

설치 명령의 독립 환경 전체를 새로 생성하는 것은 실행하지 않았다. 실제 사용한 인터프리터와 버전, 가중치 해시는 [environment.txt](report/logs/environment.txt) 및 [실행 명령](report/logs/commands.txt)에 있다.

### PointDiT C 실행에 필요한 가중치

[공식 저장소](https://github.com/google-research/pointdit)의 `11f53a30aeb4d34d49d2beda655ee6f19b2ad7f8` 체크아웃과 [공식 설치](https://github.com/google-research/pointdit#installation)를 사용한다. 공개 PointDiT-B 512 체크포인트 `pointditb-512-mixdata-nodinov3-1d42aacf.pth` 외에 공식 DINOv3-B/16 인코더 `dinov3_vitb16_pretrain_lvd1689m-73cec8be.pth`가 필요하다. 현재 익명 요청은 HTTP 401이었고 로컬에 해당 인코더가 없어 실제 C 추론을 시작할 수 없었다.

```bash
# 먼저 run_pilot.sh 또는 scene.py로 공통 센서 기록을 생성한다.
fusion_tool="$PWD/experiments/fusion"
replay="$(realpath "$fusion_tool/runs/reproduction")"
"$FUSION_PY" "$fusion_tool/pointdit_io.py" export "$replay/sensors" "$replay/pointdit_rgb"
(
  cd /path/to/pinned/pointdit
  # 공식 가상환경, DINOv3 코드·가중치와 공개 PointDiT 체크포인트를 먼저 준비
  python main.py --model PointDiT-B/16 --feature_embedding_type dinov3_vitb16 \
    --proj_dropout 0.0 --evaluate_gen --eval_wild_images \
    --eval_wild_images_dir "$replay/pointdit_rgb" --eval_wild_images_name pointdit_rgb \
    --gen_output_root "$replay/pointdit_raw" --save_raw_depth_npy \
    --img_size 512 --num_sampling_steps 3 --seed 710 \
    --pretrained pretrained/pointditb-512-mixdata-nodinov3-1d42aacf.pth
)
"$FUSION_PY" "$fusion_tool/pointdit_io.py" collect "$replay/sensors" \
  "$replay/pointdit_raw/pretrained-pointditb-512-mixdata-nodinov3-1d42aacf/pointdit_rgb" \
  --output "$replay/pointdit"
"$FUSION_PY" "$fusion_tool/offline.py" "$replay" "$replay/result" \
  --yolo "$YOLO_WEIGHTS" --moge "$replay/moge" --pointdit "$replay/pointdit"
```

위 명령은 이미지와 원본 점군을 일대일로 매칭한다. PointDiT 공식 데모가 프레임별 추론 시간·메모리를 제공하지 않는 경우 C의 해당 칸은 비워 둔다. 폐루프에서 C를 실행하려면 새 RGB에 실제 PointDiT를 실행하는 작업자가 별도로 필요하다. `closed_loop.py --pointdit-worker`는 작업 디렉터리 경로를 표준입력으로 보내고 `rgb.npy`의 추정 결과를 `points.npy`로 저장한 뒤 `ok`를 출력하는 프로토콜을 받는다. 이 C 작업자는 현재 제공된 DINOv3 가중치가 없어 연결하거나 검증하지 않았다. D는 같은 인터페이스의 `moge_worker.py`를 사용한다.
