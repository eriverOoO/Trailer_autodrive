# 설치 및 실행 가이드 (PointDiT·MoGe-2 센서 융합 비교 실험)

이 디렉터리(`experiments/fusion`)는 `experiment/pointdit-moge2` 브랜치 전용입니다. 원본 `main`과
기존 ROS 패키지는 수정하지 않습니다. 기존 코드(`camera_perception_pkg`, `real_parking`, Cartographer 설정)는
경로로 불러 재사용합니다. 실차 모터·Arduino·시리얼 장치는 열지 않습니다.

## 1. 실행 환경 (2026-12-04 검증 환경)

| 항목 | 값 |
|---|---|
| OS / ROS | Ubuntu 22.04, ROS 2 Humble (`cartographer_ros` 포함) |
| GPU | RTX 4070 Laptop 8 GB, 드라이버 580 / CUDA 13 — **다른 사용자의 RL 학습 2개와 공유된 상태에서 측정** |
| 추론 인터프리터 | Python 3.10 + torch 2.11.0+cu130 (`$FUSION_PY`로 지정; 기본값은 `python3`) |
| 계획·제어 인터프리터 | 시스템 `python3` (numpy 1.21, rclpy) — 기존 `real_parking` 요구사항 |

추가 파이썬 패키지는 기존 가상환경을 건드리지 않도록 오버레이 디렉터리에 설치합니다.

```bash
export FUSION_CACHE=~/fusion_model_cache
$FUSION_PY -m pip install --target $FUSION_CACHE/fusion_deps --no-deps \
  onnxruntime-gpu==1.22.0 mcap==1.2.2 mcap-ros2-support==0.5.5 zstandard==0.23.0 lz4==4.3.3 \
  psutil==6.1.1 trimesh==4.5.3 rtree==1.3.0 embreex==2.17.7.post6 shapely==2.0.6 mapbox-earcut==1.0.3 \
  pyrender==0.1.45 PyOpenGL==3.1.7 pyglet==1.5.29 imageio==2.36.1 networkx==3.4.2 freetype-py==2.5.1 six==1.17.0 \
  coloredlogs flatbuffers protobuf==5.29.3 humanfriendly sympy==1.13.3 mpmath
git clone https://github.com/microsoft/MoGe $FUSION_CACHE/MoGe            # 공식 구현
git clone https://github.com/google-research/pointdit $FUSION_CACHE/pointdit
source experiments/fusion/env.sh                                         # PYTHONPATH, 체크포인트 경로
```

작업 트리에는 git에서 제외된 `artifacts/`(YOLO ONNX)와 빌드된 `install/`이 없으므로, 둘이 있는 체크아웃을 `MAIN_CHECKOUT`으로 지정합니다.

## 2. 모델 가중치

| 모델 | 파일 | SHA-256 (공식 HF와 대조 완료) |
|---|---|---|
| MoGe-2 ViT-S normal | `$FUSION_CACHE/moge2-vits.pt` ← `Ruicheng/moge-2-vits-normal/model.pt` | `79a16621…d3e1dc` |
| MoGe-2 ViT-L normal | `$FUSION_CACHE/moge2-vitl.pt` ← `Ruicheng/moge-2-vitl-normal/model.pt` | `280741fd…cc1a01` |
| 전동차 YOLO11n | `artifacts/ride_on_detector/ride_on_yolo11n.onnx` (기존) | `173c7f0b…2e0a` |
| PointDiT-L 512 | `pointditl-512-mixdata-nodinov3-240c1a4f.pth` (공개, `haofeixu/pointdit`) | 미다운로드 |
| DINOv3 ViT-L/16 | `dinov3_vitl16_pretrain_lvd1689m-8aa4cbdd.pth` | **접근 불가 (gated, HTTP 401)** |

**PointDiT(C안)는 실행되지 않았습니다.** 공식 체크포인트는 DINOv3 인코더를 포함하지 않으며,
공식 코드는 인코더 없이 실행을 거부합니다. Meta의 DINOv3 라이선스 승인은 사용자 계정으로만 받을 수 있습니다.
승인 후 다음만 하면 C안이 같은 파이프라인으로 실행됩니다.

```bash
mkdir -p $POINTDIT_REPO/pretrained/dinov3
hf download haofeixu/pointdit pointditl-512-mixdata-nodinov3-240c1a4f.pth --local-dir $POINTDIT_REPO/pretrained
cp dinov3_vitl16_pretrain_lvd1689m-8aa4cbdd.pth $POINTDIT_REPO/pretrained/dinov3/
git clone https://github.com/facebookresearch/dinov3 $POINTDIT_REPO/third_party/dinov3
pip install -r $POINTDIT_REPO/requirements.txt          # PointDiT 전용 환경 권장 (py3.12, torch 2.7)
python phase1/pointdit_infer.py runs/phase1/data/184243 --python <pointdit 환경의 python>
```

## 3. 단계별 실행

모든 명령은 `experiments/fusion`에서 `source env.sh` 후 실행합니다.

### Phase 1 — 실제 녹화 오프라인 비교

```bash
# 원본 MCAP(zstd)을 스트리밍으로 읽어 2 Hz 프레임 + 최근접 스캔 + Cartographer 자세 추출
for b in 183845 183946 184243; do
  $FUSION_PY phase1/extract_bag.py ../../mvsim_slam_real/log/hand_push_20261201_$b/rosbag_mcap runs/phase1/data/$b
  $FUSION_PY phase1/infer.py yolo runs/phase1/data/$b --model ../../artifacts/ride_on_detector/ride_on_yolo11n.onnx
  $FUSION_PY phase1/infer.py moge runs/phase1/data/$b --tag vits_fov56 --fov-x 56
  $FUSION_PY phase1/infer.py moge runs/phase1/data/$b --checkpoint $FUSION_CACHE/moge2-vitl.pt --tag vitl_fov56 --fov-x 56
  $FUSION_PY phase1/pointdit_infer.py runs/phase1/data/$b      # DINOv3 없으면 'unverified' 기록 후 종료(2)
done
$FUSION_PY phase1/selfcal.py runs/phase1/data/184243 runs/phase1/selfcal.json   # 모델 없는 자가 보정
D=runs/phase1/data; $FUSION_PY phase1/evaluate.py runs/phase1/eval --bags $D/184243 $D/183946 $D/183845 --label primary
# 보정 민감도: --fov 46.5/65.8 (해당 FOV로 다시 추론한 MoGe), --height-below 0.15/0.35
```

### Phase 2 — 시뮬레이션 (8 시나리오 × 3 시드)

```bash
for s in tall low_car cones corridor lobby lighting occlusion reflective; do for seed in 101 202 303; do
  $FUSION_PY -m phase2.simulate $s $seed runs/phase2/${s}_$seed; done; done
source /opt/ros/humble/setup.bash      # 실제 Cartographer (reference_lidar_only.lua), 도메인 격리
python3 phase2/carto.py runs/phase2/tall_101 --which 687 --domain 183   # E안은 --which 30
# YOLO / MoGe 추론은 Phase 1과 같은 infer.py를 sensors/ 디렉터리에 실행 (--confidence .25로 저장, 임계값은 평가 시 적용)
$FUSION_PY -m phase2.yolo_gate runs/phase2/yolo_gate.csv --runs runs/phase2/*_[0-9]*
$FUSION_PY -m phase2.arms runs/phase2/results --runs runs/phase2/*_[0-9]* --thr .65                    # 현장 모드
$FUSION_PY -m phase2.arms runs/phase2/results --runs runs/phase2/*_[0-9]* --thr .65 --no-camera-gate   # 기하 모드
```

### Phase 3 — 폐루프 주차 (기존 Hybrid A* + Controller + 안전장치)

```bash
source /opt/ros/humble/setup.bash
export AMENT_PREFIX_PATH=$PWD/../../mvsim_slam_real/install/real_parking:$AMENT_PREFIX_PATH
ls runs/phase2/*/arm_*_thr0.65.npz | xargs -P 6 -n 1 python3 phase3/closed_loop.py >> runs/phase3/closed_loop.jsonl
```

### Phase 4 — 위치 추정 확장 검토

```bash
$FUSION_PY -m phase4.visual_odometry runs/phase4/sim_vo.csv --runs runs/phase2/*_[0-9]*
$FUSION_PY -m phase4.visual_odometry runs/phase4/real_vo.csv --real runs/phase1/data/184243 runs/phase1/data/183946
```

### 집계·그래프

```bash
python3 reporting/aggregate.py     # results/*.csv, results/figures/*.png
```

## 4. 안전·데이터 원칙

- 시뮬레이터 정답(`truth.npz`)은 `phase2/arms.py`의 `score()`와 `phase3/closed_loop.py`의 판정에만 쓰입니다.
  추정(`build_arm`)과 제어(계획·추종)는 `sensors/`와 Cartographer 출력만 읽습니다.
- AI 점군은 LiDAR와 별도 층(`geometry.AILayer`)에 저장되고, 다중 프레임 투표·불확실성 필터 후
  LiDAR가 비었거나 미관측인 셀에만 비용 70으로 더해집니다. LiDAR 점유 셀을 지우거나 빈 공간을 만들지 않습니다.
- 기존 충돌 검사·관절각 가드·계획 검증은 그대로 호출하며 우회하지 않습니다.
- ROS 실행은 `ROS_LOCALHOST_ONLY=1`과 실험 전용 도메인(181–230)을 쓰고, 실차/재생용 0·174는 거부합니다.
