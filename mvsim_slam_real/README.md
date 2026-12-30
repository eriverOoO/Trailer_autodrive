# mvsim_slam_real

견인차·트레일러 실차 개발용 ROS 2 Humble 워크스페이스입니다. 저장소 루트에는 [기존 카메라 기반 주차와 시뮬레이션](../README.md)이 있습니다. 두 워크스페이스는 이름이 같은 패키지를 포함하므로 각각 별도 터미널에서 `install/setup.bash`를 사용합니다.

빌드 대상은 이 폴더의 `src/`입니다. `COLCON_IGNORE`로 상위 워크스페이스의 패키지 검색에서 분리했습니다. 원본 ZIP의 ROS bag, 장치 로그, 백업, 빌드 결과와 비전 예제 데이터는 저장소에서 제외했습니다. 아래 날짜별 기록과 G6 보고서는 원본 ZIP의 실험 이력입니다.

## 두 구조물 주차 테스트 실행 (테스트 창)

왼쪽 두 구조물 사이에 후진 평행주차하는 테스트를 **창에서 모드 선택 → 실행 → 시작/정지** 순서로 합니다.
자세한 동작은 [TWO_STRUCTURE_TEST.md](tools/TWO_STRUCTURE_TEST.md), 실패 원인은
[TWO_STRUCTURE_TROUBLESHOOTING.md](tools/TWO_STRUCTURE_TROUBLESHOOTING.md)를 봅니다.

### 처음 한 번 (실차 Ubuntu PC)

```bash
sudo apt install python3-tk fonts-noto-cjk
cd ~/Trailer_autodrive/mvsim_slam_real        # 실제 경로
source /opt/ros/humble/setup.bash
# YDLidar SDK 빌드와 전체 빌드는 아래 "빌드와 기본 실행" 절차를 따릅니다.
source tools/g6_env.bash
colcon build --base-paths src --symlink-install
bash tools/prepare_ride_on_runtime.sh            # 카메라 보조: 전동차 모델·분리된 추론 환경 준비
bash tools/install_two_structure_gui_shortcut.sh   # 앱 메뉴·바탕화면에 아이콘 추가
```

Bringup 설치 목록은 일반 파일만 포함하므로 `launch/__pycache__`가 생겨도 빌드를 방해하지 않습니다.

### pull 후 셋업 (한 줄)

```bash
git pull --ff-only origin main
bash mvsim_slam_real/tools/setup_vehicle_pc.sh            # 카메라 보조까지: --camera
```

이 스크립트가 차례로 하는 일:
- YDLidar SDK를 빌드합니다(없을 때만).
- 전체 colcon 빌드를 합니다.
- 계획기 C++ 라이브러리(`libnative.so`)가 최신인지 확인합니다.
- 노드와 GUI가 쓰는 시스템 Python 모듈이 있는지 확인합니다.
- launch 파일이 로드되는지 확인합니다.

장치를 열거나 모터를 돌리지 않으므로 여러 번 실행해도 됩니다. 빠진 apt 패키지가 있으면 설치 명령을 출력하고 멈춥니다. Arduino 업로드와 첫 구동은 직접 합니다.

차량 PC에서 Codex 같은 에이전트에게 "pull 해 줘"라고 하면, 저장소 루트의 `AGENTS.md`에 따라 이 순서로 진행합니다.

### 실행

1. 바탕화면/앱 메뉴의 **두 구조물 주차 테스트** 아이콘을 누릅니다
   (또는 `bash tools/run_two_structure_gui.sh`).
2. 테스트 모드를 고릅니다. 모드는 두 개뿐입니다. 카메라는 따로 모드를 두지 않고, 카메라 경로를 넣으면 보조로 켜집니다.

   | 모드 | 동작 |
   |---|---|
   | 1. 손밀기 · LiDAR (IMU 없이) → 참고 경로 | 사람이 밀며 공간 탐색 → 정지 안내 → 참고 경로. 모터 구동 없음 |
   | 2. 자동 주차 · LiDAR + IMU (+카메라 보조) → 실제 주차 | 저속 전진 → 통과 위치 정지 → 경로 계획 → 조향 속도를 고려한 추종. 실차 출력을 끄면 모터 없이 검증 |

3. 포트(LiDAR, IMU 2개)를 넣습니다. 카메라는 선택입니다. 2번에서는 카메라 장치 경로만 넣으면 보정 파일 없이 보조로 쓰고,
   1번에서는 실측 외부 보정 파일 또는 C920 장착 추정 파일을 지정합니다. 2번에서 모터를 사용하려면
   **실차 출력 허용**을 켜고 Arduino 포트를 넣습니다.
   `ROS_DOMAIN_ID`를 쓰면 창의 입력칸에 넣습니다(바로가기는 `~/.bashrc`를 읽지 않음).
4. **실행** → 오른쪽 상태가 채워지면 차를 1초 정지시킨 뒤
   - 자동 주차: 사람이 차에서 떨어진 뒤 **자동 주차 시작**
   - 손밀기: 안내에 맞춰 멈춘 뒤 **정지 후 참고 경로 계획**
5. 멈추려면 **정지**(ROS 명령). 다시 하려면 **종료** 후 **실행**. 실제 모터 구동 시에는 물리 비상정지를 따로 준비합니다.

이전 GUI 설정에 없어진 모드(예전 1~6번)가 저장돼 있으면 창을 열 때 자동 주차 모드로 바뀝니다.

자동 주차 실차 시험에는 `src/control/driving/driving.ino`를 Arduino에 올립니다. 이 펌웨어는
유효한 명령이 300ms 동안 들어오지 않으면 구동과 조향 출력을 끕니다.

창의 지도에 확정 공간(초록)·후보(노랑)·구조물(파랑)·벽(진회색)·차량(빨강)·계획 경로(주황)가 표시되고,
인식이나 주차가 실패하면 이유와 확인할 것을 한국어로 보여 줍니다.

### LiDAR + 두 IMU · 자동 전진부터 실차 주차까지

**2. 자동 주차 · LiDAR + IMU (+카메라 보조) → 실제 주차**는 저속으로 전진하며 두 정지 차량 사이를 탐색합니다. 같은 공간을 최신 지도에서 확인하고 트레일러 뒤쪽이 먼 차량을 지난 뒤 차체 여유가 확보되면 제어기가 정지합니다. 정지 자세와 공간을 다시 확인한 후 B 플래너로 경로를 만들고, 정지 자세부터 조향 속도 한계에 맞춰 경로를 다시 만든 뒤 견인차와 트레일러의 위치·방향을 함께 예측해 추종합니다(C++ 예측). 주행 중에는 LiDAR와 견인차·트레일러 IMU가 필요합니다.

**실차 출력 허용을 끄면** 같은 모드가 모터 없는 검증으로 동작합니다. 명령은 `/parking/field_test/request_cmd_vel`과 막힌 모터 토픽으로 가고, PWM 미리보기는 `/parking/motion_preview`에서 봅니다. 처음부터 주차 완료까지 검증하려면 위치와 지도가 갱신되는 시뮬레이션 입력이 필요합니다. main의 12월 7일 작업 기록에는 4.2m와 5.3m 합성 지도에서 주차 완료를 확인했다고 되어 있습니다. 12월 8일에 계획 단계만 다시 돌려 같은 결과를 확인했습니다(아래 "주차 칸 길이").

실차 출력을 허용한 실행(이 모드 포함)에서는 Cartographer를 전역 최적화를 끈 `field_lidar_only.lua`(IMU 융합 시 `field_imu_optional.lua`)로 실행합니다. 12월 1일 기록에서는 전역 보정 때문에 map→odom이 0.2–0.9 m씩 12번 튀었습니다. 주행 중 map→odom이 위치를 잡은 시점보다 3 cm 또는 0.5° 넘게 바뀌면 즉시 정지하며, 이유는 `SLAM map correction moved the parking frame`으로 표시됩니다. 이 경우 테스트를 다시 시작합니다.

1. 이전 시험과 같은 간격으로 두 차량을 왼쪽에 놓습니다. 견인차 바퀴와 트레일러를 일자로 맞추고 차 주변과 앞쪽 통과 구간을 비웁니다. 이 모드는 LiDAR·SLAM을 자체 실행하므로 기존 손밀기 SLAM, 주차 테스트, 모터 노드를 먼저 종료합니다.
2. `mvsim_slam_real`에서 `source tools/g6_env.bash`를 실행하고 `colcon build --base-paths src --symlink-install`로 변경을 반영합니다. 첫 실행에서는 GUI의 자동 주차 모드를 고르고 LiDAR와 두 IMU 포트를 설정한 뒤, 실차 출력 허용을 끈 채 **테스트 실행**을 눌러 센서와 공간 관측을 확인합니다.
3. 실차 시험에서는 같은 모드에서 Arduino 포트를 지정하고 **실차 출력 허용 → 테스트 실행**으로 시작합니다. 센서가 준비되면 사람이 차에서 떨어진 상태에서 **자동 주차 시작**을 한 번 누릅니다. 상단에는 전진 탐색, 자동 정지, 주차 칸 재확인, 경로 계획, 주차 추종 및 결과가 표시됩니다.
4. **주차 완료**는 두 차체가 칸 안에 들어가 정지한 상태입니다. **비상정지** 버튼을 누르면 모터 출력과 시험을 정지합니다. 센서 오류, 차체 안전 여유 부족, 계획 실패가 표시되면 마지막 화면과 bag을 남기고 **테스트 종료**를 누릅니다.

이 모드의 초기 구동값은 팀의 12월 4일 실측을 사용합니다. 전·후진 PWM 35, 탐색 속도 설정 0.10 m/s입니다. 조향은 `config/controller.yaml`에 적은 조향 7단 실측 각도(좌 14.2°, 우 12.2°)를 기준으로 합니다. 모든 실차 실행에서 플래너 상한은 둘 중 작은 ±12.2°로 제한되고, 제어기는 플래너가 낸 각도에 가장 가까운 단(약 2° 간격)을 보냅니다. 단과 각도가 비례한다는 가정은 아직 중간 단에서 실측하지 않았습니다. 처음 실제로 구동할 때는 바퀴를 띄워 전·후진 방향, 조향 부호와 비상정지에서 모터 출력이 0으로 돌아가는지 확인합니다. 실차가 미는 사람 없이 출발하고 경로를 추종하는지는 현장 시험에서 확인합니다.

**작은 점군이 나타났을 때.** 자동 주차에서 두 경계 차량이 계속 보이고 확정 칸 내부에만 작은 점유 덩어리가 생기면 최대 2.5초 동안 기존 확인 이력을 보관합니다. 이때 차량은 재확인으로 정지합니다. 같은 칸이 다시 비면 확인 횟수를 처음부터 쌓지 않고 진행합니다. 내부의 가장 큰 연결 덩어리가 0.03 m² 이하이고 전체 점유가 2% 이하일 때 이력 보관을 적용합니다. 점유가 지속되면 충분한 빈 직사각형을 다시 확인하거나 정지 상태로 남습니다. 경로와 정지 범위는 최신 지도의 점유 셀을 그대로 검사합니다.

**주차 칸 길이.** 자동 주차 계획기를 실제 설정 그대로 합성 지도에 돌렸습니다(조향 상한 ±12.2°, 조향 속도 20°/s, 계획 시간 90 s, 조향 속도에 맞춘 경로 재생성까지 포함). 두 차 사이 3.4–5.3 m가 모두 계획됐습니다. 4.2 m는 20 s 안에 계획됐고 차체 최소 여유는 0.21 m였습니다. 3.4 m는 85 s가 걸려 시간 제한에 가깝고, 여유도 하한 0.18 m에 딱 맞습니다. 첫 실차 시험은 4.2 m 안팎으로 놓고, 3.7 m 이하는 그다음에 시험합니다. 합성 지도는 깨끗한 상자 모양이고, 실차가 경로를 따라가는지는 별도로 확인해야 합니다. 예전에 적었던 "4.5 m 이상"은 손밀기용 시뮬레이션 결과였으며 자동 주차에는 맞지 않았습니다.

**자동 주차 후보 사전 검증.** 정지 후 계획 작업에서 각 후보를 조향 속도에 맞춰 다듬고, 10 Hz 제어기와 20 Hz 조향 단계 변환을 적용해 가상 주행합니다. 매 동작에서 0.4초 동안 명령이 지속되는 경우의 여유와 연결각을 검사합니다. 끝 자세까지 통과한 후보 중 같은 탐색 묶음에서 최소 여유가 큰 쪽을 우선합니다. 25 cm 이상은 동점으로 보고 기존 조향 순위를 적용합니다. 18 cm 하한과 출발 직전 및 주행 중 최신 지도 검사는 유지합니다. 결과는 출력 디렉터리의 `steering_priority_candidates.jsonl`과 `candidate_scheduler.jsonl`에 남습니다.

| 두 차 사이 | 주행 중심선에서 정차 차량 옆면까지 | 격자상 최소 여유 | 목표 뒤축 위치 오차 | 결과 |
|---|---|---|---|---|
| 3.7 m | 1.00 m | 20.0 cm | 2.7 cm | PARKED |
| 4.2 m | 1.00 m | 21.2 cm | 0.8 cm | PARKED |
| 4.2 m | 1.25 m | 25.0 cm | 1.4 cm | PARKED |

각 배치에서 0.99 × 0.55 m 상자 두 개를 5 cm 격자에 놓고 검출된 칸의 통과 정지 위치에서 시작한 단일 시험입니다. 바퀴 미끄러짐, SLAM 오차, 센서 지연, 모터 응답 지연은 포함하지 않았습니다. 격자상 여유는 실측 거리가 아닙니다. 1.25 m 배치에서 견인차의 최종 방향 오차가 약 4.2°로 5° 한계에 가까웠습니다. 첫 실차 비교 조건은 4.2 m 간격과 중심선 기준 1.00 m(차체 옆면 사이 약 72.5 cm)입니다.

빌드 후 `mvsim_slam_real`에서 `source install/setup.bash`를 실행하고 `OPENBLAS_NUM_THREADS=1 python3 -m pytest -qs tests/test_two_structure_control.py -k field_closed_loop`로 모터 없이 재현합니다.

**보정 파일 없이 쓰는 카메라 보조(선택).** [연결 설정]에 카메라 장치 경로를 넣으면 자동 주차 모드가 카메라를 보조로 켭니다. 정확한 카메라–LiDAR 보정은 필요 없고, 보정 파일도 필요 없습니다. 영상에 전동차가 크게 보인 순간의 LiDAR 위치를 기록하고, 그 왼쪽 0.5–1.8 m, 앞뒤 ±0.35 m 띠에 겹친 LiDAR 구조물을 "카메라도 차량으로 봄"으로 표시합니다. 신뢰도가 낮은 카메라 결과는 자동으로 거릅니다. (1) 인식 신뢰도 0.65 미만이거나 폭 200 px 미만인 상자는 차량으로 세지 않고, 그런 상자만 있는 프레임이나 검출기가 돌지 않은 프레임은 증거에서 아예 뺍니다. (2) 구조물마다 차량 프레임이 3개 이상이고 그 구조물을 본 프레임의 60% 이상이어야 차량으로 봅니다. 표시는 화면 안내와, 거의 같은 후보 칸 중 하나를 고르는 데에만 쓰고, 칸을 확정한 뒤에는 고르기에도 쓰지 않습니다. 카메라가 없거나 끊기거나 신뢰도가 낮아도 탐색·계획·주행은 LiDAR만으로 그대로 진행합니다. 12월 1일 녹화에서는 차량이 보인 영상의 79%, 빈 영상의 4%에서 이 띠에 지도 점유 셀이 있었습니다.

12월 8일 변경 내역(odom 기준 칸 유지, 전역 SLAM 끄기, 조향 상한, 실측 반영, 카메라 보조)과 검증 상태는 [FIELD_AUTO_CHANGES_20261208.md](FIELD_AUTO_CHANGES_20261208.md)에 정리했습니다.

같은 ROS 도메인에서 다음과 같이 녹화합니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
bash tools/record_parking_bag.sh
```

`/parking_test/observation`의 `bay_scan_check`는 확정된 칸의 두 경계 차량에
현재 LiDAR 스캔이 각각 몇 개의 지도 셀에서 대응하는지 기록합니다. 앞뒤 이동과
회전을 구분할 수 있을 때만 위치 보정 후보를 기록하며, 제어에 쓰는 위치는
Cartographer와 트레일러 IMU에서 가져옵니다.
12월 1일 마지막 손밀기 기록을 고정된 odom 기준으로 재생했을 때, 칸 확정 이후
스캔 1,069장 중 두 차량에 모두 대응한 스캔은 169장이었고 위치 보정 후보는 0건이었습니다.

### IMU 없이 손밀기 · 정지 위치와 참고 경로 확인

1. 12월 1일 시험과 비교하려면 두 정지 차량 사이 간격과 출발선을 그대로 두고, 실제 간격과 도로 쪽 옆거리를 줄자로 기록합니다. 두 차량은 진행 방향 왼쪽에서 평행하게 두고, 양쪽 차체가 LiDAR 높이에 걸리는지 확인합니다. 두 번째 차량을 지나 계속 밀 수 있도록 앞쪽 도로를 비웁니다.
2. 견인차 바퀴와 트레일러를 일자로 맞춥니다. ROS bag 녹화를 먼저 시작하고, 별도 터미널에서 새 LiDAR·SLAM 세션을 실행합니다. GUI의 **1. 손밀기 · LiDAR (IMU 없이) → 참고 경로**를 선택하고 **테스트 실행**을 누릅니다. 실측 카메라 보정 파일을 지정하면 같은 모드에서 카메라 보조도 켜집니다. 실차 출력은 끈 상태로 둡니다.
3. 출발선에서 **출발 대기**가 **공간 탐색 중**으로 바뀔 때까지 약 1초간 멈춥니다. 트레일러 뒤에서 조향하지 않고 천천히 밀면, 공간 확인 후 통과 위치까지 남은 거리가 표시됩니다. **공간 재확인 중**이 빨간 **밀기 중지**와 함께 뜨면 칸이나 정지 위치를 다시 확인하는 중이니 멈춥니다. 멈춘 상태에서 확인이 연속으로 약 1초 유지되면 진행 안내가 돌아옵니다. 센서·SLAM 오류로 뜬 **밀기 중지**는 유지되지 않습니다. 멈춘 채 기다리면 센서가 회복되는 대로 탐색을 이어 갑니다. 라이다 로컬 위치(odom)가 급변했을 때는 후보를 지우고 약 1초 정지한 뒤 다시 확인합니다. Cartographer의 지도 보정(map→odom 계단)은 차량 이동으로 보지 않습니다. 안내 연결이 끊겼거나 오류가 계속되면 원인을 확인한 뒤 **테스트 종료 → 테스트 실행**으로 다시 시작합니다.
4. **통과 위치 도달**로 멈췄다면 트레일러를 일자로 유지한 채 약 1초간 정지합니다. **참고 경로 생성 완료**와 지도상의 주황색 경로가 모두 보이면 해당 시험의 계획 단계가 성공한 것입니다. 계획이 실패하거나 공간을 잃었다면 새 시도를 시작하기 전에 정지 이유와 지도 화면을 저장합니다.

코드를 반영한 실차 워크스페이스에서 빌드합니다.

```bash
source /opt/ros/humble/setup.bash
source tools/g6_env.bash
colcon build --base-paths src --symlink-install --packages-select real_parking
```

녹화·LiDAR·GUI 터미널에 같은 `ROS_DOMAIN_ID`와 `ROS_LOCALHOST_ONLY`를 설정합니다. 아래 녹화를 먼저 시작합니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
bash tools/record_parking_bag.sh /scan_matched_points2 \
  /parking_test/observation /parking_test/manual_guidance /parking/survey_planned_path
```

새 LiDAR·SLAM은 별도 터미널에서 실행합니다. `lidar_port`는 실제 장치에 맞춥니다.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
source tools/g6_env.bash
ros2 launch mvsim_slam_real_bringup g6_slam.launch.py \
  lidar_port:=/dev/lidar_g6 frame_mode:=sensor use_imu:=false
```

GUI는 아이콘이나 `bash tools/run_two_structure_gui.sh`로 엽니다. 시험 뒤 bag은 Ctrl+C로 닫습니다.

해당 모드는 직선으로 정렬된 트레일러를 가정합니다. 목표 자세와 통과 위치의 차체 여유로 정지 위치를 찾고, 실제 정지 자세에서 최신 점유 지도로 주차 경로 전체를 검사합니다.

### 배치 기준 (창의 "배치 안내"와 같음)

| 항목 | 기준 |
|---|---|
| 구조물 | 진행방향 왼쪽에 두 개, 가로·세로 30 cm 이상, 벽에 붙어도 됨(벽보다 15 cm 이상 튀어나오면 됨) |
| 구조물 높이 | **LiDAR 스캔 높이(현재 0.687 m)보다 높게, 약 0.75 m 이상.** 더 낮은 구조물은 LiDAR를 낮게 달고 재측정 |
| 구조물 간격 (x) | 3.3~6.0 m (3.6 m 이상이면 한 번 후진으로 진입). 조향 25° 기준. 실차 상한 ±12.2°의 자동 주차는 3.4 m까지 계획됨(첫 시험 4.2 m 권장, 위 "주차 칸 길이" 참고) |
| 옆 (y) | 차 왼쪽 옆면 → 구조물 앞면 0.5~1.2 m |
| 앞 (x) | 출발 시 차 앞코 → 첫 구조물 1~10 m |
| 앞쪽 여유 | 두 번째 구조물 뒤로 도로 약 6 m (공간을 지나 멈춘 뒤 후진) |
| 오른쪽 | 차 오른쪽 옆면에서 0.3 m 이상 (후진할 때 앞부분이 오른쪽으로 돎). 검출은 오른쪽을 보지 않음 |
| 0.18 m 여유 | 계획된 주차 경로에서 견인차·트레일러 전체의 장애물 여유를 검사 |
| 손으로 밀 때 | 미는 동안은 모터 0·충돌 검사 없음 → 뒤에서 미는 사람이 잡혀도 멈추지 않음. 트레일러 뒤 가운데서 밀고 공간 옆 도로에 머물지 않기(사람이 지도에 남을 수 있음). [주차 시작] 전 1 m 이상 떨어지기 |

### 터미널로 직접 실행할 때 (창과 같은 명령)

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/g6_env.bash
ros2 launch mvsim_slam_real_bringup two_structure_parking_test.launch.py development_mode:=false start_g6_driver:=true lidar_port:=/dev/lidar_g6 tractor_imu_port:=/dev/imu_tractor trailer_imu_port:=/dev/imu_trailer require_camera:=false allow_lidar_only_motion:=true manual_survey:=true
ros2 service call /parking_test/start_parking std_srvs/srv/Trigger '{}'   # 밀기 모드: 멈춘 뒤
ros2 service call /parking_test/start_search std_srvs/srv/Trigger '{}'    # 자동 모드
ros2 service call /parking_test/stop std_srvs/srv/Trigger '{}'
```

## 좌측 주차공간 검출 (2026-11-09)

뒤쪽 벽 없이 왼쪽 두 구조물 사이를 카메라·LiDAR로 확인하는 별도 테스트는
[`two_structure_parking_test.launch.py` 사용 안내](tools/TWO_STRUCTURE_TEST.md)를 참조하세요.
주행 시작 명령 후 자동 전진 탐색·기존 주차를 수행하며, 손으로 미는 검증은 선택 옵션입니다.
깊이 기본값은 변경 가능한 1.10 m이고 기존 U자 검출 실행은 유지됩니다.

실차 `config/parking.yaml`의 `parking_side: left`는 출발 시 진행방향 왼쪽(+Y)의 U자 공간을 검색합니다. 자동주차 노드와 별도 진단용 `gap_detector`의 기본 방향도 왼쪽입니다. 오른쪽 배치는 `parking_side: right`로 선택합니다. 별도 진단 노드를 실행할 때는 `--ros-args -p parking_side:=right`로 지정할 수 있습니다.

검출기는 선택한 쪽의 벽 깊이, 내부 자유 공간, 목표 중심과 방향을 함께 계산합니다. `gap_min_lateral_m`의 실차 기본값은 0.55m이며, 출발 중심선에서 선택한 쪽으로 0.55~10m에 있는 점유 셀을 탐색합니다. 주행 중 충돌 검사는 주행 경로에서 차량과 트레일러가 차지하는 영역을 별도로 검사합니다. 실제 왼쪽 물체가 RViz의 `base_footprint` 기준 +Y에 표시되는지 확인해야 합니다.

실차 Ubuntu 워크스페이스에서 다시 빌드하고 기존 실행 명령으로 노드를 재시작합니다.

```bash
colcon build --base-paths src --symlink-install --packages-select real_parking mvsim_slam_real_bringup
source install/setup.bash
# 기존 launch로 재시작한 다음 기대값은 left
ros2 param get /tractor_parallel_parking_auto parking_side
# 기대값은 0.55
ros2 param get /tractor_parallel_parking_auto gap_min_lateral_m
```

ROS 없이 좌우 검출·회전된 시작 좌표·내부 장애물 및 미관측 영역 거부를 검증하려면 `python -m unittest discover -s tests -p test_gap_side.py -v`를 실행합니다. 실차 SLAM 및 주차 완료는 별도 검증이 필요합니다.

## B 개선 반영 (2026-10-27)

기존 B 개선을 `src/real_parking/real_parking/{vendor,optimizer}`에 반영한 버전입니다. 조향 7단계·PWM 변환(`real_vehicle_bridge/adapter.py`), 시리얼, Arduino를 포함합니다.

- 조향 primitive ±25/±15/0°(이전에는 ±35°가 25°로 잘려 ±25°가 중복).
- 경로 비용: 굴절각 20° 초과·조향 제곱 적분, 좌우 전환 가중치 0.25, 기어 변경을 clearance 다음 순위로.
- 최종 정지: 마지막 구간 허용치 0.12m, PARKED 위치 기준 0.20m, 종방향 부족 시 직선 보정(최대 2회).
- 후보 3개 병렬 탐색(spawn 프로세스, 첫 해 후 5초 대기). 작업자는 `real_parking.bootstrap.install_b()`로 B를 설치하며, 이를 위해 `executables/auto_parking`은 `__main__`에서만 실행됩니다.
- 상태 1초 이내 끊김은 정지 후 재개, 탐색 정지는 staging(목표 +7m) 위치, 굴절각 guard 정지 시 전진으로 트레일러를 편 뒤 재계획(최대 3회).
- 주차 칸 기준: `slot_length` 3.36, `slot_width` 1.10 (시뮬레이터 칸/차량 비율 적용, 실제 칸 약 3.6 × 1.15m). 당시 검출기는 1.5m 이내 벽을 제외했습니다.

Ubuntu 22.04 / ROS 2 Humble용 독립 트랙터–트레일러 자율주차 워크스페이스입니다. 기존 최종 B 탐지·Hybrid A*·steering-priority·C/D/E·LQR·주차 상태 머신과 Arduino 계층을 보존합니다. 하드웨어 없이 개발·검증하며 기본 구동은 비활성화입니다. 실측 본체 크기는 각각 0.99 × 0.55m입니다. 일자 정렬 시 트랙터 뒤끝→연결 축은 0.15m, 연결 축→트레일러 앞끝은 0.06m로, 본체 사이 간격은 0.21m이고 전체 길이는 2.19m입니다. 차축·센서·모터 값은 아직 PROVISIONAL입니다.

## G6 전방 기준 (2026-10-21 실물 확인)

라이다의 사용자가 지정한 실제 전방을 `laser_frame`의 **+X**로 맞췄습니다.
기본 `config/g6.yaml`의 `reversion: true`가 원시 스캔을 180° 회전시키며,
`g6_lidar.launch.py`와 `g6_slam.launch.py`가 이 설정을 함께 사용합니다.
기본 `rviz/g6.rviz`는 지도 +X를 오른쪽, +Y를 위쪽으로 표시합니다.
SLAM 시작 시 전방은 오른쪽이고, 이후 회전하면 지도 위 센서 방향도 함께 변합니다.
`g6_front_up.rviz`는 +X를 위쪽으로 표시하는 별도 화면 설정입니다.
정상 SLAM 거리 범위는 0.15~12m이며, 0.15~0.8m는 이번 방향 확인용 임시 설정입니다.

## 연결된 EBIMU와 G6 SLAM (2026-10-19)

새 IMU의 버전 응답은 `<imu9dofv612b>`이며, 현재 출력 설정은
`sof2/sog1/soa1/sots1/sor10`입니다. 115200 baud에서
`*qz,qy,qx,qw,gx,gy,gz,ax,ay,az,timestamp_ms\r\n`를 100Hz로 수신합니다.
`ebimu_slam.yaml`은 이 형식을 ROS `sensor_msgs/Imu`로 변환합니다.
자이로는 deg/s→rad/s, 중력을 포함한 가속도는 g→m/s²로 변환하고,
쿼터니언은 ROS x,y,z,w 순서로 재배열합니다. 기본 센서 축을 그대로 유지하며,
물리적 장착 방향은 별도 TF로 지정합니다. 수신 중 설정·보정 명령은 보내지 않습니다.
센서 timestamp는 파싱하지만 ROS header에는 호스트 수신 시각을 사용하며,
버스트 수신 시 10ms 간격으로 보간합니다. 센서와 라이다의 하드웨어 시계 동기화는 하지 않습니다.

```bash
# 이 README가 있는 워크스페이스에서 실행
source /opt/ros/humble/setup.bash
source install/setup.bash
# 현재 확인한 /dev/serial/by-id/... 포트를 ebimu_slam.yaml에서 사용
ros2 launch mvsim_slam_real_bringup ebimu.launch.py
# 다른 터미널 (동일하게 source)
ros2 topic echo /tractor/imu/data --qos-reliability best_effort
```

G6와 함께 사용하려면 `config/g6_imu_mount.yaml`의 `xyz`(m), `rpy`(rad)에
**laser_frame 기준 IMU 위치와 축 방향의 실측값**을 채우고 `measured: true`로 설정합니다.
IMU 드라이버의 `mounting_rpy`는 0으로 둡니다. sensor 모드는 차체 좌표 측정 없이
라이다 기준 자세를 발행하며, Cartographer tracking origin은 IMU 위치입니다.

```bash
# 위의 독립 IMU 실행을 종료한 뒤 실행. G6_PORT는 실제 라이다 포트로 설정.
G6_PORT=/dev/lidar_g6
ros2 launch mvsim_slam_real_bringup g6_slam.launch.py \
  lidar_port:="$G6_PORT" frame_mode:=sensor use_imu:=true \
  imu_port:=/dev/imu_tractor \
  enable_rviz:=true
```

이미 실행 중인 IMU 노드를 사용하려면 `start_imu:=false`를 지정합니다.
이미 실측 TF를 다른 노드가 발행한다면 `publish_imu_tf:=false`를 지정합니다.
vehicle 모드는 기존 실측 LiDAR mount와 base_footprint 기준 IMU mount가 필요합니다.
IMU 융합은 기본 OFF이고, 실측하지 않은 IMU TF 파일로는 융합 실행을 거부합니다.
현재 두 UART 장치에 같은 포트를 지정할 수 없습니다.

실기 검증: `/tractor/imu/data` 958개, 100Hz, 가속도 크기 9.65–9.92m/s²,
정규화된 쿼터니언과 증가하는 header 시각을 확인했습니다. 별도 ROS domain에서
실제 Cartographer의 해당 IMU 토픽 구독과 설정 로딩까지 확인했습니다.
당시 라이다가 연결되어 있지 않아 실제 scan 융합·지도 생성은 미검증이며,
센서 장착 좌표도 아직 미측정입니다. 결과는
`diagnostics/imu_new_20261019/slam_live_summary.json`에 있습니다.
아래 기존 개발 기록의 하드웨어 미검증 설명은 초기 작업 시점 기준입니다.

## 빌드와 기본 실행

트랙터·트레일러 IMU는 실제 조회한 설정 30개가 동일합니다 (2026-10-24).
두 센서는 동일한 115200 baud / Quaternion·gyro·중력 포함 accel·timestamp / 100Hz
프로파일을 사용하고, 고정 장치명은 `/dev/imu_tractor`, `/dev/imu_trailer`입니다.
`imu.yaml`의 드라이버 축 보정은 둘 다 0이며, 트레일러의 반대 장착 방향은
`vehicle_geometry.yaml`의 `trailer_imu_offset` yaw=π에서 한 번만 적용합니다.
개별 센서 보정값·영점·bias는 복사하지 않았으며 실제 축 방향·수평 정렬은 추가 검증이 필요합니다.

```bash
# ROS와 workspace를 source한 터미널. 다른 IMU 노드를 종료한 뒤 실행.
ros2 launch mvsim_slam_real_bringup dual_imu.launch.py
# 기존 센서 TF 발행기가 이미 있다면 publish_sensor_tf:=false 추가.
```

위 명령은 IMU 두 개와 센서 정적 TF만 실행하며 차량 제어·센서 보정은 하지 않습니다.
실기 검증에서 두 토픽은 각각 약 100Hz, 장착 TF는 tractor yaw=0°·trailer yaw=180°로
확인했습니다. 결과: `diagnostics/imu_match_20261024/dual_imu_live_summary.json`.

Ubuntu 22.04와 ROS 2 Humble에서 저장소 루트를 기준으로 실행합니다. `rosdep`의 인덱스가 초기화되어 있고 `cmake`, C/C++ 컴파일러, `colcon`이 설치되어 있어야 합니다.

```bash
cd mvsim_slam_real
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y

cmake -S third_party/YDLidar-SDK -B third_party/YDLidar-SDK/build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF \
  -DCMAKE_INSTALL_PREFIX="$PWD/third_party/ydlidar_sdk_install"
cmake --build third_party/YDLidar-SDK/build --parallel
cmake --install third_party/YDLidar-SDK/build

source tools/g6_env.bash
colcon build --base-paths src --symlink-install
source install/setup.bash
ros2 launch mvsim_slam_real_bringup real_parking.launch.py enable_actuation:=false
```

수동 조종 또는 두 IMU 상대각 시각화에 2D RViz 패키지가 필요하면 같은 폴더에서 `bash visualization/tractor_trailer_rviz_2d/scripts/build.bash`를 실행합니다. `tools/udev/`에 있는 규칙은 원본 실험의 물리 USB 소켓 기준입니다.

기본 `development_mode=true`, LiDAR gateway·두 IMU·Cartographer·TF·상태추정·B AutoParking·Adapter를 실행합니다. IMU는 장치를 열지 않습니다. LiDAR 입력은 `/lidar_raw` 표준 LaserScan이며 입력이 없으면 SLAM·추정 상태는 unavailable입니다. 비전·RViz·시리얼 송신은 기본 비활성화입니다. `enable_rviz:=true`로 RViz를 표시합니다. 하드웨어 대신 정상 측정을 생성하지 않습니다. 실제 하드웨어 실행은 이번 작업에서 수행하지 않았습니다.

Launch 옵션: `development_mode`, `enable_lidar`, `lidar_driver` (`external` 또는 `rplidar`), `enable_tractor_imu`, `enable_trailer_imu`, `enable_slam`, `enable_imu_fusion`, `enable_vision`, `enable_rviz`, `enable_actuation`, `geometry_file`, `output_directory`, `lidar_port`, `tractor_imu_port`, `trailer_imu_port`, `arduino_port`, `camera_path`, `vision_model`.

Launch 자식 Python 노드는 `PYTHONNOUSERSITE=1`을 사용합니다. 이 PC의 사용자 NumPy와 시스템 SciPy 버전 충돌을 피하며 전역 환경이나 설치를 변경하지 않습니다. 개별 노드와 테스트도 필요하면 아래처럼 해당 셸에서만 지정합니다.

```bash
export PYTHONNOUSERSITE=1
export PYTHONDONTWRITEBYTECODE=1
GEOMETRY="$PWD/src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml"
```

## 개별 실행

두 차량을 일자로 정지시킨 뒤 센서 안정화를 기다리고 각 IMU의 초기 대비 좌우 회전량을
2D RViz에서 보려면 `bash tools/run_relative_yaw.sh`를 실행합니다.
기본 5초 안정화 후 READY를 표시하며 IMU는 Cartographer에 입력하지 않습니다.
실행·준비 조건·기준 재설정은 [초기 대비 좌우 회전량 안내](tools/RELATIVE_YAW.md)를 참조하세요.

카메라 없는 WASD 수동조종과 SLAM은 `ARDUINO_PORT=/dev/ttyACM0 bash tools/run_manual_slam_wasd.sh`로 함께 실행합니다. `ARDUINO_PORT`에는 확인한 장치 경로를 넣습니다. 기존 센서 별칭이 없다면 `LIDAR_PORT`, `TRACTOR_IMU_PORT`, `TRAILER_IMU_PORT`도 지정할 수 있습니다.
`ros2_parking` 데이터 수집기와 같은 방식으로 W/S는 PWM ±10(한계 ±250), A/D는 조향 ±1(한계 ±7),
R은 속도·조향 초기화, F는 전체 종료입니다. 0.1초마다 증감하며 키를 떼어도 값을 유지합니다.
동시 입력은 W > S > A > D > R > C > F 우선순위입니다. 카메라 연결·C 촬영 기능만 제외했습니다.
시작 RViz는 두 차체가 일자로 평행하며, 5초 안정화 후 첫 READY에서 양쪽 회전량을 0°로 시작합니다.
수동조작은 Arduino에 직접 전송하며 SLAM은 관찰용입니다. 실제 두 차체도 일자로 정렬하고 시작합니다.

기존 터미널 키보드 진단과 SLAM 수신 상태 확인 도구는
[`tools/manual_slam_check.py`](tools/manual_slam_check.py)입니다.
실행 방법과 기존 제어기 연결 조건은 [수동 SLAM 확인 안내](tools/MANUAL_SLAM_CHECK.md)를 참조하세요.

아래 명령은 위의 ROS 환경을 source한 새 워크스페이스에서 실행합니다. 하드웨어 수신은 기본 OFF입니다. 알고리즘 독립 노드들은 통합 AutoParking과 함께 구동할 필요가 없습니다.

| 기능 | 실제 실행 명령 |
|---|---|
| 표준 LiDAR Processor/Gateway | `ros2 run real_vehicle_bridge lidar_gateway` |
| 선택 RPLidar Publisher (장치 OFF) | `ros2 run real_vehicle_bridge rplidar_source` |
| 기존 LiDAR Processor | `ros2 run lidar_perception_pkg lidar_processor_node` |
| Tractor IMU (장치 OFF) | `ros2 run ebimu_driver ebimu_node --ros-args -r __node:=tractor_imu -p output_topic:=/tractor/imu/data -p frame_id:=tractor_imu_link` |
| Trailer IMU (장치 OFF) | `ros2 run ebimu_driver ebimu_node --ros-args -r __node:=trailer_imu -p output_topic:=/trailer/imu/data -p frame_id:=trailer_imu_link` |
| 정적 센서 TF | `ros2 run real_vehicle_bridge sensor_tf --ros-args -p geometry_file:="$GEOMETRY"` |
| Cartographer·OccupancyGrid | `ros2 launch mvsim_slam_real_bringup slam.launch.py` |
| 상태추정 | `ros2 run real_vehicle_bridge state_estimator --ros-args -p geometry_file:="$GEOMETRY"` |
| Gap Detector (진단) | `ros2 run real_parking gap_detector` |
| B Hybrid A* (진단) | `ros2 run real_parking hybrid_astar --ros-args -p geometry_file:="$GEOMETRY"` |
| LQR (독립 출력) | `ros2 run real_parking lqr --ros-args -p geometry_file:="$GEOMETRY"` |
| Arduino Adapter (출력 OFF) | `ros2 run real_vehicle_bridge control_adapter --ros-args -p geometry_file:="$GEOMETRY"` |
| 전체 B 상태 머신 | `ros2 run real_parking auto_parking --ros-args --params-file src/mvsim_slam_real_bringup/config/parking.yaml -p world_file:="$GEOMETRY" -p blocked_debug_directory:="$PWD/log/manual"` |

원본 LiDAR Publisher의 정식 엔트리는 `ros2 run lidar_perception_pkg lidar_publisher_node`입니다. 포트가 하드코딩되어 있으므로 이번 개발에서는 실행하지 않았습니다. 신규 Publisher/Gateway를 권장합니다. 원본 setup에 등록된 `lidar_obstacle_detector_node`와 `traffic_light_detector_node`는 실제 모듈이 없는 기존 항목이어서 실행 대상으로 안내하지 않습니다.

원형 Arduino 송신기의 엔트리는 `serial_communication_pkg / serial_sender_node`입니다. **장비 준비 후에만** `ros2 run serial_communication_pkg serial_sender_node --ros-args -p port:=<ARDUINO_PORT> -p sub_topic:=/topic_control_signal`로 지정합니다. 이번에는 실행하지 않았습니다. 펌웨어와 시리얼 패키지를 수정하지 않습니다.

## 센서·차량 설정

설정은 `src/mvsim_slam_real_bringup/config/`에 있습니다. YAML 변경 후 `colcon build --base-paths src --symlink-install`을 실행합니다.

- `vehicle_geometry.yaml`: 본체 간격 `connection_length`는 트랙터 뒤끝→연결 축 `tractor_rear_to_hitch_distance`와 트레일러 앞끝→연결 축 `trailer_front_to_hitch_distance`의 합입니다. 두 거리는 비대칭으로 설정할 수 있습니다. 독립 wheelbase, rear axle, steering axis, trailer axle, hitch, hitch-to-axle, connection length, max steer/rate, 전후진 속도, LiDAR·두 IMU 오프셋. 위치 m, 각도 rad. 서로 일치하지 않는 기구학 값은 거부합니다. 트레일러는 동적 힌지 관계입니다. 계획 기준점은 트랙터 뒤 차축, SLAM tracking frame은 차체 중심입니다.
- `imu.yaml`: EBIMU-9DOFV6 두 개의 독립 port, topic, frame, baud, axis correction. 실제 수신을 활성화하려면 `development_mode=false`와 각 포트를 명시합니다. 두 포트가 같으면 Launch가 거부합니다.
- `lidar.yaml`: LiDAR 모델은 미정입니다. 선택한 제조사 ROS 드라이버를 `/lidar_raw`로 연결합니다. RPLidar 호환 장치에만 `lidar_driver=rplidar`와 `lidar_port`를 지정합니다. `clockwise`, offset, ranges는 장치 확인 후 설정합니다. 실제 beam timestamp가 없는 legacy RPLidar binning은 instantaneous 근사입니다.
- `controller.yaml`: PWM/(m/s), 조향/모터 방향, 속도·명령 신선도와 확인 플래그. 변환 계수·부호는 실측 전 미확정입니다. `enable_actuation=false`가 기본입니다.
- `hardware.yaml`: 확정 IMU/미정 LiDAR와 구동 비활성화 현황. 포트는 Launch 인자로 받으며 이 파일은 장비 설정 기록입니다.
- `parking.yaml`: 기존 B slot prior, 검색 속도, LQR 속도 factor, timeout, 완료 조건. slot prior는 탐지된 공간 치수와 구분됩니다. 원본 탐지 조건·.18m clearance·30/35° 관절각 한계는 보존했습니다.
- `slam.yaml`, `reference_lidar_only.lua`: 최종 B 기본 설정. `reference_imu_optional.lua`는 별도 선택이며 실제 센서 fusion은 미검증입니다.

EBIMU 기본 수신 형식은 `*Roll,Pitch,Yaw,gx,gy,gz\r\n`이며 gyro DPS를 rad/s로 변환합니다. 수신 노드 시작 시 `<cg>`나 설정 명령은 보내지 않습니다.

```bash
# 아래는 OFFLINE PREVIEW만 합니다. 장치 접속·송신 없음.
ros2 run ebimu_driver ebimu_configure configuration
ros2 run ebimu_driver ebimu_configure version
ros2 run ebimu_driver ebimu_configure configure
ros2 run ebimu_driver ebimu_configure calibrate_gyro
```

향후 실제 설정 전송에는 `--send --port <IMU_PORT>`가 별도로 필요하고, gyro 보정에는 `--stationary-confirmed`가 추가로 필요합니다. 기본 configure는 `<sem0><soc1><sof1><sog1><soa0>` 및 나머지 추가 채널 OFF, `<sor10>` 100Hz를 사용합니다. 선택적 IMU fusion은 `<soa1>` 중력 포함 가속도 9필드가 필요합니다: configure `--accelerometer`와 Launch `enable_imu_fusion=true`를 함께 설정해야 합니다. 실제 중력 방향·축·장착 자세를 검증한 뒤 사용합니다. `<soa0>` 측정 부재를 정상 가속도로 채우지 않습니다.

## 알고리즘 인터페이스

통합 AutoParking은 `/parking/state`, `/parking/detection_map`, `/tractor/localization/local_map`, chassis polygons를 받고 `/parking/request_cmd_vel`을 발행합니다. 이 Twist의 angular.z는 **yaw rate rad/s**이며 조향 rad가 아닙니다. Adapter가 `atan(wheelbase*omega/v)`로 복구합니다. Adapter preview는 `/parking/motion_preview`, 기존 메시지 출력은 `/topic_control_signal`입니다. 기본 모드에서 후자는 메시지를 발행하지 않습니다.

독립 Hybrid A*는 `/parking/planner_request` String JSON `{ "start":[x,y,yaw0,yaw1], "goal":[x,y,yaw0,yaw1], "gears":[1,-1] }`를 받고 최신 planning map으로 계획합니다. `/parking/planner_result`는 `valid,states,gears,steering` 또는 실패 reason을 담습니다. 독립 LQR는 이 결과와 `/parking/state`를 받아 `/parking/lqr_cmd_vel`에 출력합니다. 통합 AutoParking의 제어 토픽과 구분하며 독립 도구를 무조건 Adapter에 remap하지 않습니다. Gap 진단은 `/parking/gap_observation`, `/parking/diagnostic_target`입니다.

TF: Cartographer만 map→odom→base_footprint를 발행합니다. sensor_tf는 센서·base_link·local_map 정적 TF, estimator는 base_footprint→trailer_link 동적 TF를 발행합니다. RViz는 scan/map/양 차체 pose/TF/측정 Target/양 차체 계획 경로/실제 tracking path/제어 reference/주차 상태를 표시합니다.

## 비전 보존

기존 camera_perception_pkg, debug_pkg, decision_making_pkg의 소스를 포함합니다. 예제 영상과 데이터셋은 별도로 준비합니다. 카메라 장착·모델 준비 후 `ros2 launch mvsim_slam_real_bringup vision.launch.py camera_path:=<CAMERA_PATH> model:=<MODEL_FILE> device:=cpu`를 사용합니다. 이 Launch는 perception만 실행합니다. 원본 `launch_pkg/main.launch.py`는 구동 노드를 포함하므로 새 개발 모드에서 사용하지 않습니다.

### 라바콘·흰색 전동차 후보 및 라이다 겹침 확인

`parking_vision_diagnostic.launch.py`는 기존 USB 카메라 한 대에서 주황색 라바콘과 흰색 차체 후보를 OpenCV 색·윤곽으로 찾습니다. 전동차 후보는 조명과 흰색 배경에 따라 오검출될 수 있습니다. 진단 영상은 `/parking_vision/objects_overlay`에서 확인합니다.

```bash
colcon build --base-paths src --symlink-install --packages-select camera_perception_pkg mvsim_slam_real_bringup
source install/setup.bash
ros2 launch mvsim_slam_real_bringup parking_vision_diagnostic.launch.py \
  camera_path:=/dev/v4l/by-id/<카메라_장치>
```

카메라가 이미 이미지를 발행 중이거나 bag을 재생한다면 `camera_path` 대신 `image_topic:=/기존_이미지_토픽`을 전달합니다. `detector_params:=/절대경로/params.yaml`로 `/parking_vision/parking_object_diagnostic`의 `ros__parameters`에 `roi_top`(기본 `0.25`, 영상 위쪽 제외 비율), `cone_hue_min`, `cone_hue_max`, `white_saturation_max`, `white_value_min`을 지정할 수 있습니다.

카메라를 후방 프레임 왼쪽에 고정한 뒤, 카메라 해상도와 초점 상태를 유지하고 왼쪽 주차 구역이 시야에 들어오는지 확인합니다. G6는 한 높이만 스캔하므로 설치 전에 시험용 콘과 전동차 높이에서 실제 반사가 들어오는지 `/scan`으로 확인합니다. 장착 후 `calibration_file:=/절대경로/실측값.json`을 추가하면 기본 `/scan`의 유효 거리점을 영상에 그립니다. 입력이 다른 경우 `scan_topic`으로 지정합니다. JSON 필드는 다음과 같습니다.

| 필드 | 값 |
|---|---|
| `image_size` | 내부 보정을 수행한 `[width, height]` |
| `camera_frame` | 이미지 `header.frame_id`. 위 launch의 카메라를 쓰면 `parking_left_camera_optical_frame` |
| `scan_frame` | 실제 `/scan` 메시지의 `header.frame_id` |
| `camera_matrix`, `distortion_coefficients` | OpenCV 핀홀 모델의 3×3 내부 행렬과 왜곡 계수 |
| `lidar_to_camera_rotation`, `lidar_to_camera_translation_m` | 스캔 프레임에서 카메라 광학 프레임(+X 오른쪽, +Y 아래, +Z 앞)으로 변환하는 3×3 회전과 3개 이동값(m). `p_camera = R @ p_scan + t` |

왼쪽을 보는 장착의 초기 투영을 확인할 때는 실측 내부 보정과 프레임 필드는 그대로 두고,
두 실측 외부 변환 필드 대신 `"left_mount_estimate": {"height_below_lidar_m": <높이차>}`를
넣습니다. 높이차는 LiDAR가 카메라보다 높은 거리(m)입니다. 생략 가능한 초기값은
`forward_m=0`, `left_m=0.275`, `yaw_deg=90`, `pitch_deg=0`, `roll_deg=0`입니다.
장착 값의 축은 LiDAR 기준 전방·왼쪽·위이고, 각도는 오른손 기준입니다.
추정 상태는 영상 오버레이에 표시되며, 실제 주차공간 확정에는 실측 외부 변환을 사용합니다.

#### 받침대 위 전동차와 C920 장착 각도 확인

동일한 C920의 초점, 줌, 640×480 영상 영역이 그대로라면 거치대 각도를 바꿔도 내부 행렬과 왜곡 계수를 재사용합니다. 카메라를 움직인 뒤에는 LiDAR 기준 회전과 렌즈 중심 위치를 다시 확인합니다. 체커보드 21장의 RMS 0.251 px는 카메라 내부 보정 오차입니다. 두 센서의 정렬 오차는 별도로 확인해야 합니다.

**차체 점군으로 후보 선택 보조**는 손밀기와 자동 주차 모드에서 동작합니다. 기존 미리보기 파일에는 이 기능이 꺼져 있으므로 아래 버튼으로 새 파일을 만듭니다. 입력한 장착값과 높이차 ±2.5 cm, 하향각·좌향각 각각 ±2°의 8개 조합에서 모두 같은 전동차 박스에 대응하는 연속 LiDAR 점을 3개 이상 찾습니다. 이 범위는 설치 오차를 시험하기 위한 가정입니다. 실제 외부 보정을 대신하지 않습니다.

전동차 검출 신뢰도는 0.65와 사용자 설정 중 큰 값을 적용합니다. 영상과 스캔의 시각차는 최대 100 ms입니다. 1초 안에 서로 다른 영상과 스캔에서 odom 기준으로 새 점의 80% 이상이 이전 점에서 12 cm 이내에 있으면 보조 근거로 저장합니다. A와 B는 서로 다른 시점에 관측해도 됩니다. 양쪽 모두 대응하면 `/parking_test/observation`의 `projected_pair`가 참이 됩니다. 같은 깊이 관측 조건에서 가장 가까운 후보보다 최대 35 cm 더 먼 후보까지 비교하며, 실측 보정이 우선입니다. 추정 대응은 이미 선택한 칸을 바꾸거나 필수 카메라 확인, 장애물 및 거리 검사를 대신할 수 없습니다.

1. GUI **연결 설정 → C920 장착 추정값 만들기 · 차체 대응 보조**에서 스캔면과 렌즈 중심의 높이차(cm), LiDAR 기준 하향각(°)을 입력합니다. 초기값 12.5 cm와 0°는 시험 가정입니다. 좌측 27.5 cm, 전후 차이 0, 좌향 90°, 롤 0을 가정합니다. 생성 파일은 `~/.config/trailer_parking/`에 저장되고 카메라 보정 칸에 들어갑니다. 기존 실측 보정 파일로 돌아가려면 그 경로를 다시 입력합니다.
2. 카메라 경로를 입력하고 실차 출력이 꺼졌는지 확인합니다. ONNX가 없으면 **카메라 검출 방식 → 색상·윤곽 진단**을 선택할 수 있습니다. 이때는 색과 윤곽으로 후보를 그리며 점군으로 차량 후보를 고르는 보조 기능은 꺼집니다. 실제 보조에는 기존 모델 또는 바퀴 장착 보강 모델을 선택합니다.
3. 센서가 연결된 상태에서 테스트 실행 후 차를 정지한 채 영상을 봅니다. 자동 주차 시작은 누르지 않습니다. 청록은 영상 안에 투영된 전체 점, 초록은 박스나 윤곽 안에서 선택한 가까운 연속 점군입니다. 초록 점이 실제 차체에 붙는지 가까운 거리와 먼 거리, 화면 양쪽에서 확인합니다. 배경이나 받침대도 겹칠 수 있습니다. 추정값으로 만든 점군은 보정된 차량 확정 근거로 전달되지 않습니다.
4. 각도를 조절하면 테스트를 종료하고 장착값을 다시 생성합니다. `record_parking_bag.sh`는 대응 통계를 기록합니다. 원본 영상도 필요하면 `bash tools/record_parking_bag.sh /parking_vision/image_raw`로 기록합니다.

`python3 tools/c920_mount.py`는 중심선에서 1 m 떨어진 가상의 측면을 검사합니다. ROS 환경에서 `python3 tools/c920_mount.py --bag <rosbag_mcap 디렉터리>`는 FILE zstd 녹화의 /scan만 읽어 비교합니다. 압축 해제에는 임시 디스크 공간이 필요합니다.

12월 1일 18:42:43 기록에서 LiDAR 전후 ±20 cm, 좌측 77.5~147.5 cm의 805점(2,367장 중 215장)을 가상 투영했습니다. 높이차 10~15 cm에서 0°와 5° 하향은 모두 화면에 들어왔고 201장에서 3점 이상 연속됐습니다. 18.15° 하향은 모두 화면 밖이었습니다. 이 표본은 실제 A·B 차량으로 분류한 점군이 아니며 가상 각도에서의 영상 검출률을 나타내지 않습니다.

개별 perception 엔트리: `image_publisher_node`, `yolov8_node`, `parking_space_detector_node`, `parking_space_info_extractor_node`, `car_detector_node` (camera_perception_pkg), `path_visualizer_node`, `yolov8_visualizer_node` (debug_pkg). 기존 motion_planner_node와 parking_space_path_planner_node(decision_making_pkg)는 보존했지만 새 제어와 동시에 실행하지 않습니다. 이 환경의 ROS Python에서 torch가 없어 YOLO 런타임은 미검증/의존성 미충족입니다. 모델 weights도 별도 준비해야 하며 핵심 빌드·실행에는 영향을 주지 않습니다. 시스템 Python 패키지는 변경하지 않았습니다.

## 하드웨어 없는 검증

```bash
# 이 README가 있는 워크스페이스에서 실행
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=221 ROS_LOCALHOST_ONLY=1 \
  /usr/bin/python3 -m pytest tests -q
PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID=222 ROS_LOCALHOST_ONLY=1 \
  OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 tools/ros_smoke.py
```

ros_smoke는 별도 ROS domain에서 합성 센서 메시지를 생성합니다. 기본 데이터 없는 Launch 확인과, 합성 LaserScan→실제 Cartographer→gyro state→B 검색 상태→Adapter preview 및 입력 중단을 검사합니다. **실차·센서 테스트가 아닙니다.** 생성된 정상 데이터는 SYNTHETIC_ONLY fixture임을 로그와 JSON에 명시합니다. 검증 로그는 `verification/`에 저장합니다. 최종 11개 패키지 빌드, 20개 테스트, 기본/합성/선택 설정 Launch와 정상 종료가 통과했습니다. 자세한 범위는 [VERIFICATION.md](VERIFICATION.md)에 있습니다.

## 센서 연결 전에 남은 일

차축·힌지·센서 위치, 연결봉·축간거리·최대 조향을 실측하고 YAML을 맞춥니다. 센서 축 방향/조향 부호/모터 변환 계수와 UART 설정을 검증해야 합니다. 초기 실제 관절각을 정렬하고 gyro bias를 확인해야 합니다. `geometry_confirmed`, `initial_alignment_confirmed`, `trailer_bias_confirmed`, 모터 scale/polarity 확인 전 구동 Launch는 거부합니다. LiDAR 모델 선정, 카메라/YOLO 의존성·모델 준비, 실제 SLAM·각도·제어 검증은 별도 후속 작업입니다.

`src/control/driving/driving.ino`의 Arduino 수신 watchdog은 유효한 명령이 300 ms 동안
끊기면 구동과 조향 출력을 끕니다. 실차 시험 전에 이 펌웨어를 올리고 물리 비상정지를 준비합니다.
