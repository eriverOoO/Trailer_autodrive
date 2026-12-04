# 01. 기존 시스템 분석 (Trailer_autodrive `main`, 2026-12-04 기준)

대상 저장소: `Trailer_autodrive` (branch `main`, HEAD `052b6c6`). 이 문서는 읽기 전용 분석 결과이며 원본 저장소는 수정하지 않았다.
경로는 저장소 루트 기준 상대경로이고, 특별한 언급이 없으면 `mvsim_slam_real/` 아래이다. `파일:줄` 형식으로 인용한다.

표기:
- **[실행 검증]** 이 분석 중 실제로 실행해서 확인한 것
- **[코드 확인]** 소스를 읽어 확인한 것 (실행하지 않음)
- **[추론]** 코드/수치에서 유도한 판단 (검증되지 않음)

---

## 0. 요약

| 항목 | 결론 |
|---|---|
| 2구조물 시험 경로 | `two_structure_parking_test.launch.py` → `real_parking.launch.py::launch_nodes()` 재사용 → 노드 `two_structure_parking_test` (`TwoStructureParkingTest(CameraAssociationEvidence, AutoParking)`) |
| Cartographer | 기본 `reference_lidar_only.lua` (IMU 미사용, `use_imu_data=false`), 2D, `tracking_frame=base_footprint`, 격자 0.05 m, `/map` 1 Hz |
| 맵 소비 | `/map` → `state_estimator`가 `/parking/detection_map`(탐지용)과 `/tractor/localization/local_map`(충돌용)으로 재발행, frame `local_map`(= `map`과 항등 TF) |
| 셀 의미 | `-1` 미관측, `0..49` free, `>=50` occupied. 계획/충돌 격자는 **미관측=장애물**, 탐색 정지 격자만 미관측=free |
| 상태 | `[rear_axle_x, rear_axle_y, tractor_yaw, trailer_yaw]` — 트랙터는 Cartographer TF, 트레일러 yaw는 **트레일러 IMU z각속도 적분**(드리프트 보정 없음). 듀얼 IMU 상대 yaw는 주차 경로에 쓰이지 않음 |
| 카메라 | YOLO11n `ride_on_car` ONNX(416×416, 단일 클래스, conf 0.65) 박스 → 실측 보정 JSON으로 `/scan` 점 투영 → 박스 안 LiDAR 점 묶음(`scan_xy`)을 증거로 사용. 카메라는 **LiDAR 구조물 2개를 "확인"만** 하며 새 기하를 만들지 않음 |
| 플래너 | `HybridAStar(geometry, footprints, grid, timeout).parking_plan(start, goal, road_y, staging_distances)` + `install_b()` 패치(네이티브 clearance, shot connector, resumable, steering-priority) |
| 헤드리스 폐루프 | 저장소에 **Gazebo 없이 이 차량 기하로 도는 기성 폐루프 시뮬레이터는 없음**. 단, 벤더 모듈만으로 탐지→계획→추종→충돌/주차 판정 루프를 구성할 수 있고 실제로 실행해 성공 확인 **[실행 검증]** (§10) |

---

## 1. 센서·차량 기하

### 1.1 차량 (`src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml`) [코드 확인]

| 값 | 내용 | 위치 |
|---|---|---|
| 트랙터/트레일러 차체 | 0.99 × 0.55 m (각각) | `vehicle_geometry.yaml:7-10` |
| 휠베이스 | 0.55 m | `:11` |
| 트랙터 후륜축 | 차체 중심 기준 x=-0.305 | `:12-16` |
| 히치 | 트랙터 차체 중심 기준 x=-0.645 (후단 뒤 0.15 m) | `:27-31,36` |
| 히치→트레일러 축 | 0.86 m | `:33` |
| 최대 조향 | 25° (0.4363 rad), 조향 rate 0.9 rad/s | `:38-39` |
| 속도 | 전진 0.14 m/s, 후진 0.08775 m/s | `:40-41` |
| LiDAR 장착 | x=-0.4, y=0, **z=0.687 m**, pitch +1.397°(nose-down), roll/yaw 0 | `:42-51` |
| 트랙터 IMU | x=0.272, z=0.295, 방향 "pending" | `:52-60` |
| 트레일러 IMU | x=0.28, z=0.295, yaw=π | `:61-72` |
| 확정 플래그 | `initial_articulation_rad 0`, `trailer_gyro_bias_rad_s 0.0`, 모두 `*_confirmed: true` | `:73-77` |

파생 모델 (`src/real_vehicle_bridge/real_vehicle_bridge/geometry.py:18,34-41`) — **[실행 검증]** 출력:
`Geometry(wheelbase=0.55, hitch_offset=0.34, trailer_length=0.86, max_steer=0.4363)`,
`Footprints.size=[2.19, 0.55]`, `center_offset=[-0.295, 0]`.
트랙터 다각형(후륜축 기준) `[-0.19..0.80]×[-0.275..0.275]`, 트레일러 다각형(히치 기준) `[-1.05..-0.06]×[-0.275..0.275]`. 실차 기하에는 바퀴 envelope가 없다(`tractor_wheels=()`).

### 1.2 LiDAR (G6)

- `config/g6_mount.yaml:9,12`: `base_footprint→laser_frame` xyz `[-0.4, 0, 0.687]`, rpy `[0, 0.02438, 0]`, `measured: true`.
- `config/g6.yaml:11,18,24-25`: 12 Hz, `reversion: true`(전방 정렬), range 0.15–12 m.
- `config/lidar.yaml:12-21` (`lidar_gateway`): 0.0 거리 → `+inf`(무반사), 자기 차체 필터 박스 2개 (후방 `x∈[-1.40,0], |y|≤0.45`, 전방 `x∈[0,0.95], |y|≤0.30`, laser_frame 기준). 구현 `src/real_vehicle_bridge/real_vehicle_bridge/lidar.py:11-36`.
- TF는 `sensor_tf` 노드가 `vehicle_geometry.yaml`에서 발행 (`sensor_tf.py:13-15`): `base_footprint→laser_frame`, `base_footprint→tractor_imu_link`, `trailer_link→trailer_imu_link`, **`map→local_map` 항등**.

**[추론] 스캔 평면/지면:** pitch 1.397° nose-down이면 전방 빔은 0.687/tan(1.397°) ≈ 28 m에서 지면에 닿음(range_max 12 m 밖). E 조건(0.30 m)에서는 ≈ 12.3 m로 range_max와 거의 같고, 주행 중 피치 ±1°만 흔들려도 0.30/tan(2.4°) ≈ 7 m에서 지면 반사가 생길 수 있다. 또한 스캔 높이가 바뀌면 "어떤 물체가 스캔 평면에 걸리는가"가 바뀐다 (`README.md:315`: "G6는 한 높이만 스캔하므로 … 전동차 높이에서 실제 반사가 들어오는지 확인").

### 1.3 카메라 장착 추정 (`config/camera_lidar_mount_estimate.yaml:1-10`) [코드 확인]

`measured: false`, 좌측, `left_m 0.275`, `height_below_lidar_m: null`, `yaw_deg 90`. **이 YAML은 런타임 보정 파일로 직접 쓸 수 없다**: `ScanProjection`은 `json.load`로 JSON을 읽고(`camera_perception_pkg/.../parking_object_diagnostic_node.py:51-55`), estimate 모드는 `height_below_lidar_m`가 필요하며(`parking_objects.py:85-88`), estimate 모드에서는 `objects`가 항상 비어 카메라 확인이 불가능하다(§7.4).

---

## 2. Cartographer 설정

### 2.1 2구조물 시험에서 실제 사용되는 lua [코드 확인]

`launch/real_parking.launch.py:36-37`:
```
lua='reference_imu_optional.lua' if fusion else 'reference_lidar_only.lua'
cartographer_node ... remappings=[('scan','/scan'),('imu','/tractor/imu/data')]
cartographer_occupancy_grid_node arguments=['-resolution','0.05','-publish_period_sec','1.0']
```
`enable_imu_fusion` 기본 `false` (`real_parking.launch.py:49`) → **`reference_lidar_only.lua`** 사용.

| 설정 | 값 | 위치 |
|---|---|---|
| tracking/published frame | `base_footprint` / `base_footprint`, `provide_odom_frame=true`, `publish_frame_projected_to_2d=true` | `config/reference_lidar_only.lua:24-28` |
| range | min 0.02, max 12.0, `missing_data_ray_length=12.0` | `:49-51` |
| IMU | `use_imu_data=false` | `:52` |
| online correlative SM | true, `motion_filter.max_angle_radians=0.1°` | `:53-54` |
| 루프 클로저 점수 | min 0.65 / global 0.7 | `:56-57` |
| 2D 기본값 | `min_z=-0.8`, `max_z=2.0`, voxel 0.025, submap 90 scans, **resolution 0.05**, hit 0.55 / miss 0.49 | `config/trajectory_builder_2d.lua:19-23,87-98` |
| occupancy grid 발행 | 0.05 m, 1.0 s 주기 | `real_parking.launch.py:37` |

IMU 융합 변형(`reference_imu_optional.lua:24,52`)은 `tracking_frame=tractor_imu_link`, `use_imu_data=true`. 단 `g6_imu_mount.yaml`은 `measured: false`, `rpy: [null,null,null]`(`config/g6_imu_mount.yaml`)이고 트랙터 IMU 방향은 "pending"(`vehicle_geometry.yaml:54`)이라 현재 사실상 LiDAR 단독이 기준이다.

**스캔 높이 가정**: 2D 빌더는 tracking frame(`base_footprint`)에서 z∈[-0.8, 2.0]만 남긴다. 0.687 m와 0.30 m 모두 범위 안이므로 E 조건에서 lua 수정은 불필요 [추론]. LiDAR 높이는 TF(`vehicle_geometry.yaml` `lidar_mounting_offset[2]`)로만 들어간다.

참고: 별도 G6 전용 launch(`mvsim_slam_real_bringup/g6_launch.py:130-131`)는 `g6_lidar_only.lua`/`g6_vehicle.lua`/`g6_sensor_imu.lua`/`g6_imu_optional.lua`를 쓰지만 2구조물 시험 경로에서는 쓰이지 않는다.

---

## 3. Launch 구조

### 3.1 `launch/two_structure_parking_test.launch.py` [코드 확인]

- base launch(`real_parking.launch.py`)를 모듈로 import하여 인자/가드 재사용 (`:15-20,120-121`).
- 추가 인자 기본값 (`:122-144`): `test_params_file=config/two_structure_test.yaml`, `survey_only=false`, `require_camera=auto`(비survey면 true), `enable_camera_diagnostic=true`, `allow_lidar_only_motion=false`, `start_stack=true`, `start_g6_driver=false`, `image_topic=/parking_vision/image_raw`, `calibration_file=''`, `detector_backend=auto`, `detector_confidence=0.65`.
- 가드 (`:29-48,85-94`): survey+actuation 금지, legacy `enable_vision` 금지, `require_camera`인데 진단 비활성 시 오류, survey 카메라 보조는 calibration 파일 필수, 카메라 장치는 `development_mode:=false` 필요, G6 드라이버는 `lidar_driver:=external` + 다른 포트들과 구분된 명시 포트 필요.
- 백엔드 (`:44-53`): 카메라 모드면 `ride_on_onnx` → `camera_object_labels=['ride_on_car']`, `camera_min_confidence=detector_confidence`. 아니면 `heuristic`(`['cone','white body']`, 0.0).
- `start_stack=true`이면 `base.launch_nodes(context, parking_executable='two_structure_parking_test', parking_parameters=[two_structure_test.yaml, {...}])` (`:75-77`).
- 카메라 진단은 `parking_vision_diagnostic.launch.py` include (`:100-114`).

### 3.2 `launch/real_parking.launch.py::launch_nodes()` (`:11-45`)가 시작하는 노드 [코드 확인]

| 노드 | 패키지/실행파일 | 조건 |
|---|---|---|
| `sensor_tf` | real_vehicle_bridge | 항상 (`:29`) |
| `state_estimator` | real_vehicle_bridge | 항상 (`:29`) |
| `control_adapter` | real_vehicle_bridge | 항상, `enable_actuation` 전달 (`:29`) |
| `lidar_gateway` | real_vehicle_bridge | `enable_lidar` (기본 true) (`:30-31`) |
| `rplidar_source` | real_vehicle_bridge | `lidar_driver=rplidar`일 때만 (`:32`) |
| `ebimu_node` ×2 (`tractor_imu`,`trailer_imu`) | ebimu_driver | `enable_*_imu` (기본 true), `enable_device=not development_mode` (`:33-34`) |
| `cartographer_node`, `cartographer_occupancy_grid_node` | cartographer_ros | `enable_slam` (기본 true) (`:35-37`) |
| `two_structure_parking_test` | real_parking | 항상 (`parking.yaml` → `two_structure_test.yaml` → launch overrides 순) (`:38`) |
| `serial_sender_node` | serial_communication_pkg | `enable_actuation`일 때만 (`:39`) |
| (+) `parking_object_diagnostic`, `image_publisher_node` | camera_perception_pkg, ns `/parking_vision` | 카메라 진단 (`parking_vision_diagnostic.launch.py:53-70`) |
| (+) `ydlidar_ros2_driver_node` | `start_g6_driver` (→ `/lidar_raw`) | (`two_structure_parking_test.launch.py:96-99`) |

하드웨어 가드 (`real_parking.launch.py:15-27`): actuation은 `development_mode=false` + `controller.yaml`의 `motor_scale_confirmed`/`polarity_confirmed` + geometry 확정 플래그 필요, 포트 명시·중복 금지, IMU 융합은 트랙터 IMU 필요. 기본 `development_mode=true`, `enable_actuation=false`.

### 3.3 토픽 그래프 [코드 확인]

```
/lidar_raw ─lidar_gateway─► /scan ─► cartographer ─► TF map→odom→base_footprint, /scan_matched_points2
                                  └─► state_estimator, parking_object_diagnostic, two_structure_parking_test
cartographer_occupancy_grid_node ─► /map (frame map, 0.05 m, 1 Hz)
state_estimator: /map → /parking/detection_map (local_map, 임계화+무반사 free 레이어)
                 /map → /tractor/localization/local_map (위 + 현재 스캔 ray free)
                 /trailer/imu/data, /tractor/imu/data, TF → /parking/state (JSON, 20 Hz), /tractor/localization/status
                 /tractor/chassis_polygon, /trailer/chassis_polygon (latched)
camera: /parking_vision/image_raw (+/scan) → parking_object_diagnostic → /parking_vision/associations (JSON), /parking_vision/objects_overlay
two_structure_parking_test: → /parking/request_cmd_vel (Twist), /parking/status, /parking_test/observation (JSON), /parking_test/markers, /parking/planned_*_path
   services /parking_test/start_search, /parking_test/start_parking, /parking_test/stop
control_adapter: /parking/request_cmd_vel + /parking/state + /tractor/imu/data → /topic_control_signal (MotionCommand, actuation 시만), /parking/motion_preview
```
근거: `estimator.py:40-53,127-132`, `two_structure_test.py:127-137`, `tractor_parallel_parking_auto.py:78,108-121`, `adapter.py:47-49`(파일 `src/real_vehicle_bridge/real_vehicle_bridge/adapter.py`의 `ControlAdapter.__init__`).

### 3.4 시험 파라미터 (`config/parking.yaml:1-35` + `config/two_structure_test.yaml:1-47`) [코드 확인]

`parking.yaml`: `parking_side left`, `gap_min_lateral_m 0.55`, `auto_execute/execute_parking true`, `parking_stop_policy legacy`, `slot_length 3.36`, `slot_width 1.10`, `search_stop_on_unknown false`, `search_speed 0.14`, `search_steer_limit_deg 7.2`(bang-bang, deadband 1°), `search_heading_limit_deg 15`, `parking_speed_factor 1.755`, `completion_hinge_deg 6.25`, `completion_settle_max_s 8`, `planner_timeout 90`, `beam_gap_filling true`, `max_replans 3`.

`two_structure_test.yaml`: `slot_width 1.10`, `pair_min_gap_length 2.60`, `pair_max_gap_length 6.0`, `pair_max_lateral_m 6.0`, longitudinal `[-5, 35]`, `pair_max_heading_deg 10`, `pair_cluster_join_m 0.10`, `pair_min_structure_cells 3`, `pair_max_structure_extent_m 3.0`, `pair_interior_margin_m 0.10`, `pair_max_speck_cells 2`, `pair_max_unknown_fraction 0.10`, `pair_structure_protrusion_m 0.15`, `pair_min_wall_piece_m 1.0`, `pair_camera_match_distance_m 0.20`, `pair_block_behind_bay true`, `pair_rear_block_margin_m 0.0`, `pair_bay_unknown_as_free true`, `camera_evidence_lifetime_s 180`, `camera_stream_timeout_s 1.0`, `enable_pose_freshness_stop true`.
파라미터명 매핑: `slot_width`→`PairConfig.slot_width`, `gap_min_lateral_m`→`min_lateral_m`, 나머지 `pair_<field>` (`two_structure_test.py:143-150`).

---

## 4. OccupancyGrid 소비와 셀 의미

### 4.1 경로 [코드 확인]

1. `/map`(frame `map`) → `StateEstimator.on_map` (`src/real_vehicle_bridge/real_vehicle_bridge/estimator.py:127-132`)
   - detection map: `np.where(grid<0,-1,np.where(grid>=50,100,0))` + `NoReturnFreeLayer.apply` → `/parking/detection_map`, frame `local_map` (`:130-131`).
   - collision/local map: 원본 값 유지 + 무반사 레이어 + **현재 스캔 ray casting으로 끝점 0.15 m 앞까지 미관측→0** (`+inf` 빔은 `no_return_free_range`=3 m까지) → `/tractor/localization/local_map` (`:132-149`).
   - `NoReturnFreeLayer`(`free_space.py:28-70`): `+inf` 빔이 지난 셀을 **누적**(만료 없음)하고 여전히 `-1`인 셀만 0으로 바꿈. occupied는 절대 변경하지 않음.
2. `AutoParking`/`TwoStructureParkingTest`:
   - 탐지: `self.detection_msg`(`/parking/detection_map`) → `grid_from_message` → `planning_grid(..., simulation_clearance=True)` (`real_parking/nodes.py:21-24`, `two_structure_test.py:245-271`). frame이 `local_map`이 아니거나 stamp 나이 > 2.5 s면 관측 무효 (`two_structure_test.py:248-256`).
   - 계획/충돌: `self.map_msg`(`/tractor/localization/local_map`) → `AutoParking.grid()` (`tractor_parallel_parking_auto.py:334-345`). 2구조물 시험은 대상 확정 후 `open_bay_unknown`(베이 내부 -1→0, `depth_observed`일 때) + `block_behind_bay`(베이 안쪽 경계 너머 전 셀 100)로 재구성 (`two_structure_test.py:29-67,159-185`).
   - 탐색 정지 격자: `search_stop_on_unknown=false`이면 `SimulationParkingGrid(..., unknown_occupied=False)` (`tractor_parallel_parking_auto.py:347-356`). 2구조물 시험은 가상 벽 없는 원 격자 사용 (`two_structure_test.py:187-191`).
3. `vendor/tractor_slam_parking_adapter.py`는 **MVSim용**(`/tractor/slam/map`, `/tractor/laser1`, 앵커 변환)이며 실차 launch에서 실행되지 않는다. 실차에서 `local_map`은 `map`과 항등(`sensor_tf.py:13`).

### 4.2 `Grid` (`vendor/tractor_trailer_model.py:159-191`)와 `SimulationParkingGrid` (`vendor/tractor_parking_clearance.py:144-189`)

- 생성자 `Grid(data, resolution, origin=[x,y,yaw], threshold=50, unknown_occupied=True, margin=.12)`; `data[row=j(y), col=i(x)]`, `int16`.
- `occupied = data>=50`, `blocked = occupied | (data<0 if unknown_occupied)`; `clearance = EDT(~blocked)*res` (`:164-166`).
- `world_to_cell(xy)` → `(i, j)` floor, `cell_to_world(ij)` → 셀 중심 (`:169-174`). 격자 밖 `distances`=0 → 충돌로 취급 (`:176-180`).
- `planning_grid(data,res,origin,bridge_gaps=False,simulation_clearance=False)` (`vendor/tractor_parking_perception.py:32-44`): `bridge_gaps`는 0.20 m 반경 closing으로 free 사이 좁은 -1을 49로 메움(=`beam_gap_filling`의 "filled" 후보 격자). 항상 `unknown_occupied=True`.
- `SimulationParkingGrid`: `margin = 0.18-0.06`, `validate_path`는 ① |φ|>35° 거부 ② footprint 샘플 EDT clearance ≤ 0.18 m 거부 ③ 각 차체 볼록다각형 vs blocked 셀 정사각형 SAT 겹침 거부 (`:152-183`). 격자 밖 = 충돌.

| 셀 값 | 탐지(`observe_two_structure_gap`) | 계획/충돌(`Grid`, `SimulationParkingGrid`) | 탐색 정지(`search_grid`) |
|---|---|---|---|
| `-1` | 구조물 아님. 베이 내부 비율 ≤ 0.10이면 허용 | 장애물 (단, 확정 베이 내부는 `open_bay_unknown`으로 free) | free |
| `0..49` | free | free | free |
| `>=50` | 구조물/벽 후보, 베이 내부는 8-연결 덩어리 ≤ 2셀만 허용 | 장애물 | 장애물 |

---

## 5. 위치·꺾임각 추정

[코드 확인] `src/real_vehicle_bridge/real_vehicle_bridge/estimator.py`
- 트랙터: `lookup_transform('map','base_footprint')` → `tractor_axle()`로 후륜축 위치로 변환 (`:160-162`). TF 패킷도 버퍼링 (`:54-72`).
- 트레일러 yaw: **트레일러 IMU z 각속도만 적분** (`GyroYaw`, `yaw_estimator.py`). `trailer_imu()`가 `trailer_imu_offset` 회전 후 z성분을 `gyro.push(stamp, wz, -1.)`로 넣음 (`estimator.py:83-89`). 세 번째 인자 `-1.`이 하드코딩되어 IMU orientation 출력은 무시됨.
- 앵커: 첫 페어링 시 `trailer_yaw = tractor_yaw + initial_articulation_rad(0)` (`:175`), 이후 `anchor + ∫(ω - bias)`; `bias = trailer_gyro_bias_rad_s = 0.0` 고정(`:31`) → 바이어스 추정 단계 생략, **드리프트 보정 없음** [추론: 장시간에서 φ 오차 누적].
- 트랙터 IMU는 상태 계산에 쓰이지 않고 **신선도(liveness)만** 확인 (`:90-91,156`).
- 페어링: gyro가 커버하는 30 ms 이내 SLAM 자세 선택 (`:172-174`); IMU 샘플 간격 > 30 ms면 fault (`yaw_estimator.py:12`).
- 출력 `/parking/state` JSON `{valid, state[4], stamp_ns, reason, articulation_rad}` 20 Hz (`estimator.py:182-187`). 소비측 `vendor/tractor_trailer_state_estimator.py:8-24`(나이 ≤ 0.3 s, wall ≤ 0.25 s).
- "듀얼 IMU 상대 yaw"는 진단 도구(`tools/RELATIVE_YAW.md`, `tools/run_relative_yaw.sh` → `tractor_trailer_rviz_2d relative_yaw.launch.py`)에만 존재하고 주차 상태 경로에는 없다.

`evaluate()` 안전 검사 (`estimator.py:150-179`): 정렬/바이어스 확인, gyro fault, IMU(트레일러·트랙터) ≤ 0.15 s, 스캔 ≤ 0.4 s, `/scan_matched_points2` ≤ 0.4 s, 맵 ≤ 2.5 s & occupied 존재, SLAM 자세 ≤ 0.3 s, **자세 점프 > 0.15 m 또는 > 5°**, 시계 역행, **|φ| ≥ 35° → invalid**.

---

## 6. 계획·제어

### 6.1 기구학 (`vendor/tractor_trailer_model.py`) [코드 확인]
- 상태 `[x_r, y_r, θ0, θ1]` (트랙터 후륜축, 두 yaw). `derivative(state, v, δ, geometry)` (`:63-75`): `θ0' = v tanδ / L`, `θ1' = (v sin(θ0-θ1) - a θ0' cos(θ0-θ1)) / L1` (a=hitch_offset 0.34, L1=0.86).
- `step(state, v, delta, dt, geometry)` RK4 (`:78-86`), `propagate(state, distance, delta, geometry, ds=0.075)` (`:89-96`; 런타임엔 네이티브 C++ 동일 구현으로 교체될 수 있으나 기본 `install_b`는 clearance만 교체, `variants.py:6-12`).
- `Footprints(tractor_poly, trailer_poly, geometry)` (`:123-156`): 0.08 m 내부 격자 + 0.07 m 변 샘플, `world(state)`, `goal(center, heading)`(두 차체 envelope 중심을 베이 중심에 맞춤).

### 6.2 Hybrid A* (`vendor/tractor_trailer_hybrid_astar.py`) [코드 확인]
```python
HybridAStar(geometry, footprints, grid, xy_resolution=.25, yaw_resolution=math.radians(7.5), timeout=45.,
            articulation_limit_deg=30., connector_penalty_start_deg=27., connector_penalty_weight=20., primitive_length=.6)   # :93-105
.plan(start, goal, gears=(1,-1)) -> Path(states[N,4], gears[N], steering[N], elapsed, expanded)                          # :192-237
.parking_plan(start, goal, road_y=None, staging_distances=(8.,10.,12.)) -> Path                                          # :247-273
```
- 조향 프리미티브 {-25,-15,0,15,25}° (`:99`), 길이 0.6 m(출발 탐색은 0.20 m, 0.10 m/3°) (`:263-266`).
- `parking_plan`: 목표에서 **전진 이탈(departure)** 경로를 계획(staging = goal + d·along + road_y·normal) → 뒤집어서 후진 진입으로 사용, 시작→staging 접근(approach) 경로와 결합 (`:254-273`).
- 충돌 검사 `path_free(states)` (`:107-118`): |φ| > 30° 거부 → `grid.validate_path`(35°, clearance ≤ 0.18 m, SAT) → 모든 clearance > 0.18 m.
- `install_b()` (`real_parking/bootstrap.py:11-23`)가 런타임에서 적용: `variants.install(mod,'clearance+shot+resume20')`(네이티브 clearance `optimizer/native.py`, shot connector, resumable generator), `steering_priority.install(mod)`(라벨 기반 steering-smoothness 우선 탐색, `optimizer/steering_priority.py:44-90`), `candidate_scheduler_online.install(AutoParking)`(후보 목표들을 `priority_schedule.schedule`로 **프로세스 병렬(폭 3)** 탐색 후 RAW 격자 재검증·순위, `support/candidate_scheduler_online.py:7-55`, `optimizer/priority_schedule.py:24`).

### 6.3 목표 선택 (2구조물, legacy) [코드 확인]
- 후보 오프셋 `((.4,0),(.4,.1),(0,0),(.2,0),(.4,-.1),(.6,0))` (`two_structure_test.py:80`, `tractor_parallel_parking_auto.py:58`).
- `goal_candidates`: `footprints.goal(center - shift·along + lateral·normal, heading)`; `target.contains(...)` + `grid.check` (`tractor_parallel_parking_auto.py:386-393`).
- `staging_distances`(legacy): `ahead=max(현재/정지 기준 along 거리, 개구부 통과 거리)`, 후보 `{ahead, +0.5, +1.0, -0.5, 7.0}` 중 개구부를 지나고 `grid.check` 통과한 것 (`two_structure_test.py:381-397`).
- 탐지 시 `min_gap_length = max(2.60, rig_length 2.19+0.36)`, `minimum_goal_width = 0.55+0.36` (`two_structure_test.py:259-262`).

### 6.4 추종 제어기 (`vendor/tractor_parking_controller.py`) [코드 확인]
`Controller(path, geometry, speed_factor=1.0∈[1,2], completion_hinge_deg=6.25)`; `command(state, dt=.1) -> (v, delta, done)` (`:12-116`).
- 기어 구간 분할, 속도 `0.05·speed_factor·gear`(1.755 → 0.088 m/s), 남은 거리 < 0.65 m에서 감속 (`:63-65`).
- 후진: 이산 Riccati LQR (cross-track, θ0, θ1) (`:73-87`); 전진: 25단계 유한 시간 LQR (`:88-102`).
- 후진 |φ|>27°면 φ 보정 항 (`:108-112`); 조향 ±25° 클립, rate 0.9 rad/s (`:114-115`).
- 구간 끝: 최종 0.12 m, 중간 0.03/0.05 m, 기어 전환 시 1 s 정지(`time.monotonic`) (`:53-62`).

### 6.5 명령 변환 (`real_vehicle_bridge/adapter.py`, `Conversion`) [코드 확인]
`δ = atan(L·ω/v)`, ±25° 및 0.9 rad/s 제한, **Arduino 조향 7단계 양자화(3.57°/단계)**, **모터 PWM은 속도와 무관하게 ±50 고정** → 실제 속도는 제어기 `v`가 아니라 기계적 속도 [추론: 시뮬레이션과 실차의 주요 괴리].

---

## 7. 카메라–LiDAR 보정과 융합

### 7.1 보정 파일 형식 (JSON) [코드 확인]
`ScanProjection(data)` (`src/camera_perception_pkg/camera_perception_pkg/parking_objects.py:71-104`), 문서 `README.md:315-330`.
```json
{"image_size":[w,h], "camera_frame":"parking_left_camera_optical_frame", "scan_frame":"laser_frame",
 "camera_matrix":[[fx,0,cx],[0,fy,cy],[0,0,1]], "distortion_coefficients":[k1,k2,p1,p2,k3],
 "lidar_to_camera_rotation":[[...3x3...]], "lidar_to_camera_translation_m":[tx,ty,tz]}
```
`p_camera = R·p_scan + t`(광학 프레임 +X 오른쪽, +Y 아래, +Z 앞). 대안: 두 외부 필드 대신 `"left_mount_estimate":{"height_below_lidar_m":...}` → `left_mount_transform`(`:55-68`)으로 R,t 계산, 이 경우 `measured=False`.
로드: `parking_object_diagnostic` 파라미터 `calibration_file` → `json.load` (`parking_object_diagnostic_node.py:51-55`). 저장소에 실측 보정 JSON은 없다(검색 결과 없음).

### 7.2 YOLO11n 전동차 검출기 [실행 검증 + 코드 확인]
- 파일: `artifacts/ride_on_detector/ride_on_yolo11n.onnx` (`ride_on_yolo11n.pt`에서 변환, `ride_on_yolo11n.export.json`): 입력 `images [1,3,416,416] float32`, 출력 `output0 [1,5,3549]`(cx,cy,w,h,score; NMS 미포함), opset 12, 메타 `names={0:'ride_on_car'}`, `imgsz=[416,416]` — **[실행 검증]** onnxruntime 1.20.1로 로드 확인.
- `RideOnOnnxDetector(model_path, confidence=.65, nms_iou=.7)` (`camera_perception_pkg/ride_on_detector.py:26-63`): CPU EP, intra 2 threads, 정적 정사각 입력/단일 클래스/[1,5,N] 검사.
- `detect(bgr_image) -> list[Candidate(label='ride_on_car', contour=4x2 int32 사각형, confidence)]` (`:65-90`): letterbox(114 패딩, RGB, /255), score ≥ conf, `cv2.dnn.NMSBoxes`, 원본 좌표 복원.
- 런타임: `.venv-vision-ros/bin/python`으로 `parking_object_diagnostic` 실행 (`mvsim_slam_real_bringup/vision_defaults.py:5-11`, `parking_vision_diagnostic.launch.py:29-58`).
- **[실행 검증]** 640×480 랜덤 영상 1프레임 평균 ≈ 22 ms (CPU, 20회).
- 오프라인 평가(`artifacts/ride_on_detector/real_evaluation.json`, conf 0.25 기준): fine-tuned 10/11 적중, 잘못된 박스 2. 런타임 임계 0.65에서는 적중 프레임의 top score가 모두 ≥ 0.77이라 같은 10/11이 유지되고, 0.31짜리 오검출(프레임 19)은 걸러지며 0.79짜리 가림 프레임(18) 오검출은 남는다 [추론: JSON 값으로 계산, 재실행 안 함].
- `ride_on_yolo11n_wheels.onnx`는 문서(`tools/TWO_STRUCTURE_TEST.md:145-155`)에 언급되나 저장소에는 `.pt`만 있음.

### 7.3 연관 (`associate_candidates`, `parking_objects.py:136-161`) [코드 확인]
- `ScanProjection.projected_returns(scan, return_indices=True)` (`:106-129`): 유효 거리 빔을 **스캔 평면 z=0** 점으로 만들어 R,t 적용, 카메라 앞(z>0)만, `cv2.projectPoints`, 영상 안 픽셀만 → `(pixels[N,2], scan_xy[N,2], beam_indices[N])`.
- 각 후보 윤곽 안의 점 → 연속 빔(인덱스 차 1)·인접 거리 ≤ 0.20 m로 분할, 3점 이상 클러스터 중 **가장 가까운(중앙 거리 최소) 클러스터** → `{'label','scan_xy':[[x,y],...],'confidence'}`.
- 진단 노드는 영상 stamp와 가장 가까운 스캔(차 ≤ 0.10 s, `parking_object_diagnostic_node.py:68,102-113`)을 쓰고 `/parking_vision/associations`에 JSON 발행 (`:170-184`):
  `{calibrated, valid, projection_source, preview_match_count, detector_backend, image_stamp_ns, scan_stamp_ns, scan_frame, image_candidates[{label,confidence,box_xywh}], objects, reason}` — **`objects`는 measured 보정일 때만 채움** (`:182`). 영상 나이 > 0.5 s면 처리 거부 (`:190-192`).

### 7.4 카메라 증거가 LiDAR 갭 탐지를 게이트하는 방식 [코드 확인]
1. `CameraAssociationEvidence.on_associations` (`real_parking/real_parking/camera_association.py:50-116`): `calibrated && valid` 아니면 `camera_valid=False`; 두 stamp가 `camera_stream_timeout_s`(1.0 s) 이내·서로 100 ms 이내; `camera_object_labels`/`camera_min_confidence` 필터; 각 `scan_xy`(3–10000점)를 스캔 stamp 시점 TF로 **`odom` 프레임**에 저장; 중심 0.15 m 이내 이전 증거는 대체; 수명 180 s, 최대 64개.
2. `evidence_in_map('local_map')` (`:118-125`): 최신 TF로 `odom→local_map` 변환한 Nx2 배열 리스트.
3. `observe_two_structure_gap(..., camera_evidence=evidence, require_camera=...)` → `camera_confirms_pair(components, evidence, 0.20)` (`two_structure_gap.py:82-101`): 증거 집합마다 점의 ≥ 80%가 정확히 한 구조물 occupied 셀에서 0.20 m 이내이고 **다른 구조물엔 한 점도 닿지 않아야** 그 구조물 확인. 두 구조물이 모두 확인돼야 `camera=True`.
4. `eligible = 내부 clear && (camera || not require_camera)` (`:332`); 아니면 `target=None`, `lidar_target`만 채움.
5. 노드 추가 게이트: `require_camera`이고 `camera_ready()`(스트림 신선) 아니면 `target=None` (`two_structure_test.py:272-274`); 자동 동작 중 카메라 스트림 끊기면 즉시 `EMERGENCY_STOP` (`:580-584`); `start_search`/`start_parking`도 `camera_ready()` 필요 (`:520-562`).
6. `allow_lidar_only_motion:=true` + `require_camera:=false`일 때만 LiDAR 단독 자동 동작 허용 (`two_structure_test.py:236-238,525-527`). → **A 조건 실행 경로.**

---

## 8. `observe_two_structure_gap` API [실행 검증 + 코드 확인]

```python
from real_parking.two_structure_gap import PairConfig, observe_two_structure_gap
obs = observe_two_structure_gap(grid, road_pose, config=PairConfig(), *,
                                camera_evidence=(), require_camera=True,
                                minimum_goal_width=0., minimum_plan_length=None)   # two_structure_gap.py:197-199
```
- `grid`: `Grid`/`SimulationParkingGrid` (`planning_grid(...)` 결과). `grid.data>=50`만 구조물 후보로 쓴다.
- `road_pose`: `[x, y, yaw]` (보통 정지 시 초기 자세 `est.initial_pose`). **좌측 전용**: 도로 기준 `y ∈ (min_lateral_m, max_lateral_m)` (`:219-221`). 우측은 지원하지 않으며 노드도 `parking_side!='left'`면 예외 (`two_structure_test.py:111-112`).
- `camera_evidence`: grid 프레임의 Nx2 float 배열들의 시퀀스(각 ≥ 3점, 유한). 구조물 하나당 별도 배열이어야 하며, 두 구조물에 걸친 배열은 무효.
- `minimum_plan_length`: 지정 시 hand-push survey 모드(다른 끝점 필터/스펙 허용) (`:210-213,260-273`).
- `PairConfig` 필드 (`:21-46`): `slot_width=1.10, min_gap_length=2.60, max_gap_length=6.0, min_lateral_m=.55, max_lateral_m=6.0, min_longitudinal_m=-5.0, max_longitudinal_m=35.0, max_heading_deg=10.0, cluster_join_m=.10, max_structure_extent_m=3.0, min_structure_cells=3, interior_margin_m=.10, camera_match_distance_m=.20, max_speck_cells=2, max_unknown_fraction=.10, structure_protrusion_m=.15, min_wall_piece_m=1.0` (`__post_init__` 검증 `:48-60`).
- 반환 `PairObservation(GapObservation)` (`:68-79`, 기반 `vendor/tractor_local_parking_gap_detector.py:15-22`):
  `first_obstacle, gap_seen, second_obstacle, target: PairTarget|None, obstacle_intervals, reason, lidar_target, components(2개 Nx2), free_fraction, camera_confirmed, rear_wall, rear_depth_m, walls, structures, narrow, rejected_pairs`.
- `PairTarget(Target)` (`:63-65`, `vendor/tractor_parking_perception.py:13-29`): `center[2], heading, length(종방향 갭), width(=max(slot_width, minimum_goal_width)), confidence(str), depth_observed`; `polygon()`, `contains(polygons, tol)`.
- 알고리즘 요약: occupied 셀 → 도로 ROI → `cluster_join_m/2` 팽창 연결요소 → 3 m 초과 성분은 벽(`split_wall`로 돌출 구조물 분리) → 종방향 정렬 → 쌍마다 헤딩 ≤ 10°, 길이 ∈ [min,max], 진입선=두 구조물 도로측 y 평균, 안쪽 경계=벽(있으면) 또는 `slot_width`, 내부 검사(`observed_interior`) → 선택: depth_observed 우선, 도로 원점과 가까운 순 (`:197-387`).
- **[실행 검증]** 0.05 m 격자, 1.0×0.55 m 구조물 2개(간격 3.6 m)에서: 카메라 증거 없음 → `target=None`, `reason='waiting for calibrated camera confirmation of both LiDAR structures'`; `camera_evidence=[comp0, comp1]` → `PairTarget(center=[4.8,1.54], heading=0, length=3.579, width=1.10, depth_observed=True)`, `camera_confirmed=True`, `free_fraction=1.0`, `obstacle_intervals=((1.99,3.01),(6.59,7.61))`. 1회 호출 ≈ 1.8 ms.

---

## 9. 안전 검사 목록 (정확한 조건)

[코드 확인] — 상태머신 `AutoParking.tick_checked` (`vendor/tractor_parallel_parking_auto.py:514-848`) + 2구조물 오버라이드.

### 9.1 상태 추정/스트림
1. `state_estimator.evaluate` 실패 시 invalid (§5 목록, `estimator.py:150-179`).
2. 소비측 상태 나이 > 0.3 s 또는 수신 > 0.25 s → `pose()` None (`vendor/tractor_trailer_state_estimator.py:18-21`).
3. 상태 상실: 주행 단계에서 0 명령, **1 s 지속 시 EMERGENCY_STOP** (`tractor_parallel_parking_auto.py:527-537`, `STATE_LOSS_HOLD_S`).
4. 스트림 신선도: map ≤ 1.5 s, scan ≤ 1.0 s, localization status ≤ 1.5 s (탐색 `:553-554`, READY `:705-707`, EXECUTE `:763-765`), 2구조물 `streams_ready` 동일 + footprint/pose 존재 (`two_structure_test.py:457-462`).
5. 자세 신선도 정지(`enable_pose_freshness_stop=true`): EXECUTE에서 pose 나이 > 0.8 s → E-stop (`:37,146-148,760-762`); READY에서 ≥ 0.6 s면 대기 (`:702-704`).
6. 카메라: 자동 동작 중 `camera_ready()` 실패 → E-stop (`two_structure_test.py:580-584`).

### 9.2 꺾임각
7. |φ| ≥ `emergency_angle_deg` 35° → E-stop (`:542-544`); 추정기 35°에서 invalid (`estimator.py:178`); `control_adapter`도 35°면 estop (`adapter.py` `ControlAdapter.state`).
8. 계획 경로 |φ| ≤ 30° (`hybrid_astar.py:23,110`; READY 전 재검사 `tractor_parallel_parking_auto.py:658-659`).
9. `ArticulationSafety.project` (후진만): 지연 보상 예측 후 1.5 s 구간 β 구간동역학으로 peak ≤ 29° 되도록 조향 이분 탐색, 불가하면 `stop` (`vendor/tractor_parking_articulation_safety.py:13-80`; bound 29°, 불확실성 0.8°/s).
10. `guard.stop` → 전진 직진 회복(최대 3회, 1.5 m, φ<15° 목표) 또는 replan (`:786-788,872-892`).
11. 예측 15×0.1 s 중 |φ|>35° → 기록 후 replan (`:823-829`).

### 9.3 맵/충돌
12. 탐색 중: 도로 corridor 이탈 |lateral|>1.0 m 또는 |heading|>15° → E-stop (`:555-561`); 탐색 > 22 m 또는 220 s → FAILED (`:563-564`); 현재 footprint가 탐색 격자와 겹침 → E-stop (`:565-566`).
13. 탐색 정지(legacy): 3장의 안정 관측(중심 0.15 m, 헤딩 2°, 길이 0.20, 폭 0.15 이내) + 트레일러 후단이 둘째 구조물 + 0.18 m를 지남, 또는 `safe_stop_sweep`(1.5 s, 조향 {현재,0,±8°} 스윕, 30° 미만, 경로 free) 불안전 시 조기 정지 (`two_structure_test.py:337-366`, `vendor/observed_stop.py:18-32`).
14. 정지 안정화: 1.1 s 창 중 0.8 s 이상, 위치 < 0.025 m, 각 < 2°, 속도 < 0.06 m/s; 10 s 내 실패 → FAILED (`two_structure_test.py:421-472`).
15. 재탐지: 정지 후 새 맵 3장 안정 필요, 30 s 초과 FAILED (`:627-648`).
16. 계획 수용: 계획 격자 `path_free`, φ ≤ 30°, **최신 RAW 격자 `path_metrics.valid`** (clearance > 0.18 m + SAT) (`:649-698`, 후보 선검사 `:464-466`).
17. READY→EXECUTE: 현재 footprint vs 최신 RAW 겹침 → E-stop; 최종 상태 footprint가 대상 사각형 밖 → FAILED; 전체 경로 RAW 재검증 실패 → 후보 거부 후 다음 후보 (`:699-757`).
18. EXECUTE: 현재 footprint와 RAW occupied/unknown 겹침 → **즉시** E-stop (`:766-771`); 0.2 s마다 현재·남은 경로·예측 footprint 겹침 관측 → 다른 맵 3장 + 0.5 s 지속 시 확정 → replan (`:821-846`, `tractor_parking_map_safety.py:50-108`, `LIVE_BLOCK_CONFIRM_COUNT=3`, `_SEC=0.5`, region 0.20 m).
19. 추종 이탈: 편차 > 0.7 m 또는 헤딩 오차 > 25°가 1.2 s 지속 → replan (`:789-795`).
20. replan 예산 `max_replans=3` 초과 → FAILED (`:894-897`).
21. 완료(PARKED): 위치 오차 < 0.20 m, 두 헤딩 < 5°, φ < 6.25°, 속도 < 0.06, 충돌 0, 두 차체가 대상 안; 2 s 대기 후 최대 8 s 확인, 실패 시 직진 미세보정(≤ 2회, 측방 ≤ 0.08, 종방향 ≤ 0.60 m) 또는 replan (`:796-817,850-870`).
22. 명령 단: `control_adapter`는 상태 유효·0.25 s, 트랙터 IMU 0.2 s, 명령 0.25 s, estop/terminal 검사, actuation 플래그 3개 모두 true일 때만 `/topic_control_signal` 발행 (`adapter.py` `ControlAdapter.tick`).
23. 2구조물 시험: `test_motion_enabled=False`면 `send()`가 항상 0 (`two_structure_test.py:240-243`), 자동 동작 중 인지 파라미터 변경 금지 (`:193-223`), `/parking_test/stop` → E-stop (`:449-455`).

---

## 10. 헤드리스 시뮬레이션

### 10.1 기존 자산 평가 [코드 확인]
- `tools/parking_benchmark.py`, `tools/parking_replay.py` (저장소 루트): `src/trailer_parking_pkg/trailer_parking_pkg/core.py`를 사용하는 **이전 세대(Prius 규모) 파이프라인**. `Geometry(wheelbase=2.86, hitch_offset=0.95, trailer_axle=3.85, …)` (`core.py:18-28`) — 현재 실차 기하/플래너/제어기와 다르므로 **재사용 부적합**.
- `src/simulation_pkg`: Gazebo launch/world — Gazebo 미설치로 사용 불가.
- `mvsim_slam_real/tests/test_two_structure_rear_block.py::plan_with_wall` (`:99-127`): 합성 격자 → `observe_two_structure_gap` → `block_behind_bay` → 목표 후보 → `HybridAStar.parking_plan`. **추종/폐루프는 없음**.
- `mvsim_slam_real/tests/test_algorithms.py:41-57`: 직선 계획/LQR 단위 시험.
- 즉, 폐루프는 벤더 모듈을 조립해야 한다. 아래 스크립트가 그 최소 구성이다.

### 10.2 실행 환경 [실행 검증]
- `<repo>/.venv-parking-linux/bin/python`은 **scipy가 없고 numpy 2.2.6** (requirements는 `numpy<2`, `scipy>=1.10`) → 이 스택을 import할 수 없음.
- 시스템 `python3` (3.10.12, numpy 1.21.5, scipy 1.8.0, ROS Humble rclpy)로 실행.
- `native.py`는 소스 트리에 `libnative.so`가 없어 `get_package_prefix('real_parking')`로 찾는데, 현재 셸에는 다른 워크스페이스만 source되어 있어 실패 → `AMENT_PREFIX_PATH`에 `mvsim_slam_real/install/real_parking` 추가 필요 (설치본은 소스 symlink + 빌드된 `libnative.so`).

```bash
M=<repo>/mvsim_slam_real   # repository path
export AMENT_PREFIX_PATH=$M/install/real_parking:$AMENT_PREFIX_PATH
export PYTHONPATH=$M/src/real_parking:$M/src/real_vehicle_bridge:$PYTHONPATH
python3 headless_closed_loop.py --gap 3.6
```
기존 시험: `pytest tests/test_two_structure_gap.py tests/test_algorithms.py` → 27 passed (1.3 s); `tests/test_two_structure_control.py tests/test_two_structure_rear_block.py -m "not planning"` → 37 passed (ROS 노드 생성하지만 하드웨어 미접속).

### 10.3 최소 폐루프 (실행한 코드의 핵심) [실행 검증]
```python
from real_parking.bootstrap import install_b; mod = install_b()
from real_parking.two_structure_gap import PairConfig, observe_two_structure_gap
from real_parking.two_structure_test import block_behind_bay, open_bay_unknown
from real_vehicle_bridge.geometry import VehicleGeometry
from tractor_trailer_model import Footprints, step, wrap
from tractor_parking_perception import planning_grid
from tractor_parking_clearance import path_metrics
from tractor_parking_controller import Controller; import tractor_parking_controller as ctl_mod
from tractor_parking_articulation_safety import ArticulationSafety

veh = VehicleGeometry(W/'src/mvsim_slam_real_bringup/config/vehicle_geometry.yaml')
geo = veh.model(); fp = Footprints(*veh.polygons(), geo)
# data: int16 [H,W] (-1/0/100), origin=[x,y,yaw], road=[0,0,0]
cfg = PairConfig(slot_width=1.10, min_gap_length=max(2.6, fp.size[0]+.36))
obs = observe_two_structure_gap(planning_grid(data,.05,origin,simulation_clearance=True), road, cfg,
                                camera_evidence=evidence, require_camera=True, minimum_goal_width=fp.size[1]+.36)
target = obs.target
pdata = block_behind_bay(open_bay_unknown(data,.05,origin,target) if target.depth_observed else data,
                         .05, origin, target, 0.0)
grid = planning_grid(pdata,.05,origin,simulation_clearance=True)      # 계획용 (가상 벽)
raw  = planning_grid(data,.05,origin,simulation_clearance=True)       # 충돌 판정용
along=[cos h, sin h]; normal=[-sin h, cos h]
for shift,lateral in ((.4,0),(.4,.1),(0,0),(.2,0),(.4,-.1),(.6,0)):
    goal = fp.goal(target.center-shift*along+lateral*normal, target.heading)
    if not (target.contains(fp.world(goal)) and grid.check(goal, fp)): continue
    road_y = (start[:2]-goal[:2])@normal
    dists = <TwoStructureParkingTest.staging_distances legacy 규칙>
    path = mod.HybridAStar(geo, fp, grid, timeout=90.).parking_plan(start, goal, road_y=road_y, staging_distances=dists); break
ctl_mod.time = SimClock            # 제어기의 1 s 기어전환 대기를 시뮬레이션 시간으로
ctrl = Controller(path, geo, speed_factor=1.755, completion_hinge_deg=6.25); guard = ArticulationSafety(geo)
for k in range(6000):
    t=k*.1; v,d,done = ctrl.command(s,.1); v,d,info = guard.project(s,v,d,t,t); ctrl.last_delta=d; guard.record(t,v,d)
    if done or info['stop']: break
    s = step(s, v, d, .1, geo)
    if not raw.collision_free(s, fp) or abs(wrap(s[3]-s[2]))>=math.radians(35): collided=True; break
parked = |err_xy|<.20 and max|err_yaw|<5° and |φ|<6.25° and target.contains(fp.world(s)) and not collided
```
전체 스크립트는 분석 세션 scratchpad에 있었다(이 디렉터리 밖, 보존되지 않을 수 있음). 장면은 `test_two_structure_rear_block.py::scene`과 동일(0.99×0.55 m 구조물, y=1.0–1.55, 시작 = 둘째 구조물 뒤 1 m).

결과 (같은 머신, CPU):

| 장면 | 탐지 | 계획 시간 | 확장 | 경로 길이 | 기어 전환 | RAW 최소 clearance | 시뮬 시간 | 결과 |
|---|---|---|---|---|---|---|---|---|
| 갭 3.6 m, 카메라 증거 | 1.8 ms | **8.85 s** (단독) | 1202 | 5.27 m | 4 | 0.292 m | 63.9 s | PARKED, 위치 0.091 m, φ 4.9° |
| 갭 3.6 m, 조향 7단 양자화 | – | 10.3 s (다른 실행과 CPU 공유) | 1202 | 5.27 m | 4 | 0.292 m | 64.2 s | PARKED, 0.095 m |
| 갭 3.3 m | – | 73.6 s (CPU 공유) | 10382 | 6.32 m | 6 | 0.200 m | 80.5 s | PARKED, 0.093 m |
| 갭 4.2 m, LiDAR 단독(`require_camera=False`) | – | 0.65 s | 63 | 4.78 m | 0 | 0.381 m | 53.6 s | PARKED, 0.101 m |

이 루프가 실제 런타임과 다른 점 [코드 확인/추론]: ① 런타임은 `candidate_scheduler_online` + `priority_schedule`로 후보를 **프로세스 병렬 탐색 후 순위**(여기선 첫 성공 후보 순차), `beam_gap_filling` 후보 격자도 추가; ② 상태는 참값(노이즈·지연·SLAM 점프·자이로 드리프트 없음); ③ 실차 속도는 PWM ±50 고정(제어기 v와 무관); ④ live-block/추종이탈/재계획/미세보정/회복 로직은 생략; ⑤ 맵은 정적(주행 중 갱신 없음). 비교 실험에서는 ①을 맞추려면 `submit_plan_candidates`의 `work()`를 그대로 호출하거나 `priority_schedule.schedule(mod, start, queue, grids, geo, fp, normal, road, timeout)`을 직접 호출하는 편이 런타임과 일치한다 (`test_algorithms.py:59-70` 사용 예; `RESEARCH_BUDGET_FILE` 환경변수 필요, `optimizer/resumable.py:34-37`).

---

## 11. 비교 실험(A–E)에 대한 재사용 지점

| 조건 | 재사용 방식 | 주의 |
|---|---|---|
| A (LiDAR 단독) | `observe_two_structure_gap(..., require_camera=False)`; 런타임은 `require_camera:=false allow_lidar_only_motion:=true` | 카메라 확인 여부는 계속 계산되어 `camera_confirmed`로 보고됨 |
| B (LiDAR + YOLO11n) | 기존 그대로. 오프라인: 이미지+스캔 → `RideOnOnnxDetector.detect` → `ScanProjection.projected_returns(scan, True)` → `associate_candidates(cands, px, xy, beam_indices=idx)` → `scan_xy`를 맵 프레임으로 변환 → `camera_evidence` | **실측 보정 JSON 필수** (없으면 카메라 확인 불가). 기록 bag에 `/map,/scan,/parking_vision/image_raw,/tf`는 있으나 IMU·associations는 없음 (`log/hand_push_20261201_184243/bag_info.txt`) |
| C/D (B + PointDiT / MoGe-2) | 가장 덜 침습적인 결합점은 ① `camera_evidence` 생성 단계(3D 점을 스캔 평면 근처 높이로 잘라 2D `scan_xy`처럼 공급) 또는 ② `/parking_vision/associations`의 `objects` 형식(`{'label','scan_xy','confidence'}`, laser_frame) | 현 구조에서 카메라는 **LiDAR 구조물 확인용 게이트**일 뿐이며 새 장애물/깊이를 맵에 넣지 않는다. 단안 3D로 기하(베이 길이·깊이·장애물)를 보완하려면 탐지 격자에 셀을 주입하는 **새 경로**가 필요 → 새 코드로 명시 구분 필요 |
| E (LiDAR 0.30 m) | `vehicle_geometry.yaml` `lidar_mounting_offset[2]`와 `g6_mount.yaml` z만 변경; Cartographer z 필터 범위 안 | 지면 반사(§1.2), 보이는 물체 높이 변화, 카메라–LiDAR 외부 보정 재측정 필요, 자기 차체 필터는 2D 박스라 높이 무관 |

공통 고정 요소(변경 금지 대상)와 진입점: `install_b()`, `HybridAStar.parking_plan`, `Controller`, `ArticulationSafety`, `SimulationParkingGrid`/`path_metrics`, `block_behind_bay`/`open_bay_unknown`, Cartographer lua, `state_estimator`.

---

## 12. 발견한 불일치·잠재 버그

1. **parking venv 불완전**: `.venv-parking-linux`에 scipy 없음, numpy 2.2.6 (`requirements-parking.txt`는 `numpy<2`, `scipy`) [실행 검증].
2. **네이티브 라이브러리 탐색**: 소스 트리 import 시 `optimizer/native.py`가 `get_package_prefix('real_parking')`에 의존 → 현 셸에서는 `PackageNotFoundError` (pytest 수집 실패 재현) [실행 검증].
3. **카메라 장착 YAML ≠ 보정 JSON**: `camera_lidar_mount_estimate.yaml`은 YAML·`height_below_lidar_m: null`; 런타임은 JSON만 읽고 estimate 모드는 `objects=[]`라 확인 불가. 저장소에 실측 보정 JSON 없음 [코드 확인].
4. **트레일러 IMU orientation 무시 및 바이어스 0 고정**: `gyro.push(..., -1.)` 하드코딩(`estimator.py:88`), `trailer_gyro_bias_rad_s: 0.0`, `trailer_bias_confirmed: true` → 바이어스 추정 생략, 장시간 드리프트 무보정 [코드 확인; 영향은 추론].
5. **트랙터 IMU는 상태에 기여하지 않음**: liveness만 필수(`require_tractor_imu`) — "IMU 유지" 조건은 사실상 트레일러 자이로 + IMU 존재 검사 [코드 확인].
6. **`NoReturnFreeLayer` 누적 무기한**: 무반사(+inf) 빔이 지난 미관측 셀을 영구히 free로 기억(만료 없음). 일시적 무반사(검은/흡수 표면) 영역이 계획에 free로 들어갈 수 있음 [코드 확인; 위험은 추론]. 0.30 m 장착(E)에서는 무반사·지면 반사 패턴이 달라질 수 있음.
7. **검출기 임계 차이**: README 평가는 conf 0.25, 런타임 기본 0.65 [코드 확인]. `ride_on_yolo11n_wheels.onnx`는 문서에 있으나 미존재.
8. **스캔 평면 z=0 가정**: `projected_returns`는 스캔 점을 laser_frame z=0으로 투영(LiDAR pitch 1.4°는 외부 보정 R에 흡수돼야 함) [코드 확인].
9. **레거시 `tools/parking_benchmark.py`**: 이름과 달리 현재 실차 스택을 측정하지 않음(별도 Prius 규모 `trailer_parking_pkg`) [코드 확인].
10. `reference_*.lua` `min_range=0.02` vs G6 `range_min=0.15` (게이트웨이가 범위 밖을 NaN 처리하므로 실해는 없음) [코드 확인].
11. 2구조물 탐지는 좌측 전용(우측 장면은 `lidar_target=None`, `test_two_structure_gap.py` 확인) [코드 확인].
12. `Controller`가 `time.monotonic()`으로 기어 전환 1 s 대기 → 오프라인 시뮬에서 시계 주입 필요 (`tractor_parking_controller.py:60-62`) [실행 검증: 모듈 `time` 교체로 해결].

---

## 13. 검증하지 못한 것

- 실제 ROS 그래프(launch) 실행, Cartographer 동작, 실차 TF/IMU 축 방향 — 하드웨어/노드 미실행.
- 실측 카메라 보정이 없어 `ScanProjection` 실측 투영·`associate_candidates`의 실제 영상 결과는 미확인(랜덤 영상 추론 속도만 측정).
- `priority_schedule` 병렬 후보 스케줄러를 2구조물 장면에서 끝까지 돌린 계획 시간(단위 시험의 소형 장면만 통과 확인).
- 기록 bag(`mcap.zstd`) 재생/디코딩.
- `relative_yaw.launch.py`(`tractor_trailer_rviz_2d`) 내용.
- 갭 3.3 m의 단독(비경합) 계획 시간 — 측정값 73.6 s는 다른 계획과 CPU를 공유한 상태.
