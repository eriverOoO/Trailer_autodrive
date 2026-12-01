# 2026-12-01 손밀기 주차 공간 탐색

원본 로그, UI 화면, 설정 및 ROS bag은 [GitHub 릴리스](https://github.com/eriverOoO/Trailer_autodrive/releases/tag/hand-push-20261201)에 있습니다. 시각은 모두 KST입니다.

| 탐색 시작 | 기록 폴더 | ROS bag 녹화 구간 | 메시지 |
| --- | --- | --- | ---: |
| 18:36:33 | `hand_push_20261201_183633` | UI 화면과 ROS 로그 | — |
| 18:38:41 | `hand_push_20261201_183845` | 18:38:45–18:39:06 (20.7초) | 5,198 |
| 18:39:05 | `hand_push_20261201_183946` | 18:39:46–18:41:25 (98.1초) | 26,043 |
| 18:43:02 | `hand_push_20261201_184243` | 18:42:44–18:46:07 (202.9초) | 52,585 |

ROS bag에는 카메라 원본, 라이다 스캔과 스캔 매칭 점군, SLAM 지도, TF 및 탐색 상태가 들어 있습니다. 세 bag에서 참고 경로 메시지는 0개였습니다. 마지막 재시험은 출발점으로 돌아온 뒤 기존 Cartographer 세션을 사용했습니다.

## 파일 풀기

릴리스에서 첨부 파일을 모두 같은 디렉터리에 내려받은 다음 실행합니다.

```bash
set -e
sha256sum -c SHA256SUMS
for archive in hand_push_20261201_*.tar; do
  tar -xf "$archive"
done
cat hand_push_20261201_184243.tar.part-00 \
    hand_push_20261201_184243.tar.part-01 | tar -xf -
```

각 폴더의 `bag_info.txt`에서 토픽별 메시지 수를 볼 수 있습니다. ROS Humble 환경에서 `ros2 bag info <기록 폴더>/rosbag_mcap`으로도 확인할 수 있습니다.
