#!/usr/bin/env python3
"""Write README.md into one evaluation bag folder from its metadata and check output.

usage: write_readme.py <bag dir> <route name> <scenario> <route yaml> <check json> <sim commit> <core commit>
"""
import json
import sys
from pathlib import Path

import yaml

bag, route, scenario, route_yaml, check_json, sim_commit, core_commit = sys.argv[1:8]
bag = Path(bag)
meta = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
chk = json.loads(Path(check_json).read_text())
dur = meta['duration']['nanoseconds'] * 1e-9
topics = sorted(meta['topics_with_message_count'], key=lambda t: t['topic_metadata']['name'])
GT = {'/bluerov2/odometry', '/bluerov2/fls/segmentation', '/tf'}
NOTE = {
    '/bluerov2/odometry': '**정답 — 평가 전용** (시뮬 정답 자세 · 속도, world_ned)',
    '/tf': '**정답 — 평가 전용** world_ned → bluerov2/base_link (시뮬 정답). 재생 시 추정기에 넘기지 말 것',
    '/bluerov2/fls/segmentation': '**정답 — 평가 전용** FLS 분할 라벨(물체 클래스)',
    '/tf_static': '센서 장착 bluerov2/base_link → 센서 프레임(장면 파일 origin) + base_link_frd',
    '/bluerov2/stereo/right/camera_info': f"P[3] = Tx = {chk.get('right_P', {}).get('Tx')} (= −fx · 기준선)",
    '/bluerov2/INS': 'Stonefish 내장 항법 출력(참고용)',
    '/bluerov2/cmd_pose': '경로 추종 명령(참고용)',
    '/bluerov2/control_mode': '제어 모드(참고용)',
}
rows = '\n'.join(
    f"| `{t['topic_metadata']['name']}` | `{t['topic_metadata']['type']}` | {t['message_count']} | "
    f"{t['message_count'] / dur:.2f} | {NOTE.get(t['topic_metadata']['name'], '')} |" for t in topics)
imu = chk.get('imu_orientation_err_deg', {})
dvl = chk.get('dvl', {})
text = f"""# 평가용 시뮬 데이터셋 `{bag.name}`

krit 위치인식 · 지도 평가용 Stonefish 녹화(2026-12-08). 설계 · 판정 기록은 작업 폴더
`02_work/2026-12-07_colcon-ws2-merge-refactor/tracks/sim-data.md`.

## 요약

| 항목 | 값 |
|:---|:---|
| 경로 | {route} (`{Path(route_yaml).name}`) |
| 장면 | `{scenario}` (세계 `data/worlds/world_eval.scn`) |
| 길이 | {dur:.1f} s, 메시지 {meta['message_count']} |
| 정답 경로 길이 | {chk.get('gt_path_length_m')} m |
| DVL 고도 | 중앙 {chk.get('altitude_m', {}).get('median')} m (1 % {chk.get('altitude_m', {}).get('p1')}, 99 % {chk.get('altitude_m', {}).get('p99')}) |
| 저장 형식 | rosbag2 sqlite3, 압축 없음 |
| 코드 | stonefish_sim `feat/eval-dataset` {sim_commit}, Stonefish 코어 포크 {core_commit} |
| 렌더링 | RTX 4060 (PRIME offload, `{bag.name}_logs/gpu_t*.txt`) |

## 토픽

| 토픽 | 형식 | 개수 | Hz | 비고 |
|:---|:---|--:|--:|:---|
{rows}

**정답(평가 전용)** 은 `/bluerov2/odometry`, `/tf`(world_ned → base_link), `/bluerov2/fls/segmentation`
과 아래 정답 산출물이다. 추정기(SLAM · 추측항법 · 지도)의 입력으로 쓰면 특권 정보다.
재생할 때는 `--topics` 로 센서 토픽만 고르거나 `/tf` 를 빼고 재생한다.

## 잡음 (장면 파일 `bluerov2.scn`, 실기 규격)

| 센서 | 설정 | 출처 | 이 bag 실측(정답 대비) |
|:---|:---|:---|:---|
| IMU 자세 | roll · pitch 0.2°, yaw 0.25° (1σ), 방위 표류 0.5°/h | TRAX2 · FI200P 규격 | 표준편차 rpy {imu.get('std_rpy')}° |
| DVL 속도 | 곱 잡음 0.2 % + 0.0015 m/s | Pathfinder 0.2 % | 오차 표준편차 {dvl.get('err_std')} m/s (중앙 속력 {dvl.get('speed_median')} m/s, 기대 {dvl.get('expected_std_at_median_speed')}) |
| DVL 고도 | 0.001 m | 규격 없음(이전 값) | |
| 압력 | 600 Pa | PA-35Xed FS 0.02 % × FS 30 bar(가정) | 잔차 표준편차 {chk.get('pressure', {}).get('residual_std_Pa')} Pa |
| FLS | 곱 0.01 · 더함 0.02 | 이전 값 | |

한계: 잡음은 표본마다 독립인 백색 잡음이다. 실기의 축척 · 방위 편향은 없다.
좌우 카메라는 같은 순간에 찍히지 않는다(수십 ms 어긋남).

## 프레임

world_ned(x 북 · y 동 · z 아래). 센서 메시지의 `header.frame_id` 는 센서 이름
(`bluerov2/imu_filter`, `bluerov2/dvl`, `bluerov2/pressure`, `bluerov2/camera_left`, `bluerov2/camera_right`,
`bluerov2/fls` …)이고, 그 장착이 `/tf_static` 에 있다. DVL 장착은 rpy (3.14, 0, 0).

## 정답 산출물 (평가 전용)

`../2026-12-08-eval-ground-truth/` — `objects.json`(기지 물체 9 개: 모양 · 치수 · 자세 · 부피 · 해저면 위 부피),
`objects/*.ply`, `terrain_world_ned.ply`, `scene_world_ned.ply`, `heightfield.npz`, `area.json`(평가 영역
x [−7.5, 7.5], y [3, 18] m). 만든 스크립트: stonefish_sim `tools/eval_dataset/ground_truth.py`.

## 녹화 확인 (`tools/eval_dataset/check_bag.py`)

```json
{json.dumps(chk, indent=1, ensure_ascii=False)}
```
"""
(bag / 'README.md').write_text(text)
print('README written', bag / 'README.md')
