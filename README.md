# AVP 과제

AVP 과제의 카메라·라이다 캘리브레이션 관련 코드, 문서, 결과를 모은 저장소입니다.
원본 수집 데이터(라이다 bin/npy, 영상, pcap, 압축본)는 용량 때문에 포함하지 않았습니다.

## 폴더

| 폴더 | 내용 | 출처 |
|---|---|---|
| `Lidar_Camera_Calibration/` | 라이다-카메라 캘리브레이션 스크립트, 실험 기록, 보정 결과 | [GeunheePARKKK/AVP](https://github.com/GeunheePARKKK/AVP) |
| `TalkFile_AVP_calib/` | 카메라 1~4번 캘리브레이션 결과 (yaml, json, 이미지) | 로컬 작업물 |
| `what-limits-alignment/` | `calib/`, `calib_data/`, `tools/calib/` 폴더 | [AUTONOMOUS-PCC-Inc/what-limits-alignment](https://github.com/AUTONOMOUS-PCC-Inc/what-limits-alignment) |
| `LiDAR_ws/Camera-LiDAR_Calib/multisensor_calibration/` | 다중 센서 캘리브레이션 ROS 2 패키지 (로컬 수정 포함) | [FraunhoferIOSB/multisensor_calibration](https://github.com/FraunhoferIOSB/multisensor_calibration), 라이선스는 폴더 안 `LICENSE` 참고 |
| `LiDAR_ws/Camera-LiDAR_Calib/daheng_camera/` | Daheng 카메라 ROS 2 노드와 카메라별 설정 | 로컬 작업물 (`gxipy`는 Daheng SDK) |
| `LiDAR_ws/chlalsrb/` | 캘리브레이션 스크립트와 자세별 뷰 이미지 | 로컬 작업물 |
| `daheng_ws_1/` | Daheng 카메라·VLP-16 수집, 동기화, 내부 파라미터 캘리브레이션 스크립트와 문서 (녹화 세션 데이터 제외) | 로컬 작업물 (`vendor/gxipy`는 Daheng SDK) |
