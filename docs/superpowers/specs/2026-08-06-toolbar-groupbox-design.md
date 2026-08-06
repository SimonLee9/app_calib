# app_calib 상단 툴바 재편 — QGroupBox 기능별 그룹화

날짜: 2026-08-06

## 배경

`mainwindow.ui`의 상단 툴바(`verticalLayoutWidget`, 91px 높이)에 체크박스 13개, 버튼 7개,
콤보박스 1개, TF 스핀박스 6개 — 총 27개 위젯이 한 줄에 나란히 붙어 있다. 반사테이프 패널
기반 라이다 roll/pitch 레벨링 기능(reflect_panel, scan_plane)이 추가되며 체크박스가 계속
늘어나 이미 빽빽한 상태.

**핵심 발견**: 위젯들은 이미 7개의 논리적 그룹으로 나뉘어 코드에 존재한다
(`verticalLayout_2`~`verticalLayout_8`, 각각 별도 `QVBoxLayout`). 다만 제목도 테두리도 없어서
시각적으로는 구분되지 않고 하나로 뭉쳐 보인다.

## 문제/요구사항 (사용자 확인)

- 개편 범위: **상단 툴바만** (3D 뷰포트, lb_info 텍스트 오버레이는 변경하지 않음)
- 사용자: **본인만 사용** — 라벨보다 근접감/속도 우선
- 주요 불편: **원하는 체크박스를 빠르게 찾기 힘듦** (13개가 무라벨로 뒤죽박죽)
- 조직화 방식: **기능 영역별 그룹박스 + 라벨**

## 설계

### 1. 그룹 구성 (기존 7개 논리 그룹 + TF, 총 8개)

기존 위젯/시그널/슬롯은 전혀 변경하지 않고, 각 기존 레이아웃을 `QGroupBox`로 감싸 제목만 부여한다.

| 그룹 제목 | 위젯 (기존 레이아웃) |
|---|---|
| TF | `cb_sensor`, `spb_tx/ty/tz/rx/ry/rz`, `bt_set_tf` (기존 `horizontalLayout` 상단부) |
| 표시 | `ckb_plotpts`(lidar_pts), `ckb_model_pts`, `ckb_cam_pts` (`verticalLayout_2`) |
| 오버레이 | `ckb_charuco`, `ckb_lidar_overlay` (`verticalLayout_6`) |
| 카메라 캡처 | `bt_capture`, `bt_intrinsic_calibration` (`verticalLayout_4`) |
| 캘리브레이션 모드 | `ckb_lidar_align`, `ckb_corner_calib`, `ckb_lidar_matching`, `ckb_cam_caliration`, `ckb_marker_calib` (`verticalLayout_5`) |
| Config | `bt_reload_config`, `bt_save` (`verticalLayout_3`) |
| 맵 | `bt_load_map`, `ckb_map_check`, `bt_pose_capture` (`verticalLayout_7`) |
| 반사테이프 캘리브 | `ckb_reflect_panel`, `ckb_scan_plane` (`verticalLayout_8`) |

### 2. 레이아웃 배치 — 2행

- **1행**: TF 그룹박스 단독 (원래도 가로로 넓은 한 줄이라 다른 그룹과 섞으면 비효율적)
- **2행**: 표시 / 오버레이 / 카메라 캡처 / 캘리브레이션 모드 / Config / 맵 / 반사테이프 캘리브
  7개 그룹박스를 가로로 나란히 배치. 그룹 내부는 기존처럼 세로 스택 유지.

전체 툴바 높이는 91px → 약 180~200px로 증가 예상(그룹 제목/테두리/여백 포함). 3D 뷰포트 대비
여전히 작은 비중.

### 3. 접기/펼치기 기능

**포함하지 않음.** QGroupBox의 체크 가능(checkable) 옵션으로 그룹 접기/펼치기가 기본 지원되지만,
사용자가 명시적으로 "고정 라벨만, 접기 불필요"로 확인함. 상태 기억/세션 간 유지 등 부가 복잡성을
피함(YAGNI).

## 범위 밖

- 3D 뷰포트, `lb_info` 텍스트 오버레이 — 변경 없음
- "캘리브레이션 모드" 5개 체크박스를 라디오버튼(상호배타)으로 전환 — 별도 논의 필요(의미상
  배타적인지 코드 검증 필요), 이번 스코프 아님
- 시그널/슬롯 로직 변경 — 없음. 순수 `.ui` 구조 변경(그룹박스로 감싸기 + 제목)만 수행

## 리스크

낮음. 기존 위젯의 objectName, 시그널 연결(`connect(...)` in `mainwindow.cpp`)은 그대로 유지되므로
동작 변화 없음. 실패 모드는 사실상 "레이아웃이 안 예쁘다" 정도 — 실행 후 스크린샷으로 바로 확인
가능.

## 검증 방법

빌드 후 로컬 또는 로봇에서 실행해 스크린샷으로 확인. 각 그룹박스 제목이 보이고, 위젯들이 올바른
그룹에 속해 있으며, 기존 체크박스/버튼 클릭 동작(시그널 연결)이 그대로 작동하는지 확인.
