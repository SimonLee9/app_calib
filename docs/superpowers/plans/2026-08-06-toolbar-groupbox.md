# 상단 툴바 QGroupBox 재편 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** app_calib(Qt5)의 `mainwindow.ui` 상단 툴바(27개 위젯이 무라벨 한 줄에 뒤섞인 상태)를
8개의 라벨 있는 `QGroupBox`(TF/표시/오버레이/카메라 캡처/캘리브레이션 모드/Config/맵/반사테이프
캘리브)로 재구성해, 원하는 체크박스를 빠르게 찾을 수 있게 한다.

**Architecture:** 순수 `.ui` XML 레이아웃 변경. 기존 7개 `QVBoxLayout`(verticalLayout_2/3/4/5/6/7/8)과
그 자식 위젯의 objectName은 전부 그대로 유지하고, 각 레이아웃을 새 `QGroupBox`로 감싸 제목만 부여한다.
TF 섹션(콤보박스+스핀박스+버튼)도 별도 `QGroupBox`로 감싸 1행에 단독 배치하고, 나머지 7개
그룹박스는 새 `QHBoxLayout`(`horizontalLayout_groups`)으로 묶어 2행에 나란히 배치한다.
시그널/슬롯 연결(`mainwindow.cpp`의 `connect(...)`)은 objectName 기반이라 전혀 손대지 않는다.

**Tech Stack:** Qt5 Designer `.ui` XML, CMake `AUTOUIC`(uic가 빌드 시 `ui_mainwindow.h` 자동 생성).

## Global Constraints

- 스펙 문서: `docs/superpowers/specs/2026-08-06-toolbar-groupbox-design.md`
- 범위: 상단 툴바만. 3D 뷰포트(`qvtkWidget`)와 `lb_info` 텍스트 오버레이는 위치 좌표(y, height)
  조정 외에 다른 변경 없음.
- 시그널/슬롯/C++ 로직 변경 없음 — objectName 전부 그대로 유지.
- 그룹박스 접기/펼치기 기능 없음(고정 라벨만).
- "캘리브레이션 모드" 5개 체크박스를 라디오버튼으로 바꾸는 것은 이번 스코프 아님.
- 빌드 디렉토리: `/home/rainbow/ws/app_calib/.claude/worktrees/tidy-bubbling-hummingbird/build-check`
  (CMake 캐시가 이미 구성돼 있음, `cmake --build . -j4` 로 빌드). 산출물은
  `.../build/calib`(RUNTIME_OUTPUT_DIRECTORY가 소스 루트의 `build/`로 고정돼 있음).

---

### Task 1: `mainwindow.ui` 레이아웃 재구성 (그룹박스 8개 + 2행 배치 + 뷰포트 좌표 조정)

**Files:**
- Modify: `mainwindow.ui` (전체 파일 중 `verticalLayoutWidget`의 `geometry`/`layout` 블록과
  `qvtkWidget`의 `geometry` 블록)

**Interfaces:**
- Consumes: 없음 (다른 태스크의 산출물에 의존하지 않음)
- Produces: `ui_mainwindow.h`에 신규 `QGroupBox* grp_tf, grp_display, grp_overlay,
  grp_cam_capture, grp_calib_mode, grp_config, grp_map, grp_reflect` 멤버 및 신규
  `QHBoxLayout* horizontalLayout_groups` 멤버가 생성됨(Task 2가 이 이름들을 grep으로 검증할 때 사용).
  기존 위젯 멤버(`cb_sensor`, `spb_tx`...`spb_rz`, `bt_set_tf`, `ckb_plotpts`...`ckb_scan_plane`,
  `bt_capture`...`bt_pose_capture`)는 이름/타입 변경 없음.

- [ ] **Step 1: `verticalLayoutWidget`의 geometry를 91px에서 200px로 변경**

`mainwindow.ui`에서 다음 블록을 찾아:

```xml
    <property name="geometry">
     <rect>
      <x>0</x>
      <y>0</y>
      <width>1353</width>
      <height>91</height>
     </rect>
    </property>
```

다음으로 교체 (이 블록은 `<widget class="QWidget" name="verticalLayoutWidget">` 바로 아래
첫 `<property name="geometry">` — 파일 전체에서 `<height>91</height>`가 있는 유일한 곳):

```xml
    <property name="geometry">
     <rect>
      <x>0</x>
      <y>0</y>
      <width>1353</width>
      <height>200</height>
     </rect>
    </property>
```

- [ ] **Step 2: `verticalLayoutWidget` 내부 `<layout class="QVBoxLayout" name="verticalLayout">`
  전체를 그룹박스 구조로 교체**

`<layout class="QVBoxLayout" name="verticalLayout">`로 시작해서 그 짝이 맞는
`</layout>`(TF 스핀박스/체크박스 8개 그룹을 전부 포함하는 가장 바깥 레이아웃, 현재 파일에서
`<layout class="QHBoxLayout" name="horizontalLayout">` 하나만 `<item>`으로 담고 있는 블록)를
통째로 아래 새 블록으로 교체한다. 기존 자식 위젯(`cb_sensor`, `spb_tx`~`spb_rz`, `bt_set_tf`,
`ckb_plotpts`, `ckb_model_pts`, `ckb_cam_pts`, `ckb_charuco`, `ckb_lidar_overlay`, `bt_capture`,
`bt_intrinsic_calibration`, `ckb_lidar_align`, `ckb_corner_calib`, `ckb_lidar_matching`,
`ckb_cam_caliration`, `ckb_marker_calib`, `bt_reload_config`, `bt_save`, `bt_load_map`,
`ckb_map_check`, `bt_pose_capture`, `ckb_reflect_panel`, `ckb_scan_plane`)의 `<property>` 값은
전부 원본 그대로 옮겨온 것이므로 오탈자 없이 그대로 붙여넣는다:

```xml
    <layout class="QVBoxLayout" name="verticalLayout">
     <item>
      <widget class="QGroupBox" name="grp_tf">
       <property name="title">
        <string>TF</string>
       </property>
       <layout class="QHBoxLayout" name="horizontalLayout">
        <property name="sizeConstraint">
         <enum>QLayout::SetMinAndMaxSize</enum>
        </property>
        <item>
         <widget class="QComboBox" name="cb_sensor"/>
        </item>
        <item>
         <widget class="QLabel" name="lb_tf">
          <property name="text">
           <string>TF</string>
          </property>
         </widget>
        </item>
        <item>
         <widget class="QDoubleSpinBox" name="spb_tx">
          <property name="decimals">
           <number>3</number>
          </property>
          <property name="minimum">
           <double>-99.900000000000006</double>
          </property>
          <property name="singleStep">
           <double>0.005000000000000</double>
          </property>
         </widget>
        </item>
        <item>
         <widget class="QDoubleSpinBox" name="spb_ty">
          <property name="decimals">
           <number>3</number>
          </property>
          <property name="minimum">
           <double>-99.989999999999995</double>
          </property>
          <property name="singleStep">
           <double>0.005000000000000</double>
          </property>
         </widget>
        </item>
        <item>
         <widget class="QDoubleSpinBox" name="spb_tz">
          <property name="decimals">
           <number>3</number>
          </property>
          <property name="minimum">
           <double>-99.989999999999995</double>
          </property>
          <property name="singleStep">
           <double>0.005000000000000</double>
          </property>
         </widget>
        </item>
        <item>
         <widget class="QDoubleSpinBox" name="spb_rx">
          <property name="decimals">
           <number>3</number>
          </property>
          <property name="minimum">
           <double>-360.000000000000000</double>
          </property>
          <property name="maximum">
           <double>360.000000000000000</double>
          </property>
          <property name="singleStep">
           <double>0.100000000000000</double>
          </property>
         </widget>
        </item>
        <item>
         <widget class="QDoubleSpinBox" name="spb_ry">
          <property name="decimals">
           <number>3</number>
          </property>
          <property name="minimum">
           <double>-360.000000000000000</double>
          </property>
          <property name="maximum">
           <double>360.000000000000000</double>
          </property>
          <property name="singleStep">
           <double>0.100000000000000</double>
          </property>
         </widget>
        </item>
        <item>
         <widget class="QDoubleSpinBox" name="spb_rz">
          <property name="decimals">
           <number>3</number>
          </property>
          <property name="minimum">
           <double>-360.000000000000000</double>
          </property>
          <property name="maximum">
           <double>360.000000000000000</double>
          </property>
          <property name="singleStep">
           <double>0.100000000000000</double>
          </property>
         </widget>
        </item>
        <item>
         <widget class="QPushButton" name="bt_set_tf">
          <property name="text">
           <string>Set TF</string>
          </property>
         </widget>
        </item>
       </layout>
      </widget>
     </item>
     <item>
      <layout class="QHBoxLayout" name="horizontalLayout_groups">
       <item>
        <widget class="QGroupBox" name="grp_display">
         <property name="title">
          <string>표시</string>
         </property>
         <layout class="QVBoxLayout" name="verticalLayout_2">
          <item>
           <widget class="QCheckBox" name="ckb_plotpts">
            <property name="text">
             <string>lidar_pts</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_model_pts">
            <property name="text">
             <string>model_pts</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_cam_pts">
            <property name="text">
             <string>cam_pts</string>
            </property>
           </widget>
          </item>
         </layout>
        </widget>
       </item>
       <item>
        <widget class="QGroupBox" name="grp_overlay">
         <property name="title">
          <string>오버레이</string>
         </property>
         <layout class="QVBoxLayout" name="verticalLayout_6">
          <item>
           <widget class="QCheckBox" name="ckb_charuco">
            <property name="text">
             <string>charuco</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_lidar_overlay">
            <property name="text">
             <string>lidar_overlay</string>
            </property>
           </widget>
          </item>
         </layout>
        </widget>
       </item>
       <item>
        <widget class="QGroupBox" name="grp_cam_capture">
         <property name="title">
          <string>카메라 캡처</string>
         </property>
         <layout class="QVBoxLayout" name="verticalLayout_4">
          <item>
           <widget class="QPushButton" name="bt_capture">
            <property name="text">
             <string>Capture</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QPushButton" name="bt_intrinsic_calibration">
            <property name="text">
             <string>intrin_calib</string>
            </property>
           </widget>
          </item>
         </layout>
        </widget>
       </item>
       <item>
        <widget class="QGroupBox" name="grp_calib_mode">
         <property name="title">
          <string>캘리브레이션 모드</string>
         </property>
         <layout class="QVBoxLayout" name="verticalLayout_5">
          <item>
           <widget class="QCheckBox" name="ckb_lidar_align">
            <property name="text">
             <string>lidar_align</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_corner_calib">
            <property name="text">
             <string>corner_calib</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_lidar_matching">
            <property name="text">
             <string>lidar_matching</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_cam_caliration">
            <property name="text">
             <string>cam_calib</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_marker_calib">
            <property name="text">
             <string>marker_calib</string>
            </property>
           </widget>
          </item>
         </layout>
        </widget>
       </item>
       <item>
        <widget class="QGroupBox" name="grp_config">
         <property name="title">
          <string>Config</string>
         </property>
         <layout class="QVBoxLayout" name="verticalLayout_3">
          <item>
           <widget class="QPushButton" name="bt_reload_config">
            <property name="text">
             <string>Reload</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QPushButton" name="bt_save">
            <property name="text">
             <string>save</string>
            </property>
           </widget>
          </item>
         </layout>
        </widget>
       </item>
       <item>
        <widget class="QGroupBox" name="grp_map">
         <property name="title">
          <string>맵</string>
         </property>
         <layout class="QVBoxLayout" name="verticalLayout_7">
          <item>
           <widget class="QPushButton" name="bt_load_map">
            <property name="text">
             <string>load_map</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_map_check">
            <property name="text">
             <string>map_check</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QPushButton" name="bt_pose_capture">
            <property name="text">
             <string>4pose_capture</string>
            </property>
           </widget>
          </item>
         </layout>
        </widget>
       </item>
       <item>
        <widget class="QGroupBox" name="grp_reflect">
         <property name="title">
          <string>반사테이프 캘리브</string>
         </property>
         <layout class="QVBoxLayout" name="verticalLayout_8">
          <item>
           <widget class="QCheckBox" name="ckb_reflect_panel">
            <property name="text">
             <string>reflect_panel</string>
            </property>
           </widget>
          </item>
          <item>
           <widget class="QCheckBox" name="ckb_scan_plane">
            <property name="text">
             <string>scan_plane</string>
            </property>
           </widget>
          </item>
         </layout>
        </widget>
       </item>
      </layout>
     </item>
    </layout>
```

- [ ] **Step 3: `qvtkWidget`의 geometry를 새 툴바 높이(200px)에 맞게 조정**

다음 블록(현재 파일에서 `<y>90</y>`와 `<height>631</height>`가 같이 있는 유일한 곳,
`QVTKOpenGLNativeWidget` 위젯의 geometry):

```xml
    <property name="geometry">
     <rect>
      <x>0</x>
      <y>90</y>
      <width>1351</width>
      <height>631</height>
     </rect>
    </property>
```

다음으로 교체:

```xml
    <property name="geometry">
     <rect>
      <x>0</x>
      <y>200</y>
      <width>1351</width>
      <height>523</height>
     </rect>
    </property>
```

(`lb_screen`, `lb_info`는 `qvtkWidget`의 자식이라 좌표가 `qvtkWidget` 기준 상대좌표 —
그대로 둔다.)

- [ ] **Step 4: 빌드해서 uic가 새 위젯을 정상 생성하는지 확인**

```bash
cd /home/rainbow/ws/app_calib/.claude/worktrees/tidy-bubbling-hummingbird/build-check
cmake --build . -j4
```

Expected: `[100%] Built target calib` 로 끝남 (에러 없음). 실패하면 XML 들여쓰기/태그 짝이
안 맞는 것이니 Step 2에서 붙여넣은 블록의 `<layout>`/`<widget>`/`<item>` 태그 개수를 다시 확인.

- [ ] **Step 5: 생성된 `ui_mainwindow.h`에 신규 그룹박스 멤버가 있는지 grep으로 확인**

```bash
grep -n "grp_tf\|grp_display\|grp_overlay\|grp_cam_capture\|grp_calib_mode\|grp_config\|grp_map\|grp_reflect\|horizontalLayout_groups" \
  /home/rainbow/ws/app_calib/.claude/worktrees/tidy-bubbling-hummingbird/build-check/calib_autogen/include/ui_mainwindow.h
```

Expected: 8개 `QGroupBox *grp_...` 선언 + `QHBoxLayout *horizontalLayout_groups` 선언이
`grep` 결과에 나타남 (각 이름당 최소 2줄: 멤버 선언 + `setupUi` 내 생성 코드).

- [ ] **Step 6: 커밋**

```bash
cd /home/rainbow/ws/app_calib/.claude/worktrees/tidy-bubbling-hummingbird
git add mainwindow.ui
git commit -m "app_calib UI: 상단 툴바를 8개 QGroupBox로 재구성"
```

---

### Task 2: 실행 후 시각 확인 + 기존 동작 회귀 스모크 테스트

**Files:** 없음 (코드 변경 없음, 검증만)

**Interfaces:**
- Consumes: Task 1이 생성한 `build/calib` 바이너리, `grp_*`/`horizontalLayout_groups` 위젯
- Produces: 없음 (최종 검증 태스크)

- [ ] **Step 1: 로컬(또는 로봇)에서 `calib` 실행**

로컬 X 디스플레이가 있다면:

```bash
cd /home/rainbow/ws/app_calib/.claude/worktrees/tidy-bubbling-hummingbird/build
DISPLAY=:1 ./calib &
sleep 3
```

(로봇에 배포해 확인하는 경우: 기존 세션에서 써온 절차 그대로 —
`rsync` 로 `build/calib`를 `~/app_calib_deploy/build/calib`에 덮어쓰고,
`DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority setsid ./calib` 로 재기동.)

- [ ] **Step 2: 스크린샷으로 8개 그룹박스가 제목과 함께 2행으로 렌더링됐는지 확인**

```bash
DISPLAY=:1 ffmpeg -y -f x11grab -video_size 1353x723 -i :1 -frames:v 1 /tmp/toolbar_check.png
```

Expected: 스크린샷에서 1행에 "TF" 제목의 그룹박스(콤보박스+스핀박스 6개+Set TF 버튼), 2행에
"표시"/"오버레이"/"카메라 캡처"/"캘리브레이션 모드"/"Config"/"맵"/"반사테이프 캘리브" 7개
그룹박스가 테두리+제목과 함께 나란히 보임. 겹침/잘림 없음.

- [ ] **Step 3: 기존 동작 회귀 스모크 테스트 — 체크박스 토글이 여전히 작동하는지 확인**

`ckb_reflect_panel`을 클릭 후 `lb_info`에 텍스트가 갱신되는지(라이다 연결 여부에 따라
`[REFLECT] ...` 또는 `waiting for scan...` 등) 확인. 아무 반응 없거나 크래시하면 objectName이
Step 2에서 깨졌다는 뜻 — `mainwindow.cpp`의 `connect(ui->ckb_..., ...)` 호출과 `.ui`의
objectName이 일치하는지 `grep -n "ckb_reflect_panel" mainwindow.cpp mainwindow.ui`로 대조.

- [ ] **Step 4: 완료 보고**

스크린샷 경로와 함께 사용자에게 결과 공유. 문제 없으면 별도 커밋 불필요(Task 1에서 이미 커밋됨).
