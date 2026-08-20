#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include "global_defines.h"
#include "utile.h"

#include "config.h"
#include "lidar.h"
#include "color.h"
#include "cam.h"
#include "charuco.h"
#include "auto_calibration.h"
#include "reflect_panel.h"

#include <QMainWindow>
#include <QMessageBox>
#include <QKeyEvent>
#include <QFileDialog>
#include <QInputDialog>

#include <deque>

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget* parent = nullptr);
    ~MainWindow();

     CONFIG config;
     LIDAR lidar;
     CAM cam;
     CHARUCO charuco;
     AUTO_CALIB auto_calib;

     void init_module();
     void setup_vtk();
     void Init_plot();

     // plot
     void plot_text();
     void plot_img();
     void plot_coor();
     void plot_pts();
     void plot_lidar_pts();
     void plot_line_pts();
     void plot_cam_pts();
     void plot_model_pts();
     void overlay_lidar_pts(cv::Mat& img, int cam_idx);
     void cam_calib();
     void lidar_cam_calib();
     void lidar_align();
     void lidar_matching();
     void draw_coverage_heatmap(cv::Mat& img, int cam_idx);
     void check_repeatability();
     void map_check();
     void plot_map_pts();
     void reflect_panel_check();
     void plot_scan_plane();
     void plot_level_gauge();
     void plot_pattern_legend();

protected:
    void keyPressEvent(QKeyEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    // 키보드 넛지 로직 공통화: keyPressEvent(포커스가 일반 위젯일 때)와
    // eventFilter(VTK qvtkWidget처럼 event()를 오버라이드해 자체 처리하는 위젯일 때) 양쪽에서 호출
    bool handle_nudge_key(QKeyEvent* event);
    // lb_level_gauge/lb_pattern_legend는 버튼이 아니라 버튼이 아닌 상태 표시라 툴바가 아닌
    // qvtkWidget(3D 뷰) 위에 오버레이로 배치 — qvtkWidget이 리사이즈될 때마다 우측 상단에
    // 다시 붙인다(사용자 요청, 08-19)
    void reposition_reflect_overlays();

    Ui::MainWindow* ui;

    TIME_IMG cur_img;
    QString camera_capture_folder_path = QString("%1/capture").arg(QCoreApplication::applicationDirPath());

    int cam_callib_iter = 0;
    Eigen::Matrix<double, 6, 1> cam_calib_xi_avg = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix4d cam_calib_matrix_last = Eigen::Matrix4d::Identity();

    // marker 기반 cam extrinsic 서보 상태 (lb_info 표시용)
    QString marker_status;
    double last_marker_t = -1.0;   // 마지막으로 서보한 프레임 타임스탬프 (신선도 체크)

    // 키보드 넛지: TF 미세조정 스텝 크기 토글 (false=10mm/1deg, true=1mm/0.1deg)
    bool nudge_fine = false;

    // G2 맵 오버레이 갱신 억제 (포즈가 유의하게 바뀔 때만 재업로드)
    Eigen::Vector3d last_map_draw_pose = Eigen::Vector3d::Zero();
    bool map_drawn = false;
    // seed 입력 여부는 별도 플래그로 관리해야 한다.
    // 정합 성공(map_fit_valid)을 게이트로 쓰면, 라이다 미연결 등으로 첫 정합이 실패할 때
    // 50ms 틱마다 모달이 무한히 다시 뜨는 앱-불능 상태가 된다.
    bool map_seed_set = false;

    // G3 반복재현성: Save 1회 = 측정 1회. 직전 측정과의 차이로 절차 신뢰도 판정.
    std::vector<Eigen::Matrix4d> repeat_snapshot;   // [lidar_idx] 직전 저장 시점의 OFFSET
    std::vector<bool> has_snapshot;
    int repeat_run_no = 0;
    // 리포트(save_report)에서 재사용할 마지막 반복성 판정: NOT_RUN / FIRST / PASS / FAIL
    QString last_repeat_verdict = "NOT_RUN";

    // 비프 안내(레이저 수신기 UX 차용): 존 심각도별 간격으로 소리, 레벨 도달 시 완료음 1회
    double last_beep_t = 0.0;
    int last_beep_severity = -1;

    // 다조각 존 sticky: 원거리에서 다조각 세트(ABOVE/BELOW/FAR_BELOW)의 조각들이 빔 스팟
    // 폭 확장으로 병합되면 단일 조각으로 보여 CENTER/FAR_ABOVE로 오인됨(4.5m 실증, 08-20:
    // ABOVE 60x3이 210mm 단일로 붙어 가짜 "center — level" 판정). 병합은 흔하지만 그 역
    // (진짜 단일판이 규격 폭+간격의 세트로 쪼개짐)은 사실상 불가능 — 같은 bearing에서 최근
    // 다조각으로 확인된 존이 있으면 단일조각 판정을 그 존으로 유지.
    struct RecentMulti { double bearing_deg; reflect_panel::Zone zone; int piece_count; double t; };
    std::vector<RecentMulti> recent_multi;

    // reflect_smooth: 흰 반사점 표시용 시간 평균 필터 (최근 N프레임 각도빈별 평균).
    // 가장자리 혼합픽셀 잔차(±10mm)로 점열이 직선으로 안 보이는 것의 미용 처리 —
    // 표시 전용, 검출/판정에는 원본 사용 (사용자 요청, 08-20)
    std::deque<std::vector<Eigen::Vector2d>> reflect_pts_hist;

    // 스테이션(정면/좌/우)별 존 히스테리시스: 히트가 한두 프레임 사라져도 0.6s 유지해
    // pitch/roll 화살표가 검출 노이즈에 깜빡이지 않게 (08-19)
    reflect_panel::Zone held_front_zone = reflect_panel::Zone::UNKNOWN;
    reflect_panel::Zone held_left_zone = reflect_panel::Zone::UNKNOWN;
    reflect_panel::Zone held_right_zone = reflect_panel::Zone::UNKNOWN;
    double held_front_t = 0.0;
    double held_left_t = 0.0;
    double held_right_t = 0.0;

    // 반사테이프 패널 roll/pitch 레벨링 상태 (lb_info 표시용)
    QString reflect_status;
    // find_reflector 순환 이동용: 최근 프레임에서 검출된 히트 목록 + 다음에 이동할 인덱스
    std::vector<reflect_panel::PanelHit> last_reflect_hits;
    int reflect_cycle_idx = 0;

    // 검출 경계에서의 프레임간 hit 개수 흔들림(노이즈)이 그대로 lb_info 줄수 변화로 번져
    // 깜빡여 보이는 것을 완화 — 개수가 "줄어드는" 변화만 짧게 보류(늘어나는 새 검출은 즉시 반영)
    int reflect_hits_prev_count = 0;
    double reflect_last_shrink_hold_t = 0.0;

    // ChArUco 코너 커버리지 히트맵 (가이드 캡처용)
    static constexpr int HEATMAP_GRID_W = 10;
    static constexpr int HEATMAP_GRID_H = 8;
    // ponytail: 세션 내 누적만, 리셋 버튼 없음 — 필요해지면 bt_reset_heatmap 추가
    std::vector<std::vector<int>> corner_heatmap;  // [cam_idx][gy*W+gx]
    std::vector<int> capture_count;                // [cam_idx] 캡처된 이미지 수

public:
    // pcl viewer
    boost::shared_ptr<pcl::visualization::PCLVisualizer> viewer;

    QTimer plot_timer;


private Q_SLOTS:

    void tf_select();
    void tf_change();

    void bt_capture();
    void bt_intrinsic_calibration();

    void bt_reload_config();
    void bt_save();
    void bt_save_report();
    void bt_scan_save();
    void bt_set_tf();
    void bt_load_map();
    void bt_pose_capture();

    void bt_view_top();
    void bt_view_center();
    void bt_view_reset();
    void bt_find_reflector();

    void plot_loop();
};
#endif
