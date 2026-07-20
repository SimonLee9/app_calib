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

#include <QMainWindow>
#include <QMessageBox>
#include <QKeyEvent>
#include <QFileDialog>
#include <QInputDialog>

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

protected:
    void keyPressEvent(QKeyEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    // 키보드 넛지 로직 공통화: keyPressEvent(포커스가 일반 위젯일 때)와
    // eventFilter(VTK qvtkWidget처럼 event()를 오버라이드해 자체 처리하는 위젯일 때) 양쪽에서 호출
    bool handle_nudge_key(QKeyEvent* event);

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
    void bt_set_tf();
    void bt_load_map();
    void bt_pose_capture();

    void plot_loop();
};
#endif
