#include "mainwindow.h"
#include "ui_mainwindow.h"

// scan_plane 부채꼴 메쉬용
#include <vtkPoints.h>
#include <vtkCellArray.h>
#include <vtkTriangle.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>
#include <algorithm>
#include <QPainter>
#include <QPixmap>
#include <QStatusBar>
#include <QProcess>

// reflect_panel_check() 근처에 정의됨 — bt_find_reflector()에서도 동일 Z 오프셋을 써야 해서 전방선언
static double zone_z_offset(reflect_panel::Zone z);

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , plot_timer(this)
{
    ui->setupUi(this);

    // button
    connect(ui->bt_intrinsic_calibration, SIGNAL(clicked()), this, SLOT(bt_intrinsic_calibration()));

    connect(ui->bt_reload_config, SIGNAL(clicked()), this, SLOT(bt_reload_config()));
    connect(ui->bt_save, SIGNAL(clicked()), this, SLOT(bt_save()));
    connect(ui->bt_save_report, SIGNAL(clicked()), this, SLOT(bt_save_report()));
    connect(ui->bt_scan_save, SIGNAL(clicked()), this, SLOT(bt_scan_save()));
    connect(ui->bt_set_tf, SIGNAL(clicked()), this, SLOT(bt_set_tf()));
    connect(ui->bt_capture, SIGNAL(clicked()), this, SLOT(bt_capture()));
    connect(ui->bt_load_map, SIGNAL(clicked()), this, SLOT(bt_load_map()));
    connect(ui->bt_pose_capture, SIGNAL(clicked()), this, SLOT(bt_pose_capture()));

    connect(ui->bt_view_top, SIGNAL(clicked()), this, SLOT(bt_view_top()));
    connect(ui->bt_view_center, SIGNAL(clicked()), this, SLOT(bt_view_center()));
    connect(ui->bt_view_reset, SIGNAL(clicked()), this, SLOT(bt_view_reset()));
    connect(ui->bt_find_reflector, SIGNAL(clicked()), this, SLOT(bt_find_reflector()));

    connect(ui->cb_sensor, SIGNAL(currentIndexChanged(int)), this, SLOT(tf_select()));
    connect(ui->spb_tx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    connect(ui->spb_ty, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    connect(ui->spb_tz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    connect(ui->spb_rx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    connect(ui->spb_ry, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    connect(ui->spb_rz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));


    connect(&plot_timer, SIGNAL(timeout()), this, SLOT(plot_loop()));

    ui->qvtkWidget->setToolTip(
        "Keyboard TF nudge:\n"
        "  Left/Right = tx, Up/Down = ty, PgUp/PgDn = tz\n"
        "  [ / ] = yaw (rz), Shift+arrows = rx/ry\n"
        "  +/- = step size (10mm,1deg / 1mm,0.1deg)");

    // QVTKOpenGLNativeWidget::event()가 오버라이드되어 KeyPress를 VTK 인터랙터로 위임하고
    // 항상 처리됨으로 보고 → Qt의 통상적 '미처리시 부모로 전파' 체인이 발동하지 않음.
    // eventFilter는 notify() 단계에서 대상의 event()보다 먼저 실행되므로 여기서 선점.
    ui->qvtkWidget->installEventFilter(this);

    init_module();
    setup_vtk();
    Init_plot();
    tf_select();

    // 이 로봇이 맞는지 화면에서 바로 확인 — slamnav2에서 자동 로드된 모델명 + 라이다 IP
    // (기존엔 터미널 로그로만 확인 가능했음, 사용자 요청 08-19)
    {
        QString bar = config.get_robot_model().empty()
                ? QString("robot: (slamnav2 config 없음 — app_calib 자체 설정 사용)")
                : QString("robot: %1").arg(QString::fromStdString(config.get_robot_model()));
        const auto& ips = config.get_lidar_ip();
        for(size_t i = 0; i < ips.size(); ++i)
        {
            bar += QString("   lidar%1: %2").arg(i).arg(QString::fromStdString(ips[i]));
        }
        statusBar()->showMessage(bar);
    }

    plot_timer.start(50);
}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::init_module()
{
    config.set_config_path(QDir::currentPath() + "/../config.json");
    config.load_config();

    cam.set_config(&config);
    cam.intrinsic_select(INTRINSIC_OPTION::INTERNEAL);
//    cam.intrinsic_select(INTRINSIC_OPTION::CUSTOM);
    cam.open();

    lidar.set_config(&config);
    lidar.open();

    charuco.set_config(&config);
    charuco.set_cam(&cam);

    auto_calib.set_config(&config);
    auto_calib.set_lidar(&lidar);
    auto_calib.set_cam(&cam);
    auto_calib.load_model(QDir::currentPath() + "/../model/v.pcd", QDir::currentPath() + "/../model/D400_amr_20000.pcd");

    repeat_snapshot.assign(config.get_lidar_sensor_num(), Eigen::Matrix4d::Identity());
    has_snapshot.assign(config.get_lidar_sensor_num(), false);

    // 코너 커버리지 히트맵 + 캡처 카운터 (cam_sensor_num은 config 로드 후 확정)
    corner_heatmap.assign(config.get_cam_sensor_num(), std::vector<int>(HEATMAP_GRID_W * HEATMAP_GRID_H, 0));
    capture_count.assign(config.get_cam_sensor_num(), 0);
    for(int i = 0; i < config.get_cam_sensor_num(); ++i)
    {
        QString save_path = QString(camera_capture_folder_path + "/%1").arg(i);
        QDir dir(save_path);
        if(dir.exists())
        {
            capture_count[i] = dir.entryList(QStringList() << "*.png", QDir::Files).size();
        }
    }
}

bool MainWindow::handle_nudge_key(QKeyEvent* event)
{
    double lin_step = nudge_fine ? 0.001 : 0.01;   // 1mm / 10mm
    double ang_step = nudge_fine ? 0.1 : 1.0;      // 0.1deg / 1deg
    bool shift = event->modifiers() & Qt::ShiftModifier;

    switch(event->key())
    {
    case Qt::Key_Left:
        if(shift) ui->spb_rx->setValue(ui->spb_rx->value() - ang_step);
        else ui->spb_tx->setValue(ui->spb_tx->value() - lin_step);
        return true;
    case Qt::Key_Right:
        if(shift) ui->spb_rx->setValue(ui->spb_rx->value() + ang_step);
        else ui->spb_tx->setValue(ui->spb_tx->value() + lin_step);
        return true;
    case Qt::Key_Up:
        if(shift) ui->spb_ry->setValue(ui->spb_ry->value() + ang_step);
        else ui->spb_ty->setValue(ui->spb_ty->value() + lin_step);
        return true;
    case Qt::Key_Down:
        if(shift) ui->spb_ry->setValue(ui->spb_ry->value() - ang_step);
        else ui->spb_ty->setValue(ui->spb_ty->value() - lin_step);
        return true;
    case Qt::Key_PageUp:
        ui->spb_tz->setValue(ui->spb_tz->value() + lin_step);
        return true;
    case Qt::Key_PageDown:
        ui->spb_tz->setValue(ui->spb_tz->value() - lin_step);
        return true;
    case Qt::Key_BracketLeft:
        ui->spb_rz->setValue(ui->spb_rz->value() - ang_step);
        return true;
    case Qt::Key_BracketRight:
        ui->spb_rz->setValue(ui->spb_rz->value() + ang_step);
        return true;
    case Qt::Key_Plus:
    case Qt::Key_Equal:
        nudge_fine = false;
        printf(COLOR_WHITE "[NUDGE] step: 10mm / 1deg\n" COLOR_WHITE);
        return true;
    case Qt::Key_Minus:
        nudge_fine = true;
        printf(COLOR_WHITE "[NUDGE] step: 1mm / 0.1deg\n" COLOR_WHITE);
        return true;
    default:
        return false;
    }
}

void MainWindow::keyPressEvent(QKeyEvent* event)
{
    if(!handle_nudge_key(event))
    {
        QMainWindow::keyPressEvent(event);
    }
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event)
{
    if(watched == ui->qvtkWidget && event->type() == QEvent::KeyPress)
    {
        if(handle_nudge_key(static_cast<QKeyEvent*>(event)))
        {
            return true; // 소비: VTK 인터랙터로 전달하지 않음
        }
    }
    if(watched == ui->qvtkWidget && event->type() == QEvent::Resize)
    {
        reposition_reflect_overlays();
    }
    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::reposition_reflect_overlays()
{
    const int MARGIN = 4;
    int vw = ui->qvtkWidget->width();
    int legend_x = vw - ui->lb_pattern_legend->width() - MARGIN;
    ui->lb_pattern_legend->move(legend_x, MARGIN);
    int gauge_x = legend_x - ui->lb_level_gauge->width() - MARGIN;
    ui->lb_level_gauge->move(gauge_x, MARGIN);
}

void MainWindow::setup_vtk()
{
    QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
    vtkObject::GlobalWarningDisplayOff();

    vtkNew<vtkGenericOpenGLRenderWindow> renderWindow;
    vtkNew<vtkRenderer> renderer;
    renderWindow->AddRenderer(renderer);
    viewer.reset(new pcl::visualization::PCLVisualizer(renderer, renderWindow, "viewer", false));

    ui->qvtkWidget->setRenderWindow(viewer->getRenderWindow());
    viewer->setupInteractor(ui->qvtkWidget->interactor(), ui->qvtkWidget->renderWindow());
    viewer->resetCamera();
}

void MainWindow::Init_plot()
{
    const auto& lidar_type_str = config.get_lidar_type();

    for(int i =0; i < lidar_type_str.size(); ++i)
    {
        std::string name1(lidar_type_str[i] + "_" + std::to_string(i));
        viewer->addCoordinateSystem(0.1, name1);
        viewer->updateCoordinateSystemPose(name1, Eigen::Affine3f(config.get_lidar_calib_tf(i).cast<float>()));

        ui->cb_sensor->addItem(QString(name1.data()));
    }

    const auto& cam_name = config.get_cam_type();

    for(int i =0; i < config.get_cam_sensor_num(); ++i)
    {
        std::string name1(cam_name[i] + "_" + std::to_string(i));
        viewer->addCoordinateSystem(0.1, name1);
        viewer->updateCoordinateSystemPose(name1, Eigen::Affine3f(config.get_cam_calib_tf(i).cast<float>()));

        ui->cb_sensor->addItem(QString(name1.data()));
    }

//    Eigen::Matrix4d tf_robot_to_bumper = config.get_tf_robot_to_front_bumper();
//    Eigen::Matrix4d tf_bumper_to_marker = config.get_tf_front_bumper_to_marker();
//    auto pose_robot_to_marker = TF_to_ZYX(tf_robot_to_bumper * tf_bumper_to_marker);

//    double marker_x = 0.01;
//    double marker_y = config.get_charuco_squares_length() * config.get_charuco_squares_column();
//    double marker_z = config.get_charuco_squares_length() * config.get_charuco_squares_row();

//    viewer->addCube(pose_robot_to_marker[0], pose_robot_to_marker[0] + marker_x,
//            pose_robot_to_marker[1] - marker_y, pose_robot_to_marker[1],
//            pose_robot_to_marker[2], pose_robot_to_marker[2] + marker_z,
//            0.5, 0.5, 0.8, "charuco");

    ui->cb_sensor->addItem(QString("ALL"));
    viewer->addCoordinateSystem(0.5, "O", 0);

    ui->qvtkWidget->renderWindow()->Render();
}

void MainWindow::tf_select()
{
    if(!config.is_load())
    {
        return;
    }

    disconnect(ui->spb_tx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    disconnect(ui->spb_ty, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    disconnect(ui->spb_tz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    disconnect(ui->spb_rx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    disconnect(ui->spb_ry, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    disconnect(ui->spb_rz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));


    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list.size() < 2)
    {
        // "ALL" 등 개별 센서가 아닌 항목: list[1] 접근 시 OOB 크래시 방지
        printf(COLOR_WHITE "[MAIN] current sensor : %s (no per-sensor TF)\n" COLOR_WHITE, list[0].toStdString().c_str());

        // 위에서 이미 disconnect했으므로 여기서 재연결 안 하면 키보드 넛지가 스핀박스 값만
        // 바꾸고 config에는 반영되지 않는 소리없는 무동작이 됨 (tf_change는 대상 불명이면 무시만 함)
        connect(ui->spb_tx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_ty, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_tz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_rx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_ry, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_rz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        return;
    }

    printf(COLOR_WHITE "[MAIN] current sensor : %s , index : %d\n" COLOR_WHITE, list[0].toStdString().c_str(), list[1].toInt());

    if(list[0] == "sick" || list[0] == "livox")
    {
        int idx = list[1].toInt();

        Eigen::Vector6d offset = TF_to_ZYX(config.get_lidar_tf_offset(idx));

        ui->spb_tx->setValue(offset[0]);
        ui->spb_ty->setValue(offset[1]);
        ui->spb_tz->setValue(offset[2]);
        ui->spb_rx->setValue(offset[3]*R2D);
        ui->spb_ry->setValue(offset[4]*R2D);
        ui->spb_rz->setValue(offset[5]*R2D);

        connect(ui->spb_tx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_ty, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_tz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_rx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_ry, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_rz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    }
    else if(list[0] == "orbbec" || list[0] == "oak-d")
    {
        int idx = list[1].toInt();

        Eigen::Vector6d offset = TF_to_ZYX(config.get_cam_tf_offset(idx));

        ui->spb_tx->setValue(offset[0]);
        ui->spb_ty->setValue(offset[1]);
        ui->spb_tz->setValue(offset[2]);
        ui->spb_rx->setValue(offset[3]*R2D);
        ui->spb_ry->setValue(offset[4]*R2D);
        ui->spb_rz->setValue(offset[5]*R2D);

        connect(ui->spb_tx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_ty, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_tz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_rx, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_ry, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
        connect(ui->spb_rz, SIGNAL(valueChanged(double)), this, SLOT(tf_change()));
    }
    else
    {
        printf("[MAIN] false tf select, ignore command\n" COLOR_WHITE);
    }
}

void MainWindow::tf_change()
{
    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "sick" || list[0] == "livox")
    {
        int idx = list[1].toInt();

        double tx = ui->spb_tx->value();
        double ty = ui->spb_ty->value();
        double tz = ui->spb_tz->value();
        double rx = ui->spb_rx->value() * D2R;
        double ry = ui->spb_ry->value() * D2R;
        double rz = ui->spb_rz->value() * D2R;

        Eigen::Matrix4d offset = ZYX_to_TF(tx, ty, tz, rx, ry, rz);

        if(idx < config.get_lidar_sensor_num())
        {
            config.set_lidar_tf_offset(idx, offset);
            config.cal_lidar_calib_tf(idx);
        }
        // else if(idx == config.get_lidar_sensor_num() + 1)
        // {
        //     config.set_lidar_tf_offset_all(offset);
        //     config.cal_lidar_calib_tf_all();
        // }
    }
    else if(list[0] == "orbbec" || list[0] == "oak-d")
    {
        int idx = list[1].toInt();

        double tx = ui->spb_tx->value();
        double ty = ui->spb_ty->value();
        double tz = ui->spb_tz->value();
        double rx = ui->spb_rx->value() * D2R;
        double ry = ui->spb_ry->value() * D2R;
        double rz = ui->spb_rz->value() * D2R;

        Eigen::Matrix4d offset = ZYX_to_TF(tx, ty, tz, rx, ry, rz);

        if(idx < config.get_cam_sensor_num())
        {
            config.set_cam_tf_offset(idx, offset);
            config.cal_cam_calib_tf(idx);
        }
    }
    else
    {
        printf("[MAIN] false tf change, ignore command\n" COLOR_WHITE);
    }
}


void MainWindow::bt_capture()
{
    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "orbbec" || list[0] == "oak-d")
    {
        int cam_idx = list[1].toInt();

        QString save_path = QString(camera_capture_folder_path + "/%1").arg(cam_idx);
        QDir dir(save_path);

        if(!dir.exists())
        {
            dir.mkpath(".");
        }

        if(cur_img.img.empty())
        {
            // 첫 프레임 전 캡처 → imwrite가 cv::Exception throw → Qt 슬롯 탈출로 abort
            printf(COLOR_YELLOW "[MAIN] no camera image to capture yet\n" COLOR_WHITE);
            return;
        }

        double t = cur_img.t;

        long long t_ms = static_cast<long long>(t * 1000);
        int m_part = static_cast<int>(((t_ms / 1000) / 60) % 1000);
        int sec_part = static_cast<int>((t_ms / 1000) % 60);
        int ms_part = static_cast<int>(t_ms % 1000);

        // 제로패딩 없으면 1s234ms와 12s34ms가 같은 이름 → 캡처 이미지 소리없이 덮어씀
        QString timestamp = QString("%1_%2%3").arg(m_part)
                .arg(sec_part, 2, 10, QChar('0'))
                .arg(ms_part, 3, 10, QChar('0'));
        QString file = QString("%1/%2_%3.png").arg(save_path).arg(cam_idx).arg(timestamp);
        bool saved = cv::imwrite(file.toStdString(), cur_img.img.clone());

        if(saved)
        {
            if(cam_idx >= 0 && cam_idx < (int)capture_count.size())
            {
                ++capture_count[cam_idx];
            }
            printf(COLOR_WHITE "save image : %s\n" COLOR_WHITE, timestamp.toStdString().c_str());
        }
        else
        {
            printf(COLOR_RED "[MAIN] failed to save image : %s\n" COLOR_WHITE, file.toStdString().c_str());
        }
    }
    else
    {
        printf(COLOR_YELLOW "[MAIN] false capture selection, change combo-box and retry\n" COLOR_WHITE);
    }
}

void MainWindow::bt_intrinsic_calibration()
{
    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "orbbec" || list[0] == "oak-d")
    {
        printf(COLOR_WHITE "Starting calibration using captured images...\n" COLOR_WHITE);

        int cam_idx = list[1].toInt();

        QString save_path = QString(camera_capture_folder_path + "/%1").arg(cam_idx);
        QDir dir(save_path);

        QStringList name_filters;
        name_filters << "*.png";
        QStringList file_list = dir.entryList(name_filters, QDir::Files);

        std::vector<cv::Mat> img_vec;
        QStringList valid_files; // img_vec와 1:1 (per-view 오차 → 파일명 매핑)
        img_vec.reserve(file_list.size());

        for(int i =0; i < file_list.size(); ++i)
        {
            QString file = save_path + "/" + file_list[i];
            cv::Mat img = cv::imread(file.toStdString(), cv::IMREAD_COLOR);

            if(img.empty())
            {
                printf(COLOR_YELLOW "%d img is empty\n" COLOR_WHITE, i);
                continue;
            }
            img_vec.push_back(img.clone());
            valid_files << file_list[i];
        }

        CAM_INTRINSIC intrinsic;
        double rep_err = 0.;
        std::vector<std::pair<int,double>> per_view;
        if(charuco.camera_calibration(img_vec, cam_idx, intrinsic, rep_err, &per_view))
        {
            // reprojection error = intrinsic 정확성 지표 (README 요구사항)
            // 경험칙: < 0.5px 우수, < 1.0px 사용 가능, 그 이상은 재캡처 권장
            printf(COLOR_GREEN "Calibration success, reprojection error: %.3f px (%d images)\n" COLOR_WHITE,
                   rep_err, (int)img_vec.size());
            config.set_orbbec_intrinsic(cam_idx, intrinsic);

            // pass/fail 임계값: config.json thresholds.THRESHOLD_INTRINSIC_REPROJ_PX (기본 1.0px)
            double accept_px = config.get_threshold_intrinsic_reproj_px();
            double good_px = accept_px * 0.5;

            // 뷰별 오차: 임계값 초과 뷰는 삭제 후 재캘리브 권장 (MATLAB Camera Calibrator 관행)
            QString bad_views;
            for(const auto& [vi, ve] : per_view)
            {
                QString fname = vi < valid_files.size() ? valid_files[vi] : QString::number(vi);
                printf(COLOR_WHITE "  view %s : %.3f px\n" COLOR_WHITE, fname.toStdString().c_str(), ve);
                if(ve > accept_px)
                {
                    bad_views += QString("\n  %1 : %2 px").arg(fname).arg(ve, 0, 'f', 2);
                }
            }
            if(!bad_views.isEmpty())
            {
                bad_views = QString("\n\nviews > %1 px (delete & recalibrate):").arg(accept_px, 0, 'f', 2) + bad_views;
            }

            QString grade = rep_err < good_px ? QString("GOOD (< %1 px)").arg(good_px, 0, 'f', 2)
                          : rep_err < accept_px ? QString("ACCEPTABLE (< %1 px)").arg(accept_px, 0, 'f', 2)
                                          : "POOR - recapture images (angle/distance variety)";
            QMessageBox::information(this, "Intrinsic calibration",
                QString("cam %1 reprojection error: %2 px\n%3%4")
                    .arg(cam_idx).arg(rep_err, 0, 'f', 3).arg(grade).arg(bad_views));
        }
        else
        {
            printf(COLOR_YELLOW "Calibration Fail\n" COLOR_WHITE);
        }
    }
    else
    {
        printf(COLOR_YELLOW "[MAIN] false capture selection, change combo-box and retry\n" COLOR_WHITE);
    }
}


void MainWindow::bt_reload_config()
{
    config.load_config();
}

void MainWindow::bt_save()
{
    config.save_config();
    check_repeatability();
}

// G3: Save 1회 = 캘리브 측정 1회로 보고, 직전 측정과의 차이로 절차 재현성을 판정.
// 절차 A-6(로봇을 지그에서 뺐다 다시 정치 → 재캘리브)의 수동 비교를 자동화.
// 판정 대상은 절차의 신뢰도이지 캘리브 값 자체가 아님 — 두 독립 측정이 일치해야 지그/절차가 믿을 만함
// (Censi의 "독립 서브셋 일치로 검증" 관행과 같은 취지).
void MainWindow::check_repeatability()
{
    const int n = config.get_lidar_sensor_num();
    // reload로 라이다 수가 늘면 그냥 return 하던 코드는 아무 설명 없이 판정이 사라짐 → 확장
    if((int)repeat_snapshot.size() < n)
    {
        repeat_snapshot.resize(n, Eigen::Matrix4d::Identity());
    }
    if((int)has_snapshot.size() < n)
    {
        has_snapshot.resize(n, false);
    }

    ++repeat_run_no;

    const double yaw_tol = config.get_threshold_repeat_yaw_deg();
    const double trans_tol_mm = config.get_threshold_repeat_trans_mm();

    QString report;
    bool any_prev = false;
    bool all_pass = true;

    // 감사 로그: config.json 옆에 append (현장 절차 추적성 — 레퍼런스 툴 공통 관행)
    QString log_path = QFileInfo(config.get_config_path()).absolutePath() + "/calib_log.csv";
    bool new_file = !QFileInfo::exists(log_path);
    QFile log_file(log_path);
    bool log_ok = log_file.open(QIODevice::Append | QIODevice::Text);
    QTextStream log(&log_file);
    if(log_ok && new_file)
    {
        log << "timestamp,run,lidar,tx_m,ty_m,tz_m,rx_deg,ry_deg,rz_deg,d_yaw_deg,d_trans_mm,verdict\n";
    }

    for(int idx = 0; idx < n; ++idx)
    {
        Eigen::Matrix4d cur = config.get_lidar_tf_offset(idx);
        Eigen::Vector6d v = TF_to_ZYX(cur);

        double d_yaw = 0., d_trans_mm = 0.;
        QString verdict = "FIRST";

        if(has_snapshot[idx])
        {
            any_prev = true;
            // 두 측정의 상대 강체변환으로 비교 (오일러 성분 차분은 각도 랩/짐벌에서 오판)
            Sophus::SE3d prev = Sophus::SE3d::fitToSE3(repeat_snapshot[idx]);
            Sophus::SE3d now = Sophus::SE3d::fitToSE3(cur);
            Sophus::SE3d delta = prev.inverse() * now;

            d_yaw = delta.so3().log().norm() * R2D;   // 회전각 크기
            d_trans_mm = delta.translation().norm() * 1e3;

            bool pass = (d_yaw <= yaw_tol) && (d_trans_mm <= trans_tol_mm);
            all_pass &= pass;
            verdict = pass ? "PASS" : "FAIL";

            report += QString("lidar %1: d_yaw %2 deg, d_trans %3 mm  [%4]\n")
                    .arg(idx).arg(d_yaw, 0, 'f', 3).arg(d_trans_mm, 0, 'f', 1).arg(verdict);
        }
        else
        {
            report += QString("lidar %1: first measurement recorded\n").arg(idx);
        }

        if(log_ok)
        {
            log << get_time_str() << "," << repeat_run_no << "," << idx << ","
                << QString::number(v[0], 'f', 6) << "," << QString::number(v[1], 'f', 6) << ","
                << QString::number(v[2], 'f', 6) << ","
                << QString::number(v[3]*R2D, 'f', 4) << "," << QString::number(v[4]*R2D, 'f', 4) << ","
                << QString::number(v[5]*R2D, 'f', 4) << ","
                << QString::number(d_yaw, 'f', 4) << "," << QString::number(d_trans_mm, 'f', 2) << ","
                << verdict << "\n";
        }

        repeat_snapshot[idx] = cur;
        has_snapshot[idx] = true;
    }

    if(log_ok)
    {
        log_file.close();
    }

    printf(COLOR_WHITE "[REPEAT] run %d\n%s" COLOR_WHITE, repeat_run_no, report.toStdString().c_str());

    last_repeat_verdict = any_prev ? (all_pass ? "PASS" : "FAIL") : "FIRST";

    if(any_prev)
    {
        QString head = all_pass
                ? QString("PASS — 두 측정이 공차 내에서 일치 (yaw <= %1 deg, trans <= %2 mm)")
                  .arg(yaw_tol, 0, 'f', 2).arg(trans_tol_mm, 0, 'f', 1)
                : QString("FAIL — 재현성 공차 초과. 지그 유격 / 기준 벽 상태 / 수렴 미완을 점검하세요.");
        QMessageBox::information(this, QString("Repeatability (run %1)").arg(repeat_run_no),
                                 head + "\n\n" + report + "\nlog: " + log_path);
    }
}

// 캘리브 결과 리포트(JSON) 내보내기 — 공장 검수(FAT/SAT) 산출물용 (사용자 요청, 08-19).
// 레벨 판정: 현재 검출된 틸트 신호 존이 전부 CENTER면 PASS, 하나라도 위/아래면 FAIL,
// 검출이 없으면 N/A. 종합 판정: 레벨 PASS + 반복성 PASS일 때만 PASS,
// 어느 하나 FAIL이면 FAIL, 나머지는 INCOMPLETE(미수행 항목 명시).
void MainWindow::bt_save_report()
{
    QJsonObject root;
    root["timestamp"] = get_time_str();
    root["robot_model"] = QString::fromStdString(config.get_robot_model());

    QJsonArray lidars;
    const auto& ips = config.get_lidar_ip();
    for(int idx = 0; idx < config.get_lidar_sensor_num(); ++idx)
    {
        QJsonObject l;
        l["index"] = idx;
        if(idx < (int)ips.size()) l["ip"] = QString::fromStdString(ips[idx]);
        Eigen::Vector6d off = TF_to_ZYX(config.get_lidar_tf_offset(idx));
        Eigen::Vector6d cal = TF_to_ZYX(config.get_lidar_calib_tf(idx));
        l["tf_offset"] = QString("%1,%2,%3,%4,%5,%6")
                .arg(off[0],0,'f',6).arg(off[1],0,'f',6).arg(off[2],0,'f',6)
                .arg(off[3]*R2D,0,'f',4).arg(off[4]*R2D,0,'f',4).arg(off[5]*R2D,0,'f',4);
        l["calib_tf"] = QString("%1,%2,%3,%4,%5,%6")
                .arg(cal[0],0,'f',6).arg(cal[1],0,'f',6).arg(cal[2],0,'f',6)
                .arg(cal[3]*R2D,0,'f',4).arg(cal[4]*R2D,0,'f',4).arg(cal[5]*R2D,0,'f',4);
        lidars.append(l);
    }
    root["lidars"] = lidars;

    // 레벨(reflect) 판정 — REFERENCE/UNKNOWN은 틸트 신호가 아니라 제외
    int n_tilt = 0, n_center = 0;
    QJsonArray hits_json;
    for(const auto& h : last_reflect_hits)
    {
        QJsonObject hj;
        hj["zone"] = reflect_panel::zone_guidance(h.zone);
        hj["bearing_deg"] = QString::number(h.bearing_deg, 'f', 1);
        hj["distance_m"] = QString::number(h.range_m, 'f', 2);
        hits_json.append(hj);
        switch(h.zone)
        {
        case reflect_panel::Zone::CENTER: ++n_tilt; ++n_center; break;
        case reflect_panel::Zone::ABOVE:
        case reflect_panel::Zone::BELOW:
        case reflect_panel::Zone::FAR_ABOVE:
        case reflect_panel::Zone::FAR_BELOW: ++n_tilt; break;
        default: break;
        }
    }
    root["reflect_hits"] = hits_json;
    QString level_verdict = (n_tilt == 0) ? "N/A" : (n_center == n_tilt ? "PASS" : "FAIL");
    root["level_verdict"] = level_verdict;
    root["repeat_verdict"] = last_repeat_verdict;

    QString overall;
    if(level_verdict == "FAIL" || last_repeat_verdict == "FAIL") overall = "FAIL";
    else if(level_verdict == "PASS" && last_repeat_verdict == "PASS") overall = "PASS";
    else overall = "INCOMPLETE";
    root["overall_verdict"] = overall;

    QString path = QFileInfo(config.get_config_path()).absolutePath()
            + QString("/report_%1.json").arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss"));
    QFile f(path);
    if(!f.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        QMessageBox::warning(this, "save_report", "리포트 파일 열기 실패: " + path);
        return;
    }
    f.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    f.close();

    QMessageBox::information(this, "save_report",
        QString("종합 판정: %1\n(level: %2, repeatability: %3)\n\n저장 위치: %4")
            .arg(overall, level_verdict, last_repeat_verdict, path));
}

// 현재 선택된 sick 라이다의 반사 스캔(원시 점) 스냅샷을 CSV로 저장 — 실거리(5m) 실험에서
// 위치별 원시 데이터를 남겨두면 임계값이 안 맞아도 지그 재방문 없이 사후 분석 가능
// (SOPAS ET 데이터 레코더에 해당, 사용자 요청 08-19)
void MainWindow::bt_scan_save()
{
    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");
    if(list.size() < 2 || list[0] != "sick")
    {
        QMessageBox::warning(this, "scan_save", "sick 라이다를 콤보박스에서 선택 후 사용하세요.");
        return;
    }
    int idx = list[1].toInt();

    RAW_PT_XYZR scan = lidar.get_cur_reflect_scan(idx);
    if(scan.pt.empty())
    {
        QMessageBox::warning(this, "scan_save", "스캔 데이터가 없습니다 (라이다 연결 확인).");
        return;
    }

    QString path = QFileInfo(config.get_config_path()).absolutePath()
            + QString("/scan_%1_sick%2.csv")
              .arg(QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss")).arg(idx);
    QFile f(path);
    if(!f.open(QIODevice::WriteOnly | QIODevice::Text))
    {
        QMessageBox::warning(this, "scan_save", "파일 열기 실패: " + path);
        return;
    }
    QTextStream out(&f);
    out << "x_m,y_m,intensity\n";
    for(const auto& p : scan.pt)
    {
        out << QString::number(p.x, 'f', 4) << "," << QString::number(p.y, 'f', 4) << ","
            << QString::number(p.intensity, 'f', 3) << "\n";
    }
    f.close();

    QMessageBox::information(this, "scan_save",
        QString("%1 점 저장 완료\n%2").arg(scan.pt.size()).arg(path));
}

void MainWindow::bt_set_tf()
{
    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "sick" || list[0] == "livox")
    {
        int idx = list[1].toInt();

        double tx = ui->spb_tx->value();
        double ty = ui->spb_ty->value();
        double tz = ui->spb_tz->value();
        double rx = ui->spb_rx->value() * D2R;
        double ry = ui->spb_ry->value() * D2R;
        double rz = ui->spb_rz->value() * D2R;

        Eigen::Matrix4d new_offset = ZYX_to_TF(tx, ty, tz, rx, ry, rz);

        config.set_lidar_tf_offset(idx, new_offset);
    }
    else if(list[0] == "orbbec" || list[0] == "oak-d")
    {
        int idx = list[1].toInt();

        double tx = ui->spb_tx->value();
        double ty = ui->spb_ty->value();
        double tz = ui->spb_tz->value();
        double rx = ui->spb_rx->value() * D2R;
        double ry = ui->spb_ry->value() * D2R;
        double rz = ui->spb_rz->value() * D2R;

        Eigen::Matrix4d new_offset = ZYX_to_TF(tx, ty, tz, rx, ry, rz);

        config.set_cam_tf_offset(idx, new_offset);
    }
    else
    {
        printf("[MAIN] false tf change, ignore command\n" COLOR_WHITE);
    }
}

// G2: 공유 맵(SLAMNAV2 cloud.csv) 로드
void MainWindow::bt_load_map()
{
    QString start_dir = QDir::homePath() + "/maps";
    if(!QDir(start_dir).exists())
    {
        start_dir = QDir::homePath();
    }

    QString path = QFileDialog::getOpenFileName(this, "Load shared map (cloud.csv)", start_dir,
                                                "map cloud (cloud.csv *.csv);;all files (*)");
    if(path.isEmpty())
    {
        return;
    }

    if(auto_calib.load_shared_map(path))
    {
        // 새 맵 = 이전 맵 기준 상태 전부 무효 (seed 재입력 필요, 표본은 로더가 비움)
        map_drawn = false;
        map_seed_set = false;
        QMessageBox::information(this, "Load map",
            QString("loaded %1 points\n%2").arg(auto_calib.get_shared_map_size()).arg(path));
    }
    else
    {
        QMessageBox::warning(this, "Load map", "failed to load: " + path);
    }
}

// G2 4방위 절차: 방위별 정합 포즈를 채집하고, 3개 이상 모이면
// common-mode 병진오차 e를 최소제곱 복원해 적용 여부를 묻는다.
// (제자리 회전이 전제 — 로봇이 방위 전환 중 이동하면 residual로 드러남)
void MainWindow::bt_pose_capture()
{
    if(!ui->ckb_map_check->isChecked())
    {
        QMessageBox::warning(this, "4pose", "map_check를 먼저 켜서 정합이 수렴한 뒤 채집하세요.");
        return;
    }

    QString reason;
    if(!auto_calib.capture_map_pose(reason))
    {
        QMessageBox::warning(this, "4pose", reason);
        return;
    }

    int n = auto_calib.get_captured_pose_count();
    printf(COLOR_WHITE "[MAP] captured pose %d\n" COLOR_WHITE, n);

    Eigen::Vector2d e, t_r;
    double resid = 0.;
    double cond_no = 0.;
    if(!auto_calib.solve_common_mode_translation(e, t_r, resid, cond_no))
    {
        QMessageBox::information(this, "4pose",
            QString("%1 pose(s) captured.\n\n제자리에서 로봇을 회전시켜(권장 0/90/180/270도) "
                    "방위마다 채집하세요. 3개 이상 + 방위차 30도 이상이면 자동 계산됩니다.").arg(n));
        return;
    }

    double e_mm = e.norm() * 1e3;
    QString msg = QString(
        "captured %1 poses\n\n"
        "common-mode 병진오차 e = (%2, %3) mm, |e| = %4 mm\n"
        "정지 위치 t_r = (%5, %6)\n"
        "모델 잔차 = %7 mm  %8\n"
        "조건수 = %9  %10\n\n"
        "이 값을 전 라이다에 보정 적용할까요?\n"
        "(yaw 성분은 맵만으로 분리 불가 — 지그/코너 캘리브가 담당)")
        .arg(n)
        .arg(e.x()*1e3, 0, 'f', 1).arg(e.y()*1e3, 0, 'f', 1).arg(e_mm, 0, 'f', 1)
        .arg(t_r.x(), 0, 'f', 3).arg(t_r.y(), 0, 'f', 3)
        .arg(resid*1e3, 0, 'f', 1)
        .arg(resid > 0.02 ? "[WARN: 로봇이 방위 전환 중 이동했을 수 있음]" : "[OK]")
        .arg(cond_no, 0, 'f', 2)
        .arg(cond_no > 3.0 ? "[WARN: 방위가 몰려 잡음이 증폭됨 — 0/90/180/270 권장]" : "[OK]");

    if(QMessageBox::question(this, "4pose result", msg,
                             QMessageBox::Yes | QMessageBox::No) == QMessageBox::Yes)
    {
        auto_calib.apply_common_mode_translation(e);
        auto_calib.clear_captured_poses();
        QMessageBox::information(this, "4pose",
            "적용 완료. 검증하려면 다시 4방위 채집해 |e|가 줄었는지 확인하세요.\n"
            "확정하려면 save를 누르세요(반복재현성 판정 포함).");
    }
}

// 뷰 컨트롤: 로봇 원점(0,0,0) 기준. Top=바로 위에서 내려다봄, Center=로봇을 대각선에서
// 바라보는 기본 구도로 초점 이동, Reset=PCL 기본 자동맞춤(전체 씬 프레이밍)으로 복귀.
void MainWindow::bt_view_top()
{
    viewer->setCameraPosition(0, 0, 10,  0, 0, 0,  1, 0, 0);
    ui->qvtkWidget->renderWindow()->Render();
}

void MainWindow::bt_view_center()
{
    viewer->setCameraPosition(-4, -4, 3,  0, 0, 0,  0, 0, 1);
    ui->qvtkWidget->renderWindow()->Render();
}

void MainWindow::bt_view_reset()
{
    viewer->resetCamera();
    ui->qvtkWidget->renderWindow()->Render();
}

// find_reflector: 최근 reflect_panel_check()가 검출한 히트를 순서대로 순환하며 그 위치를 바라봄
void MainWindow::bt_find_reflector()
{
    if(last_reflect_hits.empty())
    {
        printf(COLOR_YELLOW "[FIND] no reflect target detected yet\n" COLOR_WHITE);
        return;
    }

    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");
    if(list.size() < 2 || list[0] != "sick")
    {
        return;
    }
    int idx = list[1].toInt();
    Eigen::Matrix4d cur_tf = config.get_lidar_calib_tf(idx);

    reflect_cycle_idx = reflect_cycle_idx % (int)last_reflect_hits.size();
    const auto& h = last_reflect_hits[reflect_cycle_idx];

    Eigen::Vector2d centroid_2d = Eigen::Vector2d::Zero();
    for(const auto& pt2d : h.points) centroid_2d += pt2d;
    if(!h.points.empty()) centroid_2d /= (double)h.points.size();

    Eigen::Vector3d centroid_local(centroid_2d.x(), centroid_2d.y(), 0.0);
    Eigen::Vector3d centroid_world = cur_tf.block(0,0,3,3) * centroid_local + cur_tf.block(0,3,3,1);
    // 화면에 표시된 마커와 동일한 Z 오프셋을 카메라 초점에도 적용 (마커 위치와 정확히 일치시킴)
    centroid_world.z() += zone_z_offset(h.zone);

    // 반사판을 로봇 쪽에서 살짝 물러난 지점(2m)에서, 약간 높은 각도로 내려다보며 바라봄
    Eigen::Vector3d dir = centroid_world.normalized();
    Eigen::Vector3d cam_pos = centroid_world - dir * 2.0 + Eigen::Vector3d(0, 0, 1.0);
    viewer->setCameraPosition(cam_pos.x(), cam_pos.y(), cam_pos.z(),
                              centroid_world.x(), centroid_world.y(), centroid_world.z(),
                              0, 0, 1);
    ui->qvtkWidget->renderWindow()->Render();

    printf(COLOR_WHITE "[FIND] target %d/%d - bearing %.1fdeg range %.2fm\n" COLOR_WHITE,
           reflect_cycle_idx + 1, (int)last_reflect_hits.size(), h.bearing_deg, h.range_m);

    ++reflect_cycle_idx;
}

// G2: map_check 체크 시 seed 포즈를 1회 입력받고 scan-to-map 검증 루프 구동
void MainWindow::map_check()
{
    if(!ui->ckb_map_check->isChecked())
    {
        auto_calib.stop_map_check();
        auto_calib.clear_captured_poses();   // 세션 종료 시 표본 초기화
        map_seed_set = false;
        return;
    }

    if(!auto_calib.has_shared_map())
    {
        printf(COLOR_YELLOW "[MAIN] load a map first (load_map)\n" COLOR_WHITE);
        ui->ckb_map_check->setChecked(false);
        QMessageBox::warning(this, "map_check", "Load a shared map first (load_map).");
        return;
    }

    // 최초 활성화 시에만 seed 요청 (이후 루프가 직전 해를 트래킹)
    if(!map_seed_set)
    {
        bool ok = false;
        QString text = QInputDialog::getText(this, "Seed pose",
            "로봇의 맵 상 대략 위치 \"x, y, yaw_deg\" (정지 상태 기준)",
            QLineEdit::Normal, "0, 0, 0", &ok);
        if(!ok)
        {
            ui->ckb_map_check->setChecked(false);
            return;
        }

        QStringList tok = text.split(",");
        if(tok.size() != 3)
        {
            QMessageBox::warning(this, "Seed pose", "형식이 잘못됐습니다: x, y, yaw_deg");
            ui->ckb_map_check->setChecked(false);
            return;
        }

        Eigen::Vector3d seed(tok[0].trimmed().toDouble(),
                             tok[1].trimmed().toDouble(),
                             tok[2].trimmed().toDouble() * D2R);
        auto_calib.set_map_seed_pose(seed);
        map_seed_set = true;
        map_drawn = false;
    }

    auto_calib.run_map_check();
}

// 맵 점군을 로봇 프레임으로 역변환해 라이브 스캔과 같은 좌표계에서 겹쳐 보이게 함
// (정합이 맞으면 회색 맵 위에 컬러 스캔이 정확히 포개짐 = 눈검사)
void MainWindow::plot_map_pts()
{
    std::string name("shared_map");

    if(!ui->ckb_map_check->isChecked())
    {
        if(viewer->contains(name))
        {
            viewer->removePointCloud(name);
        }
        map_drawn = false;
        return;
    }

    Eigen::Vector3d pose;
    if(!auto_calib.try_get_map_pose(pose))
    {
        return;
    }

    // 포즈가 유의하게 바뀔 때만 재업로드 (56k 점 매 tick 업로드 방지)
    if(map_drawn)
    {
        double d_xy = (pose.head<2>() - last_map_draw_pose.head<2>()).norm();
        double d_yaw = std::abs(std::atan2(std::sin(pose.z() - last_map_draw_pose.z()),
                                           std::cos(pose.z() - last_map_draw_pose.z())));
        if(d_xy < 0.001 && d_yaw < 0.0005)
        {
            return;
        }
    }

    std::vector<Eigen::Vector2d> map_pts;
    if(!auto_calib.try_get_shared_map(map_pts))
    {
        return;
    }

    // 맵→로봇: p_robot = R(-yaw) * (p_map - t)
    const double c = std::cos(-pose.z());
    const double s = std::sin(-pose.z());

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    cloud->reserve(map_pts.size());
    for(const auto& m : map_pts)
    {
        double dx = m.x() - pose.x();
        double dy = m.y() - pose.y();
        cloud->emplace_back((float)(c * dx - s * dy), (float)(s * dx + c * dy), 0.0f, 130, 130, 130);
    }

    if(!viewer->updatePointCloud(cloud, name))
    {
        viewer->addPointCloud(cloud, name);
    }
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, name);

    last_map_draw_pose = pose;
    map_drawn = true;
}

// 상태 텍스트 줄별 색상 — 존 마커 태그를 zone_color와 같은 색으로 칠해 글을 안 읽어도
// 훑어보기로 상태 파악 가능하게(사용자 요청, 08-19). 태그 검사 순서 주의: [FAR ABOVE]가
// [ABOVE]보다 먼저 와야 함(부분 문자열).
static QString colorize_info_html(const QString& plain)
{
    static const std::vector<std::pair<QString, QString>> tag_colors = {
        {"[FAR ABOVE]", "#4A96FF"},
        {"[FAR BELOW]", "#FF4A4A"},
        {"[ABOVE]",     "#00DCDC"},
        {"[BELOW]",     "#FFA030"},
        {"[OK]",        "#30E030"},
        {"[REF]",       "#C8C8C8"},
        {"[?]",         "#909090"},
    };

    QStringList out;
    for(const QString& line : plain.split('\n'))
    {
        QString esc = line.toHtmlEscaped();
        // 리치텍스트는 연속 공백을 접으므로 들여쓰기 유지용 치환
        int lead = 0;
        while(lead < esc.size() && esc[lead] == ' ') ++lead;
        esc = QString("&nbsp;").repeated(lead) + esc.mid(lead);

        QString color = "white";
        for(const auto& tc : tag_colors)
        {
            if(line.contains(tc.first)) { color = tc.second; break; }
        }
        out << QString("<span style=\"color:%1;\">%2</span>").arg(color, esc);
    }
    return out.join("<br>");
}

void MainWindow::plot_text()
{
    QString info = lidar.get_lidar_info_str();

    QString calib_status = auto_calib.get_status_str();
    if(!calib_status.isEmpty())
    {
        info += "\n" + calib_status;
    }

    if(!marker_status.isEmpty())
    {
        info += "\n" + marker_status;
    }

    if(!reflect_status.isEmpty())
    {
        info += "\n" + reflect_status;
    }

    ui->lb_info->setTextFormat(Qt::RichText);
    ui->lb_info->setText(colorize_info_html(info));
    ui->lb_info->setStyleSheet(QString("color: white; font-size: %1pt;").arg(ui->spb_font_size->value()));

    // 카메라 센서 선택 시 좌측 상단 영상(lb_screen, 0~331px)과 겹치지 않게 오른쪽으로 비킴
    QString sensor_kind = ui->cb_sensor->currentText().split("_")[0];
    bool cam_selected = (sensor_kind == "orbbec" || sensor_kind == "oak-d");
    ui->lb_info->move(cam_selected ? 340 : 4, 0);
}

void MainWindow::plot_img()
{    
    auto& img_que = cam.get_color_que();
    TIME_IMG img;

    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "orbbec" || list[0] == "oak-d")
    {
        int cam_idx = list[1].toInt();

        if(img_que[cam_idx].try_pop(img))
        {
            while (img_que[cam_idx].try_pop(img));
            cur_img = img;

            Eigen::Matrix4d cTm;


            if(ui->ckb_charuco->isChecked())
            {
                std::vector<cv::Point2f> corners;
                if(charuco.detect(img.img, cam_idx, cTm, &corners))
                {
                    std::cout << "[MainWindow] Camera to Marker\n" << cTm << std::endl;
                }

                if(!corners.empty() && cam_idx >= 0 && cam_idx < (int)corner_heatmap.size())
                {
                    for(const auto& c : corners)
                    {
                        int gx = std::clamp((int)(c.x / img.img.cols * HEATMAP_GRID_W), 0, HEATMAP_GRID_W - 1);
                        int gy = std::clamp((int)(c.y / img.img.rows * HEATMAP_GRID_H), 0, HEATMAP_GRID_H - 1);
                        corner_heatmap[cam_idx][gy * HEATMAP_GRID_W + gx]++;
                    }
                }

                draw_coverage_heatmap(img.img, cam_idx);
            }

            if(ui->ckb_lidar_overlay->isChecked())
            {
                overlay_lidar_pts(img.img, cam_idx);
            }

            ui->lb_screen->setPixmap(QPixmap::fromImage(mat_to_qimage_cpy(img.img.clone())));
            ui->lb_screen->setScaledContents(true);
            ui->lb_screen->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
        }
    }
}

void MainWindow::plot_coor()
{
    const auto& lidar_name = config.get_lidar_type();
    for(int idx = 0; idx < config.get_lidar_sensor_num(); ++idx)
    {
        config.cal_lidar_calib_tf(idx);
        viewer->updateCoordinateSystemPose(std::string(lidar_name[idx] + "_" + std::to_string(idx))
                                           , Eigen::Affine3f(config.get_lidar_calib_tf(idx).cast<float>()));
    }

    const auto& cam_name = config.get_cam_type();
    for(int idx = 0; idx < config.get_cam_sensor_num(); ++idx)
    {
        config.cal_cam_calib_tf(idx);
        viewer->updateCoordinateSystemPose(std::string(cam_name[idx] + "_" + std::to_string(idx))
                                           , Eigen::Affine3f(config.get_cam_calib_tf(idx).cast<float>()));
    }
}

void MainWindow::plot_pts()
{
    plot_lidar_pts();
    plot_line_pts();
    plot_cam_pts();
    plot_model_pts();
    plot_map_pts();
}

void MainWindow::plot_lidar_pts()
{
    tbb::concurrent_queue<std::vector<RAW_PT_XYZR>>& cur_que = lidar.get_cc_sync_scan();
    const auto& lidar_name = config.get_lidar_type();

    if(ui->ckb_plotpts->isChecked())
    {
        std::vector<RAW_PT_XYZR> cur_cloud;
        if(!cur_que.try_pop(cur_cloud))
        {
            return;
        }

        for(int idx = 0; idx < cur_cloud.size(); ++idx)
        {
            std::string name(lidar_name[idx] + "_cloud_" + std::to_string(idx));

            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
            cloud->reserve(cur_cloud[idx].pt.size());

            Eigen::Matrix4d cur_tf = config.get_lidar_calib_tf(idx);
            auto& pt_color = config.get_lidar_point_cloud_color();

            for(int p = 0; p < cur_cloud[idx].pt.size(); ++p)
            {
                Eigen::Vector3d pt_point(cur_cloud[idx].pt[p].x, cur_cloud[idx].pt[p].y, cur_cloud[idx].pt[p].z);
                auto cur_point = cur_tf.block(0,0,3,3)*pt_point + cur_tf.block(0,3,3,1);
                cloud->emplace_back((float)cur_point(0,0), (float)cur_point(1,0), (float)cur_point(2,0), pt_color[idx][0], pt_color[idx][1], pt_color[idx][2]);
            }

            if(!viewer->updatePointCloud(cloud, name))
            {
                viewer->addPointCloud(cloud, name);
            }
            viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, name);
        }
    }
    else
    {
        cur_que.clear();
        for(int idx = 0; idx < config.get_lidar_sensor_num(); ++idx)
        {
            std::string name(lidar_name[idx] + "_cloud_" + std::to_string(idx));
            if(viewer->contains(name))
            {
                viewer->removePointCloud(name);
            }
        }
    }
}

void MainWindow::plot_line_pts()
{
    if(!ui->ckb_plotpts->isChecked())
    {
        return;
    }

    std::vector<Eigen::Vector2d> cur_cloud = auto_calib.get_line_pts();
    std::string name("line_pts");

    if(cur_cloud.empty())
    {
        if(viewer->contains(name))
        {
            viewer->removePointCloud(name);
        }
        return;
    }

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    cloud->reserve(cur_cloud.size());

    for(int p = 0; p < cur_cloud.size(); ++p)
    {
        cloud->emplace_back((float)cur_cloud[p][0], (float)cur_cloud[p][1], 0.0f, 200, 200, 50);
    }

    if(!viewer->updatePointCloud(cloud, name))
    {
        viewer->addPointCloud(cloud, name);
    }
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, name);
}

void MainWindow::plot_cam_pts()
{
    std::vector<tbb::concurrent_queue<RAW_PT_XYZR>>& cam_vec = cam.get_depth_que();
    const auto& cam_name = config.get_cam_type();

    if(ui->ckb_cam_pts->isChecked())
    {
        RAW_PT_XYZR cur_cloud;
        for(int idx = 0; idx < (int)cam_vec.size(); ++idx)
        {
            if(!cam_vec[idx].try_pop(cur_cloud))
            {
                // return이면 한 캠이 비어있을 때 나머지 캠 갱신까지 건너뜀
                continue;
            }

            std::string name(cam_name[idx] + "_cloud_" + std::to_string(idx));
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
            cloud->reserve(cur_cloud.pt.size());

            Eigen::Matrix4d cur_tf = config.get_cam_calib_tf(idx);

            for(int p = 0; p < cur_cloud.pt.size(); ++p)
            {
                Eigen::Vector3d pt_point(cur_cloud.pt[p].x, cur_cloud.pt[p].y, cur_cloud.pt[p].z);
                std::uint8_t pt_color = static_cast<std::uint8_t>(std::clamp(50, 10, 255));
                auto cur_point = cur_tf.block(0,0,3,3)*pt_point + cur_tf.block(0,3,3,1);
                cloud->emplace_back((float)cur_point(0,0), (float)cur_point(1,0), (float)cur_point(2,0), pt_color, 255, 255);
            }

            if(!viewer->updatePointCloud(cloud, name))
            {
                viewer->addPointCloud(cloud, name);
            }
            viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, name);
        }
    }
    else
    {
        for(auto& que : cam_vec)
        {
            que.clear();
        }
        for(int idx = 0; idx < config.get_cam_sensor_num(); ++idx)
        {
            std::string name(cam_name[idx] + "_cloud_" + std::to_string(idx));
            if(viewer->contains(name))
            {
                viewer->removePointCloud(name);
            }
        }
    }
}

void MainWindow::plot_model_pts()
{
    if(ui->ckb_model_pts->isChecked())
    {
        std::string name("cloud_model");
        std::vector<Eigen::Vector3d> pts;
        auto actor = viewer->getCloudActorMap();

        if(actor->find(name) == actor->end() && auto_calib.try_get_model(pts))
        {
            printf(COLOR_WHITE "[Main] model load\n");

            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
            cloud->reserve(pts.size());

            std::uint8_t color[3] = {0, 0, 255};
            for(const auto& p : pts)
            {
                cloud->emplace_back(p[0], p[1], p[2], color[0], color[1], color[2]);
            }
            if(!viewer->updatePointCloud(cloud, name))
            {
                viewer->addPointCloud(cloud, name);
            }
            viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, name);
        }

        std::string robot_name("robot_model");
        pcl::PointCloud<pcl::PointXYZ>::Ptr robot_pts;

        if(actor->find(robot_name) == actor->end() && auto_calib.try_get_robot(robot_pts))
        {
            printf(COLOR_WHITE "[Main] robot load\n");

            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
            cloud->reserve(robot_pts->size());

            std::uint8_t color[3] = {0, 100, 100};
            for(const auto& p : *robot_pts)
            {
                cloud->emplace_back(p.x, p.y, p.z, color[0], color[1], color[2]);
            }
            if(!viewer->updatePointCloud(cloud, robot_name))
            {
                viewer->addPointCloud(cloud, robot_name);
            }
            viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, robot_name);
        }
    }
    else
    {
        std::string name("cloud_model");
        if(viewer->contains(name))
        {
            viewer->removePointCloud(name);
        }

        std::string name2("robot_model");
        if(viewer->contains(name2))
        {
            viewer->removePointCloud(name2);
        }
    }
}

// 라이다 포인트를 카메라 영상에 투영 (깊이 turbo 컬러맵)
// lidar-cam extrinsic의 표준 눈검사: 물체 경계에서의 어긋남이 3D 뷰보다 훨씬 잘 보임
void MainWindow::overlay_lidar_pts(cv::Mat& img, int cam_idx)
{
    CAM_INTRINSIC intr;
    if(!cam.try_get_intrinsic(cam_idx, intr))
    {
        return;
    }

    // extrinsic은 depth 클라우드 ICP로 캘리브된 값을 rgb 투영에 그대로 사용
    // (depth↔rgb 베이스라인 수 mm 오차는 눈검사 용도에서 허용)
    Eigen::Matrix4d T_cam_inv = config.get_cam_calib_tf(cam_idx).inverse();

    cv::Matx33d cm(intr.fx, 0, intr.cx,
                   0, intr.fy, intr.cy,
                   0, 0, 1);
    cv::Mat dc = (cv::Mat_<double>(8, 1) << intr.k1, intr.k2, intr.p1, intr.p2,
                                            intr.k3, intr.k4, intr.k5, intr.k6);

    static const cv::Mat turbo = []() {
        cv::Mat in(1, 256, CV_8UC1), out;
        for(int i = 0; i < 256; ++i) in.at<uchar>(0, i) = (uchar)i;
        cv::applyColorMap(in, out, cv::COLORMAP_TURBO);
        return out;
    }();

    const double z_near = 0.3;
    const double z_far = 5.0;

    // 왜곡 반경다항식 r_d(r) = r(1 + k1 r² + k2 r⁴ + k3 r⁶)은 r_peak 이후 접혀(fold),
    // FOV 밖 점이 영상 안으로 되돌아옴. 단조구간 상한 r_peak² 을 1회 산출해 게이트.
    // D(s) = d/dr[r·radial]/... = 1 + 3k1 s + 5k2 s² + 7k3 s³ (s=r²)의 첫 양근.
    double r_max_sq = std::tan(70.0 * D2R); r_max_sq *= r_max_sq; // 단조 렌즈 기본 상한
    {
        const double a1 = 3*intr.k1, a2 = 5*intr.k2, a3 = 7*intr.k3;
        for(double s = 0.0; s <= r_max_sq; s += 0.005)
        {
            if(1.0 + a1*s + a2*s*s + a3*s*s*s <= 0.0) { r_max_sq = s; break; }
        }
    }

    for(int lidar_idx = 0; lidar_idx < config.get_lidar_sensor_num(); ++lidar_idx)
    {
        RAW_PT_XYZR scan = lidar.get_cur_scan(lidar_idx);
        if(scan.pt.empty())
        {
            continue;
        }

        Eigen::Matrix4d T = T_cam_inv * config.get_lidar_calib_tf(lidar_idx); // lidar -> cam(optical)
        Eigen::Matrix3d R = T.block<3,3>(0,0);
        Eigen::Vector3d t = T.block<3,1>(0,3);

        std::vector<cv::Point3f> obj;
        obj.reserve(scan.pt.size());
        for(const auto& p : scan.pt)
        {
            Eigen::Vector3d P = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
            if(P.z() < z_near) // 카메라 뒤 / 초근접 제외
            {
                continue;
            }
            // 왜곡 단조구간(r_peak) 밖 점은 잘못된 픽셀로 접히므로 제외
            double a = P.x() / P.z();
            double b = P.y() / P.z();
            if(a*a + b*b > r_max_sq)
            {
                continue;
            }
            obj.emplace_back((float)P.x(), (float)P.y(), (float)P.z());
        }
        if(obj.empty())
        {
            continue;
        }

        std::vector<cv::Point2f> uv;
        cv::projectPoints(obj, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cm, dc, uv);

        for(size_t i = 0; i < uv.size(); ++i)
        {
            int u = (int)std::round(uv[i].x);
            int v = (int)std::round(uv[i].y);
            if(u < 0 || u >= img.cols || v < 0 || v >= img.rows)
            {
                continue;
            }
            double ratio = std::clamp(((double)obj[i].z - z_near) / (z_far - z_near), 0.0, 1.0);
            cv::Vec3b bgr = turbo.at<cv::Vec3b>(0, (int)(255.0 * ratio));
            cv::circle(img, cv::Point(u, v), 2, cv::Scalar(bgr[0], bgr[1], bgr[2]), -1);
        }
    }
}

// ChArUco 코너 검출 위치를 그리드에 누적해 반투명 커버리지 오버레이로 표시
// (mrcal/PhotonVision식 가이드 캡처: 인트린식 품질은 캡처 다양성이 좌우)
void MainWindow::draw_coverage_heatmap(cv::Mat& img, int cam_idx)
{
    if(cam_idx < 0 || cam_idx >= (int)corner_heatmap.size())
    {
        return;
    }

    auto& grid = corner_heatmap[cam_idx];
    int max_cnt = *std::max_element(grid.begin(), grid.end());

    if(max_cnt > 0)
    {
        const int cell_w = img.cols / HEATMAP_GRID_W;
        const int cell_h = img.rows / HEATMAP_GRID_H;
        const int covered_thresh = 5; // 이 칸이 "충분히 커버됨"으로 간주하는 코너 검출 누적수

        cv::Mat overlay = img.clone();
        for(int gy = 0; gy < HEATMAP_GRID_H; ++gy)
        {
            for(int gx = 0; gx < HEATMAP_GRID_W; ++gx)
            {
                int cnt = grid[gy * HEATMAP_GRID_W + gx];
                if(cnt == 0)
                {
                    continue;
                }
                double ratio = std::min(1.0, (double)cnt / covered_thresh);
                cv::Scalar color(0, 255.0 * ratio, 255.0 * (1.0 - ratio)); // 빨강(미흡)->초록(충분), BGR
                cv::rectangle(overlay, cv::Rect(gx * cell_w, gy * cell_h, cell_w, cell_h), color, -1);
            }
        }
        // 검출 순간 그려지는 마커/코너/축 오버레이(가독성용 눈검사)를 너무 가리지 않도록 옅게
        cv::addWeighted(overlay, 0.15, img, 0.85, 0, img);

        for(int gx = 1; gx < HEATMAP_GRID_W; ++gx)
        {
            cv::line(img, cv::Point(gx * cell_w, 0), cv::Point(gx * cell_w, img.rows), cv::Scalar(90, 90, 90), 1);
        }
        for(int gy = 1; gy < HEATMAP_GRID_H; ++gy)
        {
            cv::line(img, cv::Point(0, gy * cell_h), cv::Point(img.cols, gy * cell_h), cv::Scalar(90, 90, 90), 1);
        }
    }

    // 캡처 카운터는 히트맵 누적과 무관 (재시작 후 첫 검출 전에도 이전 세션 캡처 수를 보여줘야 함)
    int captured = (cam_idx >= 0 && cam_idx < (int)capture_count.size()) ? capture_count[cam_idx] : 0;
    cv::putText(img, cv::format("captured views: %d", captured), cv::Point(10, img.rows - 10),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
}

void MainWindow::cam_calib()
{
    if(!ui->ckb_marker_calib->isChecked())
    {
        marker_status.clear();
        return;
    }

    // marker 서보와 lidar-cam ICP 서보는 같은 cam offset을 RMW → 동시 활성 시 오프셋 쟁탈
    if(ui->ckb_cam_caliration->isChecked())
    {
        marker_status = "[MARKER] disable cam_calib(ICP) first (offset conflict)";
        return;
    }

    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list.size() < 2 || (list[0] != "orbbec" && list[0] != "oak-d"))
    {
        marker_status = "[MARKER] select a camera in the combo box";
        return;
    }

    int cam_idx = list[1].toInt();

    // 선택 카메라의 새 프레임에만 서보: stale/타카메라 프레임으로 오프셋을 몰아가는 것 방지
    TIME_IMG img = cur_img;
    if(img.img.empty() || img.cam_idx != cam_idx)
    {
        marker_status = "[MARKER] waiting for selected camera frame";
        return;
    }
    if(img.t == last_marker_t)
    {
        return; // 새 프레임 아님 → 이전 상태 유지
    }
    last_marker_t = img.t;

    Eigen::Matrix4d tf_robot_to_bumper = config.get_tf_robot_to_front_bumper();
    Eigen::Matrix4d tf_bumper_to_marker = config.get_tf_front_bumper_to_marker();
    Eigen::Matrix4d tf_robot_to_cam = config.get_cam_origin_tf(cam_idx);
    Eigen::Matrix4d tf_cam_to_marker;
    if(!charuco.detect(img.img, cam_idx, tf_cam_to_marker))
    {
        marker_status = "[MARKER] no charuco marker detected";
        return;
    }

    Eigen::Matrix4d tf_robot_to_cam_offset = config.get_cam_tf_offset(cam_idx);

    Eigen::Matrix4d T_obs = tf_cam_to_marker;
    Eigen::Matrix4d T_expected = tf_robot_to_bumper * tf_bumper_to_marker;
    Eigen::Matrix4d rTc_expected = T_expected * T_obs.inverse();
    Eigen::Matrix4d delta = tf_robot_to_cam.inverse() * rTc_expected;

    Sophus::SE3d se3_offset = Sophus::SE3d::fitToSE3(tf_robot_to_cam_offset);
    Sophus::SE3d se3_delta = Sophus::SE3d::fitToSE3(delta);
    Sophus::SE3d error = se3_offset.inverse() * se3_delta;

    double rate = 0.1;
    Eigen::Matrix<double, 6, 1> xi = error.log();
    xi *= rate;

    Sophus::SE3d step = Sophus::SE3d::exp(xi);
    se3_offset = se3_offset * step;
    tf_robot_to_cam_offset = se3_offset.matrix();
    config.set_cam_tf_offset(cam_idx, tf_robot_to_cam_offset);

    // Sophus SE3 log = [translation, rotation]: head가 병진, tail이 회전
    double rot_err_deg = xi.tail<3>().norm() * 180.0 / M_PI / rate;
    double trans_err = xi.head<3>().norm() / rate;
    double total_err = rot_err_deg + trans_err;

    printf(COLOR_GREEN "[CALIB] rotation err(deg): %.3f, trans err(m): %.3f, total err: %.3f\n" COLOR_WHITE,
           rot_err_deg, trans_err, total_err);

    marker_status = QString::asprintf("[MARKER] rot err: %.3f deg, trans err: %.3f m", rot_err_deg, trans_err);
}

void MainWindow::lidar_cam_calib()
{
    if(!ui->ckb_cam_caliration->isChecked())
    {
        auto_calib.stop_lidar_cam_calib();
        return;
    }

    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "orbbec" || list[0] == "oak-d")
    {
        int cam_idx = list[1].toInt();
        // Use first LiDAR for LiDAR-Camera calibration
        auto_calib.run_lidar_cam_calib(0, cam_idx);
    }
}

void MainWindow::lidar_align()
{
    bool align_on = ui->ckb_lidar_align->isChecked();
    bool corner_on = ui->ckb_corner_calib->isChecked();

    if(!align_on && !corner_on)
    {
        auto_calib.stop_align();
        return;
    }

    // corner 체크 시 코너 모드(yaw+병진, 벽-only의 상위집합)로 동작
    auto_calib.set_corner_mode(corner_on);

    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "sick")
    {
        auto_calib.run_align();
    }
    else
    {
        printf(COLOR_YELLOW "[MAIN] false ckb selection, change combo-box and retry\n" COLOR_WHITE);
    }
}

void MainWindow::lidar_matching()
{
    if(!ui->ckb_lidar_matching->isChecked())
    {
        auto_calib.stop_matching();
        return;
    }

    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");

    if(list[0] == "sick" && ui->ckb_lidar_matching->isChecked())
    {
        auto_calib.run_matching(list[1].toInt());
    }
    else
    {
        printf(COLOR_YELLOW "[MAIN] false ckb selection, change combo-box and retry\n" COLOR_WHITE);
    }
}

// 존별 하이라이트 색상 — 글씨를 안 읽어도 위치를 바로 알 수 있게. CENTER=녹색(정상)을
// 기준으로 위(ABOVE/FAR_ABOVE)는 청/시안, 아래(BELOW/FAR_BELOW)는 주황/빨강으로 대비.
static void zone_color(reflect_panel::Zone z, int& r, int& g, int& b)
{
    switch(z)
    {
    case reflect_panel::Zone::CENTER:    r = 0;   g = 220; b = 0;   break;
    case reflect_panel::Zone::ABOVE:     r = 0;   g = 220; b = 220; break; // 시안 — 약간 위
    case reflect_panel::Zone::FAR_ABOVE: r = 0;   g = 100; b = 255; break; // 파랑 — 많이 위
    case reflect_panel::Zone::BELOW:     r = 255; g = 150; b = 0;   break; // 주황 — 약간 아래
    case reflect_panel::Zone::FAR_BELOW: r = 255; g = 0;   b = 0;   break; // 빨강 — 많이 아래
    case reflect_panel::Zone::REFERENCE: r = 220; g = 220; b = 220; break; // 회백 — 자가진단용, 틸트 신호 아님
    default:                              r = 130; g = 130; b = 130; break; // UNKNOWN — 회색
    }
}

// 마커/라벨/연결선 표시 전용 Z축 오프셋 — 2D 라이다는 실제 높이를 측정 못 하지만, 어느 구간이
// 검출됐는지는 이미 아니까 그 상대 높이감을 화면에서 눈으로도 바로 보이게 흉내낸다.
// 원시 라이다 포인트(흰 점)에는 적용하지 않음 — 실측값을 왜곡하지 않기 위함.
static double zone_z_offset(reflect_panel::Zone z)
{
    switch(z)
    {
    case reflect_panel::Zone::FAR_ABOVE: return 0.5;
    case reflect_panel::Zone::ABOVE:     return 0.25;
    case reflect_panel::Zone::CENTER:    return 0.0;
    case reflect_panel::Zone::BELOW:     return -0.25;
    case reflect_panel::Zone::FAR_BELOW: return -0.5;
    default:                              return 0.0; // REFERENCE/UNKNOWN — 틸트 신호 아님, 기준선 유지
    }
}

// reflect_panel_check()가 매 프레임 그리는 원형 마커 이름 규칙. 프레임마다 개수가 달라지므로
// 항상 이 상한까지 지우고 다시 그린다 (removeShape는 없는 id를 줘도 안전하게 무시함).
static const int MAX_REFLECT_MARKERS = 32;
static const int REFLECT_ARC_SEGS = 12; // 링크 간 각도 호의 분할 선분 수

static void clear_reflect_markers(boost::shared_ptr<pcl::visualization::PCLVisualizer>& viewer)
{
    for(int i = 0; i < MAX_REFLECT_MARKERS; ++i)
    {
        viewer->removeShape("reflect_marker_" + std::to_string(i));
        viewer->removeShape("reflect_link_" + std::to_string(i));
        viewer->removeText3D("reflect_label_" + std::to_string(i));
        viewer->removeText3D("reflect_link_dist_" + std::to_string(i));
        viewer->removeText3D("reflect_link_angle_" + std::to_string(i));
        for(int s = 0; s < REFLECT_ARC_SEGS; ++s)
        {
            viewer->removeShape("reflect_link_arc_" + std::to_string(i) + "_" + std::to_string(s));
        }
    }
    viewer->removeShape("reflect_lidar_status");
    viewer->removeShape("reflect_pitch_arrow");
    viewer->removeShape("reflect_roll_arrow");
    viewer->removeShape("reflect_tilt_plane");
}

// 반사테이프 패널 기반 라이다 roll/pitch 레벨링 (reflect_panel.h 참조).
// 5m 거리의 패널(센터 200mm/하단 20mm x6/상단 10mm x11 반사테이프)을 정면·좌·우에
// 세워두고, 현재 선택된 라이다가 어느 폭의 구간에 맞았는지로 "위/아래로 기울이세요"를 안내.
void MainWindow::reflect_panel_check()
{
    const std::string reflect_cloud_name = "reflect_panel_cloud";

    if(!ui->ckb_reflect_panel->isChecked())
    {
        reflect_status.clear();
        if(viewer->contains(reflect_cloud_name)) viewer->removePointCloud(reflect_cloud_name);
        clear_reflect_markers(viewer);
        return;
    }

    QString current_text = ui->cb_sensor->currentText();
    QStringList list = current_text.split("_");
    if(list.size() < 2 || list[0] != "sick")
    {
        reflect_status = "[REFLECT] select a sick lidar in the combo box";
        if(viewer->contains(reflect_cloud_name)) viewer->removePointCloud(reflect_cloud_name);
        clear_reflect_markers(viewer);
        return;
    }
    int idx = list[1].toInt();

    RAW_PT_XYZR scan = lidar.get_cur_reflect_scan(idx);
    if(scan.pt.empty())
    {
        reflect_status = "[REFLECT] waiting for scan...";
        if(viewer->contains(reflect_cloud_name)) viewer->removePointCloud(reflect_cloud_name);
        clear_reflect_markers(viewer);
        return;
    }

    reflect_panel::Params prm;
    prm.intensity_threshold = config.get_reflect_intensity_threshold();
    prm.cluster_gap_m = config.get_reflect_cluster_gap_m();
    prm.min_points = config.get_reflect_min_points();
    prm.max_width_ratio = config.get_reflect_max_width_ratio();
    prm.max_gap_ratio = config.get_reflect_max_gap_ratio();
    prm.center_width_m = config.get_reflect_center_width_m();
    prm.below_width_m = config.get_reflect_below_width_m();
    prm.below_count = config.get_reflect_below_count();
    prm.below_gap_m = config.get_reflect_below_gap_m();
    prm.above_width_m = config.get_reflect_above_width_m();
    prm.above_count = config.get_reflect_above_count();
    prm.above_gap_m = config.get_reflect_above_gap_m();
    prm.group_gap_m = config.get_reflect_group_gap_m();
    prm.reference_width_m = config.get_reflect_reference_width_m();
    prm.reference_healthy_min = config.get_reflect_reference_healthy_min();
    prm.far_above_width_m = config.get_reflect_far_above_width_m();
    prm.far_below_count = config.get_reflect_far_below_count();
    prm.far_below_width_m = config.get_reflect_far_below_width_m();

    auto hits = reflect_panel::detect(scan, prm);

    // 클러스터 경계에서의 프레임간 hit 개수 흔들림(검출 노이즈)이 그대로 lb_info 줄수 변화로
    // 번져 깜빡여 보이는 것을 완화: 개수가 "줄어드는" 프레임만 짧게(0.4s) 보류하고 이전 표시를
    // 그대로 유지한다. 늘어나거나 그대로면 지연 없이 즉시 반영 — 새 검출을 숨기지 않기 위함.
    double now_t = get_time();
    if((int)hits.size() < reflect_hits_prev_count && (now_t - reflect_last_shrink_hold_t) < 0.4)
    {
        return;
    }
    reflect_hits_prev_count = (int)hits.size();
    reflect_last_shrink_hold_t = now_t;

    if(hits.empty())
    {
        reflect_status = "[REFLECT] no reflective target found (check intensity threshold / panel range)";
        if(viewer->contains(reflect_cloud_name)) viewer->removePointCloud(reflect_cloud_name);
        clear_reflect_markers(viewer);
        return;
    }

    // 다조각 존 sticky (4.5m 실증, 08-20): 다조각 세트(ABOVE/BELOW/FAR_BELOW)의 조각들이
    // 빔 스팟 폭 확장/점 소실로 병합되면 단일 조각으로 보여 CENTER(가짜 level!)나
    // FAR_ABOVE로 오인됨. 병합은 흔하지만 그 역(진짜 단일판이 규격 폭+간격의 세트로
    // 쪼개짐)은 사실상 불가능 → 같은 bearing(±5도)에서 최근 3s 내 다조각으로 확인된
    // 존이 있으면, 단일조각 판정(CENTER/FAR_ABOVE/UNKNOWN)을 그 존으로 유지.
    {
        // 창을 너무 길게 잡으면 진짜 존 전환(라이다를 실제로 기울일 때)이 그만큼 늦게
        // 보이므로 2s로 제한 — 병합/소실 노이즈는 프레임 단위(50ms)라 충분히 덮고도 남음.
        const double STICKY_S = 2.0;
        const double STICKY_BEARING_DEG = 5.0;
        recent_multi.erase(
            std::remove_if(recent_multi.begin(), recent_multi.end(),
                           [&](const RecentMulti& e){ return now_t - e.t > STICKY_S; }),
            recent_multi.end());

        auto is_multi_zone = [](reflect_panel::Zone z)
        {
            return z == reflect_panel::Zone::ABOVE || z == reflect_panel::Zone::BELOW
                || z == reflect_panel::Zone::FAR_BELOW;
        };

        for(auto& h : hits)
        {
            RecentMulti* entry = nullptr;
            for(auto& e : recent_multi)
            {
                if(std::abs(e.bearing_deg - h.bearing_deg) <= STICKY_BEARING_DEG)
                {
                    entry = &e;
                    break;
                }
            }

            if(h.piece_count >= 2 && is_multi_zone(h.zone)
               && (entry == nullptr || h.piece_count >= entry->piece_count))
            {
                // 같거나 더 많은 조각으로 관측 — 가장 잘 분해된 상태가 가장 신뢰할 수 있는 판정
                if(entry) *entry = {h.bearing_deg, h.zone, h.piece_count, now_t};
                else recent_multi.push_back({h.bearing_deg, h.zone, h.piece_count, now_t});
            }
            else if(entry != nullptr && h.piece_count < entry->piece_count)
            {
                // 기억된 최대 조각수보다 적게 잡힘 = 병합/소실 의심 — 존 유지.
                // 시각은 갱신하지 않음: 진짜 존 전환(빔이 다른 구간으로 이동)이면 완전
                // 분해 관측이 더는 안 오므로 2s 후 기억이 만료되고 새 존이 정상 표시됨.
                h.zone = entry->zone;
            }
        }
    }

    // 읽기 편하도록 CENTER(정상)를 제일 먼저 — 그 다음 약한 틀어짐(ABOVE/BELOW), 심한 틀어짐
    // (FAR_ABOVE/FAR_BELOW), 자가진단(REFERENCE), 마지막 노이즈(UNKNOWN) 순
    auto zone_rank = [](reflect_panel::Zone z) -> int
    {
        switch(z)
        {
        case reflect_panel::Zone::CENTER:    return 0;
        case reflect_panel::Zone::ABOVE:     return 1;
        case reflect_panel::Zone::BELOW:     return 2;
        case reflect_panel::Zone::FAR_ABOVE: return 3;
        case reflect_panel::Zone::FAR_BELOW: return 4;
        case reflect_panel::Zone::REFERENCE: return 5;
        default:                              return 6;
        }
    };
    std::stable_sort(hits.begin(), hits.end(), [&](const reflect_panel::PanelHit& a, const reflect_panel::PanelHit& b)
    {
        return zone_rank(a.zone) < zone_rank(b.zone);
    });

    // 존별 개수 요약 — 3D 뷰에서 점 하나하나 세는 대신 한 줄로 몇 개가 검출됐는지 바로 확인
    // (reference는 roll/pitch 신호가 아니라 자가진단용이라 요약 카운트에서는 제외)
    int n_center = 0, n_above = 0, n_below = 0, n_far_above = 0, n_far_below = 0, n_reference = 0, n_unknown = 0;
    for(const auto& h : hits)
    {
        switch(h.zone)
        {
        case reflect_panel::Zone::CENTER:    n_center++;    break;
        case reflect_panel::Zone::ABOVE:     n_above++;     break;
        case reflect_panel::Zone::BELOW:     n_below++;     break;
        case reflect_panel::Zone::FAR_ABOVE: n_far_above++; break;
        case reflect_panel::Zone::FAR_BELOW: n_far_below++; break;
        case reflect_panel::Zone::REFERENCE: n_reference++; break;
        default:                              n_unknown++;   break;
        }
    }

    QString msg = QString("[REFLECT] detected: %1  (center:%2 above:%3 below:%4 far_above:%5 far_below:%6 unknown:%7)")
            .arg(hits.size()).arg(n_center).arg(n_above).arg(n_below).arg(n_far_above).arg(n_far_below).arg(n_unknown);
    int hit_id = 0;
    for(const auto& h : hits)
    {
        ++hit_id;
        bool is_set_hit = (h.width_m <= 0.0); // 합쳐진 플레이트(그룹) hit은 width_m이 항상 0 — 존과 무관하게 판별
        QString width_str = is_set_hit ? QString("set x%1").arg(h.piece_count) : QString("%1mm").arg(h.width_m * 1e3, 0, 'f', 1);
        msg += QString("\n  #%1 %2 - bearing %3deg distance %4m width %5 (%6 pts)")
                .arg(hit_id)
                .arg(reflect_panel::zone_guidance(h.zone))
                .arg(h.bearing_deg, 0, 'f', 1)
                .arg(h.range_m, 0, 'f', 2)
                .arg(width_str)
                .arg(h.num_pts);

        // 진단 수치(rms/sr/조각 평균)는 현장 작업자에겐 소음이라 debug_info 체크 시에만 표시
        // (사용자 확인, 08-19). rms/sr: 직선 이탈 정도 — 크면 테이프 기울어짐/노이즈 의심.
        if(ui->ckb_debug_info->isChecked())
        {
            msg += QString(" rms=%1mm sr=%2")
                    .arg(h.rms_m * 1e3, 0, 'f', 1)
                    .arg(h.straight_ratio, 0, 'f', 3);
            // 묶인 조각(ABOVE/BELOW 후보)이 왜 매칭 실패했는지(폭 vs 간격) 바로 보이게
            if(h.piece_count > 1)
            {
                msg += QString("\n      avg piece %1mm, avg gap(center-center) %2mm")
                        .arg(h.avg_piece_width_m * 1e3, 0, 'f', 1)
                        .arg(h.avg_piece_gap_m * 1e3, 0, 'f', 1);
            }
        }

        // 자가진단: 기준 패치 실측 반사율이 건전 최소치보다 낮으면 경고
        if(h.zone == reflect_panel::Zone::REFERENCE)
        {
            bool ok = h.avg_intensity >= prm.reference_healthy_min;
            msg += QString("\n  [REF] intensity=%1 (healthy >= %2) - %3")
                    .arg(h.avg_intensity, 0, 'f', 2)
                    .arg(prm.reference_healthy_min, 0, 'f', 2)
                    .arg(ok ? "OK" : "DEGRADED, check tape condition");
        }
    }

    // 2개 이상 검출됐을 때 서로 간 베어링 각도차 — 거리 정보 없이도 라이다가 직접 재는 각도라
    // 지그의 실제 배치 간격(예: 정면/좌/우 ~90도 간격)이 의도대로 됐는지 바로 확인 가능
    if(hits.size() >= 2)
    {
        std::vector<double> bearings;
        for(const auto& h : hits) bearings.push_back(h.bearing_deg);
        std::sort(bearings.begin(), bearings.end());

        QString angle_line = "[ANGLE] bearing gaps:";
        for(size_t i = 0; i + 1 < bearings.size(); ++i)
        {
            angle_line += QString(" %1deg").arg(bearings[i + 1] - bearings[i], 0, 'f', 1);
        }
        msg += "\n  " + angle_line;
    }

    reflect_status = msg;

    // 검출된 클러스터를 흰색으로 하이라이트 (raw lidar_pts와 동일 CALIB TF 적용)
    Eigen::Matrix4d cur_tf = config.get_lidar_calib_tf(idx);

    // reflect_smooth: 표시 전용 시간 평균 — 최근 5프레임의 점들을 각도빈(0.1도)별로 평균해
    // 가장자리 혼합픽셀 잔차(직선이 갈고리처럼 휘어 보이는 것)를 미용 처리. 검출/판정은
    // 위에서 이미 원본으로 끝났으므로 지연 영향 없음 (사용자 요청, 08-20).
    std::vector<Eigen::Vector2d> frame_pts;
    for(const auto& h : hits)
    {
        frame_pts.insert(frame_pts.end(), h.points.begin(), h.points.end());
    }
    reflect_pts_hist.push_back(frame_pts);
    while(reflect_pts_hist.size() > 5) reflect_pts_hist.pop_front();

    std::vector<Eigen::Vector2d> draw_pts;
    if(ui->ckb_reflect_smooth->isChecked())
    {
        std::map<int, std::pair<Eigen::Vector2d, int>> bins; // 각도빈 -> (합, 개수)
        for(const auto& frame : reflect_pts_hist)
        {
            for(const auto& p : frame)
            {
                int bin = (int)std::lround(std::atan2(p.y(), p.x()) * R2D / 0.1);
                auto it = bins.find(bin);
                if(it == bins.end())
                {
                    // Eigen::Vector2d는 기본 생성 시 미초기화(쓰레기값) — map[key] 방식으로
                    // 만들면 안 됨 (점이 엉뚱한 좌표로 날아가는 버그, 08-20 실기 발견)
                    bins.emplace(bin, std::make_pair(p, 1));
                }
                else
                {
                    it->second.first += p;
                    it->second.second += 1;
                }
            }
        }
        for(const auto& kv : bins)
        {
            draw_pts.push_back(kv.second.first / (double)kv.second.second);
        }
    }
    else
    {
        draw_pts = frame_pts;
    }

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    for(const auto& pt2d : draw_pts)
    {
        Eigen::Vector3d pt_point(pt2d.x(), pt2d.y(), 0.0);
        auto cur_point = cur_tf.block(0,0,3,3) * pt_point + cur_tf.block(0,3,3,1);
        cloud->emplace_back((float)cur_point(0,0), (float)cur_point(1,0), (float)cur_point(2,0), 255, 255, 255);
    }
    if(!viewer->updatePointCloud(cloud, reflect_cloud_name))
    {
        viewer->addPointCloud(cloud, reflect_cloud_name);
    }
    viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 6, reflect_cloud_name);

    // 존별 색상 원형 마커: 흰 점 위치를 글씨 없이도 한눈에(위=청/시안, 정상=녹색, 아래=주황/빨강)
    // + reflect_link 체크 시 라이다 원점 -> 각 반사판까지 같은 색으로 연결선 표시
    clear_reflect_markers(viewer);
    bool draw_marker = ui->ckb_reflect_marker->isChecked();
    bool draw_link = ui->ckb_reflect_link->isChecked();
    Eigen::Vector3d lidar_origin_world = cur_tf.block(0,3,3,1);
    std::vector<Eigen::Vector3d> tilt_pts; // 틸트 신호 존 마커 위치 — tilt_plane용
    std::vector<std::pair<double, Eigen::Vector3d>> link_dirs; // (bearing, 단위방향) — 링크 간 각도 표시용
    int marker_idx = 0;
    for(const auto& h : hits)
    {
        if(h.points.empty() || marker_idx >= MAX_REFLECT_MARKERS)
        {
            continue;
        }

        Eigen::Vector2d centroid_2d = Eigen::Vector2d::Zero();
        for(const auto& pt2d : h.points) centroid_2d += pt2d;
        centroid_2d /= (double)h.points.size();

        Eigen::Vector3d centroid_local(centroid_2d.x(), centroid_2d.y(), 0.0);
        Eigen::Vector3d centroid_world = cur_tf.block(0,0,3,3) * centroid_local + cur_tf.block(0,3,3,1);
        // 마커 전용 Z 오프셋: 실측 높이가 아니라 검출된 구간(zone)의 상대 위치를 시각적으로 표현
        centroid_world.z() += zone_z_offset(h.zone);

        int r, g, b;
        zone_color(h.zone, r, g, b);
        pcl::PointXYZ center((float)centroid_world.x(), (float)centroid_world.y(), (float)centroid_world.z());

        if(h.zone != reflect_panel::Zone::REFERENCE && h.zone != reflect_panel::Zone::UNKNOWN)
        {
            tilt_pts.push_back(centroid_world); // 존 상대높이가 적용된 위치 — tilt_plane 정점
        }

        // 마커 구/라벨이 실제 흰 반사점을 가려서 안 보이는 문제 — 체크박스로 껐다 켤 수 있게
        // (사용자 확인, 08-19). 연결선(reflect_link)은 점을 가리지 않으니 별도 토글 유지.
        if(draw_marker)
        {
            std::string name = "reflect_marker_" + std::to_string(marker_idx);
            viewer->addSphere(center, 0.06, r / 255.0, g / 255.0, b / 255.0, name);

            // 텍스트 목록의 #번호와 매칭되는 3D 라벨 — 어느 구슬이 몇 번인지 바로 확인
            std::string label_name = "reflect_label_" + std::to_string(marker_idx);
            pcl::PointXYZ label_pos((float)centroid_world.x(), (float)centroid_world.y(), (float)(centroid_world.z() + 0.12));
            viewer->addText3D("#" + std::to_string(marker_idx + 1), label_pos, 0.08, 1.0, 1.0, 1.0, label_name);
        }

        if(draw_link)
        {
            std::string link_name = "reflect_link_" + std::to_string(marker_idx);
            pcl::PointXYZ origin_pt((float)lidar_origin_world.x(), (float)lidar_origin_world.y(), (float)lidar_origin_world.z());
            viewer->addLine(origin_pt, center, r / 255.0, g / 255.0, b / 255.0, link_name);

            // 연결선 중간에 라이다 실측 거리 표기 — 선과 같은 존 색으로 어느 선의 거리인지 구분
            // (사용자 요청, 08-20). 살짝 위로 띄워 선과 안 겹치게.
            Eigen::Vector3d mid = (lidar_origin_world + centroid_world) * 0.5;
            pcl::PointXYZ dist_pos((float)mid.x(), (float)mid.y(), (float)(mid.z() + 0.06));
            std::string dist_name = "reflect_link_dist_" + std::to_string(marker_idx);
            QString dist_text = QString("%1m").arg(h.range_m, 0, 'f', 2);
            viewer->addText3D(dist_text.toStdString(), dist_pos, 0.07,
                              r / 255.0, g / 255.0, b / 255.0, dist_name);

            Eigen::Vector3d dir = centroid_world - lidar_origin_world;
            if(dir.norm() > 1e-6)
            {
                link_dirs.push_back({h.bearing_deg, dir.normalized()});
            }
        }
        ++marker_idx;
    }

    // 인접한 링크 직선 사이의 각도를 두 선의 이등분 방향에 표기 — 지그 배치 간격(예: 정면/
    // 좌/우 ~45도)이 의도대로 됐는지 3D 뷰에서 바로 확인 (사용자 요청, 08-20)
    if(draw_link && link_dirs.size() >= 2)
    {
        std::sort(link_dirs.begin(), link_dirs.end(),
                  [](const std::pair<double, Eigen::Vector3d>& a, const std::pair<double, Eigen::Vector3d>& b)
                  { return a.first < b.first; });
        for(size_t i = 1; i < link_dirs.size() && (int)i < MAX_REFLECT_MARKERS; ++i)
        {
            double ang = link_dirs[i].first - link_dirs[i-1].first;
            Eigen::Vector3d bis = link_dirs[i].second + link_dirs[i-1].second;
            if(bis.norm() < 1e-6) continue; // 정반대 방향(180도) — 이등분 불능
            Eigen::Vector3d pos = lidar_origin_world + bis.normalized() * 0.8;
            pcl::PointXYZ ang_pos((float)pos.x(), (float)pos.y(), (float)pos.z());
            QString ang_text = QString("%1deg").arg(ang, 0, 'f', 1);
            viewer->addText3D(ang_text.toStdString(), ang_pos, 0.07, 0.85, 0.85, 0.85,
                              "reflect_link_angle_" + std::to_string(i));

            // 어느 두 직선 사이의 각도인지 시각적으로 잇는 호 — 두 링크 방향을 구면 보간
            // (slerp)해 반경 0.65m(각도 텍스트 바로 안쪽)에 선분들로 그림 (사용자 요청, 08-20)
            const double ARC_R = 0.65;
            const Eigen::Vector3d& u = link_dirs[i-1].second;
            const Eigen::Vector3d& v = link_dirs[i].second;
            double omega = std::acos(std::clamp(u.dot(v), -1.0, 1.0));
            if(omega < 1e-6) continue;
            Eigen::Vector3d prev_pt = lidar_origin_world + u * ARC_R;
            for(int s = 1; s <= REFLECT_ARC_SEGS; ++s)
            {
                double t = (double)s / REFLECT_ARC_SEGS;
                Eigen::Vector3d dir = (std::sin((1.0 - t) * omega) * u + std::sin(t * omega) * v) / std::sin(omega);
                Eigen::Vector3d cur_pt = lidar_origin_world + dir * ARC_R;
                viewer->addLine(pcl::PointXYZ((float)prev_pt.x(), (float)prev_pt.y(), (float)prev_pt.z()),
                                pcl::PointXYZ((float)cur_pt.x(), (float)cur_pt.y(), (float)cur_pt.z()),
                                0.85, 0.85, 0.85,
                                "reflect_link_arc_" + std::to_string(i) + "_" + std::to_string(s - 1));
                prev_pt = cur_pt;
            }
        }
    }

    // 라이다 자기 위치에도 종합 상태 구슬 표시 — 게이지(2D)를 안 봐도 3D 뷰에서 라이다 바로
    // 옆에서 "지금 이 라이다가 잘 나오고 있나"를 바로 확인. 검출된 히트 중 가장 심한 존의
    // 색을 대표색으로 사용(REFERENCE/UNKNOWN은 틸트 신호가 아니라 제외).
    auto zone_severity = [](reflect_panel::Zone z) -> int
    {
        switch(z)
        {
        case reflect_panel::Zone::FAR_ABOVE:
        case reflect_panel::Zone::FAR_BELOW: return 2;
        case reflect_panel::Zone::ABOVE:
        case reflect_panel::Zone::BELOW:     return 1;
        case reflect_panel::Zone::CENTER:    return 0;
        default:                              return -1;
        }
    };
    int best_severity = -1;
    reflect_panel::Zone worst_zone = reflect_panel::Zone::UNKNOWN;
    for(const auto& h : hits)
    {
        int s = zone_severity(h.zone);
        if(s > best_severity)
        {
            best_severity = s;
            worst_zone = h.zone;
        }
    }
    if(best_severity >= 0)
    {
        int r, g, b;
        zone_color(worst_zone, r, g, b);
        pcl::PointXYZ lidar_pt((float)lidar_origin_world.x(), (float)lidar_origin_world.y(), (float)lidar_origin_world.z());
        viewer->addSphere(lidar_pt, 0.09, r / 255.0, g / 255.0, b / 255.0, "reflect_lidar_status");
    }

    // 비프 안내(레이저 레벨 수신기 UX 차용) — 작업자가 나사를 돌리며 화면을 못 볼 때 소리로
    // 중심 접근을 알림(사용자 요청, 08-19). FAR=느린 비프(1.2s), NEAR=빠른 비프(0.4s),
    // CENTER 도달=완료음 1회 후 침묵. ckb_beep 해제 = 뮤트.
    if(ui->ckb_beep->isChecked())
    {
        if(best_severity >= 1)
        {
            double interval = (best_severity >= 2) ? 1.2 : 0.4;
            if(now_t - last_beep_t >= interval)
            {
                QProcess::startDetached("paplay", {"/usr/share/sounds/freedesktop/stereo/bell.oga"});
                last_beep_t = now_t;
            }
        }
        else if(best_severity == 0 && last_beep_severity > 0)
        {
            // 방금 레벨에 도달한 순간에만 1회
            QProcess::startDetached("paplay", {"/usr/share/sounds/freedesktop/stereo/complete.oga"});
        }
    }
    last_beep_severity = best_severity;

    // 방향 가이드(pitch/roll)를 라이다 위치에 화살표로 표시.
    // pitch: 정면(0도 근처) 히트 하나로 판단 가능 — ABOVE면 앞을 숙여라(내려), BELOW면 들어올려라.
    // roll: 원리상 좌/우 히트가 동시에 있어야만 방향을 가를 수 있다(정면 하나로는 pitch와 섞여
    // 분리 불가 — 사용자 확인, 08-06). 좌/우 중 하나라도 없으면 "판단불가"로 표시.
    {
        // 허용각 ±45° = 스테이션 간격(90°)의 절반 — 빈틈/중복 없이 전 구간 커버.
        // 기존 ±30°에서는 실측 배치의 33.7° 히트가 정면에도 좌측에도 못 들어가 검출되고도
        // 화살표가 "판단불가"로 버려졌음(사용자 확인, 08-19).
        const double ANGLE_TOL_DEG = 45.0;
        const reflect_panel::PanelHit* front_hit = nullptr;
        const reflect_panel::PanelHit* left_hit = nullptr;
        const reflect_panel::PanelHit* right_hit = nullptr;
        for(const auto& h : hits)
        {
            if(zone_severity(h.zone) < 0) continue; // REFERENCE/UNKNOWN 제외
            if(!front_hit && std::abs(h.bearing_deg) <= ANGLE_TOL_DEG) front_hit = &h;
            else if(!left_hit && h.bearing_deg > ANGLE_TOL_DEG && h.bearing_deg <= 90.0 + ANGLE_TOL_DEG) left_hit = &h;
            else if(!right_hit && h.bearing_deg < -ANGLE_TOL_DEG && h.bearing_deg >= -90.0 - ANGLE_TOL_DEG) right_hit = &h;
        }

        // 순간 드롭아웃(존이 한 프레임 UNKNOWN으로 튐 등)에 화살표가 깜빡이지 않게, 스테이션
        // 히트가 잠깐 사라져도 0.6s 동안은 직전 존을 유지 (히스테리시스, 사용자 확인 08-19)
        const double STATION_HOLD_S = 0.6;
        auto hold_station = [&](const reflect_panel::PanelHit* hit,
                                 reflect_panel::Zone& held_zone, double& held_t,
                                 bool& has, double& dz)
        {
            if(hit)
            {
                held_zone = hit->zone;
                held_t = now_t;
            }
            has = (hit != nullptr) || (held_t > 0.0 && (now_t - held_t) < STATION_HOLD_S);
            dz = has ? zone_z_offset(held_zone) : 0.0;
        };
        bool front_has, left_has, right_has;
        double front_dz, left_dz, right_dz;
        hold_station(front_hit, held_front_zone, held_front_t, front_has, front_dz);
        hold_station(left_hit,  held_left_zone,  held_left_t,  left_has,  left_dz);
        hold_station(right_hit, held_right_zone, held_right_t, right_has, right_dz);

        const double ARROW_LEN = 0.18;
        const double ARROW_OFFSET = 0.15;

        // 상태를 항상 화살표로 통일 표시 — 판단불가=회색 수평, 레벨=초록 수평(반대쪽으로 눕혀
        // 구분), 보정필요=색상 수직(방향에 따라 위/아래). base_axis: 0=X축따라 수평(pitch용),
        // 1=Y축따라 수평(roll용)
        auto draw_guide_arrow = [&](const std::string& id, const Eigen::Vector3d& base, int base_axis,
                                     bool has_data, double dz, double r, double g, double b)
        {
            Eigen::Vector3d tip = base;
            if(!has_data)
            {
                if(base_axis == 0) tip.y() += ARROW_LEN; else tip.x() += ARROW_LEN;
                r = 0.6; g = 0.6; b = 0.6; // 회색 — 판단불가
            }
            else if(std::abs(dz) < 1e-6)
            {
                if(base_axis == 0) tip.y() -= ARROW_LEN; else tip.x() -= ARROW_LEN;
                r = 0.0; g = 0.8; b = 0.0; // 초록 — 레벨
            }
            else
            {
                tip.z() += (dz > 0 ? -ARROW_LEN : ARROW_LEN); // >0(above류)=아래로, <0(below류)=위로
            }
            pcl::PointXYZ tip_pt((float)tip.x(), (float)tip.y(), (float)tip.z());
            pcl::PointXYZ base_pt((float)base.x(), (float)base.y(), (float)base.z());
            viewer->addArrow(tip_pt, base_pt, r, g, b, false, id);
        };

        // pitch: 라이다보다 앞쪽(local +X)에 표시. 정면 히트 ABOVE면 숙여라(아래 방향), BELOW면
        // 들어올려라(위 방향)
        Eigen::Vector3d pitch_base = lidar_origin_world + Eigen::Vector3d(ARROW_OFFSET, 0, 0);
        draw_guide_arrow("reflect_pitch_arrow", pitch_base, 0, front_has, front_dz, 0.9, 0.6, 0.0);

        // roll: 라이다보다 좌측(local +Y)에 표시. 좌/우 둘 다 있어야만 방향 결정(없으면 회색)
        Eigen::Vector3d roll_base = lidar_origin_world + Eigen::Vector3d(0, ARROW_OFFSET, 0);
        bool roll_has_data = left_has && right_has;
        double roll_diff = roll_has_data ? (left_dz - right_dz) : 0.0;
        draw_guide_arrow("reflect_roll_arrow", roll_base, 1, roll_has_data, roll_diff, 0.9, 0.0, 0.9);
    }

    // 기울기 평면(사용자 요청, 08-20): 라이다 원점 + 틸트 신호 마커(존 상대높이 적용) 2개
    // 이상이면 3점 이상이 확보돼 평면을 그릴 수 있다 — 어느 방향으로 기울었는지 면으로 표현.
    // 색은 종합 상태(worst_zone)와 동일: 전부 CENTER면 초록으로 수평면이 됨.
    if(ui->ckb_tilt_plane->isChecked() && tilt_pts.size() >= 2)
    {
        std::vector<Eigen::Vector3d> verts = tilt_pts;
        verts.push_back(lidar_origin_world);

        // 폴리곤 정점을 XY 중심 기준 각도순으로 정렬 (자기교차 방지)
        Eigen::Vector3d c = Eigen::Vector3d::Zero();
        for(const auto& v : verts) c += v;
        c /= (double)verts.size();
        std::sort(verts.begin(), verts.end(), [&](const Eigen::Vector3d& a, const Eigen::Vector3d& b)
        {
            return std::atan2(a.y() - c.y(), a.x() - c.x()) < std::atan2(b.y() - c.y(), b.x() - c.x());
        });

        pcl::PointCloud<pcl::PointXYZ>::Ptr poly(new pcl::PointCloud<pcl::PointXYZ>);
        for(const auto& v : verts)
        {
            poly->emplace_back((float)v.x(), (float)v.y(), (float)v.z());
        }

        int r, g, b;
        zone_color(worst_zone, r, g, b);
        viewer->addPolygon<pcl::PointXYZ>(poly, r / 255.0, g / 255.0, b / 255.0, "reflect_tilt_plane");
        viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_REPRESENTATION,
            pcl::visualization::PCL_VISUALIZER_REPRESENTATION_SURFACE, "reflect_tilt_plane");
        viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_OPACITY, 0.35, "reflect_tilt_plane");
    }

    // 임계값 튜닝용 프레임별 측정 기록 — debug_info 체크 시에만. 폭/간격이 프레임마다 얼마나
    // 출렁이는지 데이터로 보고 REFLECT_* 파라미터를 정할 수 있게 (사용자 요청, 08-19).
    // ponytail: 매 프레임 open/append/close — 디버그 전용이라 충분, 상시 로깅으로 바뀌면 QFile 멤버로.
    if(ui->ckb_debug_info->isChecked())
    {
        QString log_path = QFileInfo(config.get_config_path()).absolutePath() + "/reflect_log.csv";
        bool new_file = !QFileInfo::exists(log_path);
        QFile log_file(log_path);
        if(log_file.open(QIODevice::Append | QIODevice::Text))
        {
            QTextStream log(&log_file);
            if(new_file)
            {
                log << "timestamp,hit,zone,bearing_deg,range_m,width_mm,piece_count,avg_piece_mm,avg_gap_mm,rms_mm,sr,num_pts\n";
            }
            auto zone_name = [](reflect_panel::Zone z) -> const char*
            {
                switch(z)
                {
                case reflect_panel::Zone::CENTER:    return "CENTER";
                case reflect_panel::Zone::ABOVE:     return "ABOVE";
                case reflect_panel::Zone::BELOW:     return "BELOW";
                case reflect_panel::Zone::FAR_ABOVE: return "FAR_ABOVE";
                case reflect_panel::Zone::FAR_BELOW: return "FAR_BELOW";
                case reflect_panel::Zone::REFERENCE: return "REFERENCE";
                default:                              return "UNKNOWN";
                }
            };
            QString ts = get_time_str();
            int log_id = 0;
            for(const auto& h : hits)
            {
                log << ts << "," << ++log_id << "," << zone_name(h.zone) << ","
                    << QString::number(h.bearing_deg, 'f', 1) << ","
                    << QString::number(h.range_m, 'f', 3) << ","
                    << QString::number(h.width_m * 1e3, 'f', 1) << ","
                    << h.piece_count << ","
                    << QString::number(h.avg_piece_width_m * 1e3, 'f', 1) << ","
                    << QString::number(h.avg_piece_gap_m * 1e3, 'f', 1) << ","
                    << QString::number(h.rms_m * 1e3, 'f', 1) << ","
                    << QString::number(h.straight_ratio, 'f', 3) << ","
                    << h.num_pts << "\n";
            }
        }
    }

    // find_reflector 버튼이 순환할 최근 검출 목록 갱신
    last_reflect_hits = hits;
}

// raw 스캔의 실제 스윕 형태 그대로 부채꼴(라이다 원점 -> 각 각도별 히트점) 메쉬로 렌더.
// PCA로 크기/모양을 임의로 정하는 사각 평면 대신, 원점+실측 아크 포인트를 삼각팬으로 이어
// "라이다에서 시작하는 호 모양"을 그대로 표현 — 별도 피팅 없이도 이미 평면(2D 라이다는
// 로컬 프레임에서 항상 z=0)이라 삼각팬 자체가 자동으로 평평하게 나온다.
void MainWindow::plot_scan_plane()
{
    const auto& lidar_name = config.get_lidar_type();
    auto& pt_color = config.get_lidar_point_cloud_color();

    for(int idx = 0; idx < config.get_lidar_sensor_num(); ++idx)
    {
        std::string name = "scan_plane_" + std::to_string(idx);

        if(!ui->ckb_scan_plane->isChecked() || lidar_name[idx] != "sick")
        {
            viewer->removeShape(name);
            continue;
        }

        RAW_PT_XYZR scan = lidar.get_cur_scan(idx);
        if(scan.pt.size() < 2)
        {
            continue;
        }

        Eigen::Matrix4d cur_tf = config.get_lidar_calib_tf(idx);
        Eigen::Vector3d origin = cur_tf.block(0,3,3,1);

        vtkSmartPointer<vtkPoints> points = vtkSmartPointer<vtkPoints>::New();
        points->InsertNextPoint(origin.x(), origin.y(), origin.z()); // 0번: 부채꼴 꼭짓점(라이다 위치)
        for(const auto& p : scan.pt)
        {
            Eigen::Vector3d local(p.x, p.y, 0.0);
            Eigen::Vector3d world = cur_tf.block(0,0,3,3) * local + cur_tf.block(0,3,3,1);
            points->InsertNextPoint(world.x(), world.y(), world.z());
        }

        vtkSmartPointer<vtkCellArray> triangles = vtkSmartPointer<vtkCellArray>::New();
        vtkIdType n = points->GetNumberOfPoints();
        for(vtkIdType i = 1; i + 1 < n; ++i)
        {
            vtkSmartPointer<vtkTriangle> tri = vtkSmartPointer<vtkTriangle>::New();
            tri->GetPointIds()->SetId(0, 0);
            tri->GetPointIds()->SetId(1, i);
            tri->GetPointIds()->SetId(2, i + 1);
            triangles->InsertNextCell(tri);
        }

        vtkSmartPointer<vtkPolyData> polydata = vtkSmartPointer<vtkPolyData>::New();
        polydata->SetPoints(points);
        polydata->SetPolys(triangles);

        viewer->removeShape(name);
        viewer->addModelFromPolyData(polydata, name);
        viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_COLOR,
            pt_color[idx][0] / 255.0, pt_color[idx][1] / 255.0, pt_color[idx][2] / 255.0, name);
        viewer->setShapeRenderingProperties(pcl::visualization::PCL_VISUALIZER_OPACITY, 0.35, name);
    }
}

// 캘리브레이션 프로그램이니 roll/pitch를 눈으로 바로 보이게 — 단, config의 TF_OFFSET(로컬
// 설정값, 실측과 무관하게 그냥 저장된 숫자)이 아니라 reflect_panel의 실측 검출 결과(글로벌/
// 물리적 실측값)를 기준으로 그린다. 검출된 히트마다 기포 하나: 각도=베어링(0도=정면=위쪽,
// +=좌측, -=우측), 반경=구간 심각도(CENTER=중심, ABOVE/BELOW=중간, FAR_*=외곽).
// 여러 스테이션이 동시에 잡히면 그만큼 여러 기포가 나타난다.
void MainWindow::plot_level_gauge()
{
    // reflect_panel 체크박스가 꺼지면 같은 반사 항목인 lb_pattern_legend처럼 아예 안 보이게
    // (사용자 확인, 08-19) — 켜져 있는데 아직 검출이 없는 경우와는 구분해서 그 경우엔
    // 회색 N/A로 "찾는 중"임을 계속 보여준다.
    if(!ui->ckb_reflect_panel->isChecked())
    {
        ui->lb_level_gauge->clear();
        return;
    }

    const int SIZE = 140;
    const double CX = SIZE / 2.0;
    const double CY = 58.0;      // 하단에 판독값 표시할 여백을 남기려고 중심을 살짝 위로
    const double OUTER_R = 48.0; // 빨강 존 경계
    const double MID_R = 30.0;   // 노랑 존 경계
    const double INNER_R = 15.0; // 초록 목표존 경계

    QPixmap pixmap(SIZE, SIZE);
    pixmap.fill(Qt::white);

    if(last_reflect_hits.empty())
    {
        QPainter gray_painter(&pixmap);
        gray_painter.setRenderHint(QPainter::Antialiasing);
        gray_painter.setPen(QPen(QColor(190, 190, 190), 1.5));
        gray_painter.setBrush(QColor(230, 230, 230));
        gray_painter.drawEllipse(QPointF(CX, CY), OUTER_R, OUTER_R);
        gray_painter.setPen(QColor(150, 150, 150));
        gray_painter.drawText(QRect(0, (int)(CY - 8), SIZE, 16), Qt::AlignCenter, "N/A");
        gray_painter.drawText(QRect(0, (int)(CY + OUTER_R) + 6, SIZE, 18), Qt::AlignCenter, "no target");
        ui->lb_level_gauge->setPixmap(pixmap);
        return;
    }

    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing);

    // 3단 타겟존 (채움 먼저, 큰 원부터 -> 작은 원이 겹쳐 그려짐)
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(248, 205, 205));   // 빨강존
    painter.drawEllipse(QPointF(CX, CY), OUTER_R, OUTER_R);
    painter.setBrush(QColor(250, 235, 190));   // 노랑존
    painter.drawEllipse(QPointF(CX, CY), MID_R, MID_R);
    painter.setBrush(QColor(200, 235, 200));   // 초록 목표존
    painter.drawEllipse(QPointF(CX, CY), INNER_R, INNER_R);

    // 존 경계선 + 외곽선
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(QColor(140, 140, 140), 1));
    painter.drawEllipse(QPointF(CX, CY), MID_R, MID_R);
    painter.drawEllipse(QPointF(CX, CY), INNER_R, INNER_R);
    painter.setPen(QPen(Qt::black, 1.5));
    painter.drawEllipse(QPointF(CX, CY), OUTER_R, OUTER_R);

    // 십자선 (얇게, 존 색 위에 은은하게)
    painter.setPen(QPen(QColor(200, 200, 200), 1));
    painter.drawLine(QPointF(CX - OUTER_R, CY), QPointF(CX + OUTER_R, CY));
    painter.drawLine(QPointF(CX, CY - OUTER_R), QPointF(CX, CY + OUTER_R));

    int n_shown = 0;
    for(const auto& h : last_reflect_hits)
    {
        double radius;
        switch(h.zone)
        {
        case reflect_panel::Zone::CENTER:    radius = 0.0;              break;
        case reflect_panel::Zone::ABOVE:
        case reflect_panel::Zone::BELOW:     radius = MID_R * 0.7;      break;
        case reflect_panel::Zone::FAR_ABOVE:
        case reflect_panel::Zone::FAR_BELOW: radius = OUTER_R * 0.85;   break;
        default: continue; // REFERENCE/UNKNOWN — 틸트 신호 아님, 게이지에 표시 안 함
        }

        double bearing_rad = h.bearing_deg * D2R;
        double dx = -radius * std::sin(bearing_rad);
        double dy = -radius * std::cos(bearing_rad);

        int r, g, b;
        zone_color(h.zone, r, g, b);
        QColor bubble_color(r, g, b);

        double bubble_r = 9.0;
        painter.setPen(QPen(bubble_color.darker(130), 1.5));
        painter.setBrush(bubble_color);
        painter.drawEllipse(QPointF(CX + dx, CY + dy), bubble_r, bubble_r);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(255, 255, 255, 140));
        painter.drawEllipse(QPointF(CX + dx - bubble_r * 0.35, CY + dy - bubble_r * 0.35), bubble_r * 0.4, bubble_r * 0.4);
        ++n_shown;
    }

    painter.setPen(Qt::black);
    QFont f = painter.font();
    f.setPointSize(9);
    painter.setFont(f);
    painter.drawText(QRect(0, (int)(CY + OUTER_R) + 6, SIZE, 18), Qt::AlignCenter,
                      QString("reflect: %1 target(s)").arg(n_shown));

    ui->lb_level_gauge->setPixmap(pixmap);
}

// config.json에 정의된 존 패턴을 실제 물리 배치(위->아래)와 폭 비율 그대로 막대로 그려서
// 사용자가 생각하는 패턴과 다른지 그림으로 바로 대조 확인 가능하게 (사용자 요청, 08-19)
void MainWindow::plot_pattern_legend()
{
    if(!ui->ckb_reflect_panel->isChecked())
    {
        ui->lb_pattern_legend->clear();
        return;
    }

    // gap_mm > 0: config에 실측 조각 간격이 있는 존(ABOVE/BELOW) — 간격도 비율대로 그림.
    // gap_mm == 0: 간격 값이 따로 없는 존(FAR_BELOW 등) — 조각 구분용 고정 픽셀만 사용.
    struct Row { reflect_panel::Zone zone; QString name; double piece_mm; int count; double gap_mm; };
    std::vector<Row> rows = {
        {reflect_panel::Zone::FAR_ABOVE, "FAR_ABOVE", config.get_reflect_far_above_width_m() * 1e3, 1, 0.0},
        {reflect_panel::Zone::ABOVE,     "ABOVE",     config.get_reflect_above_width_m() * 1e3,
                                          config.get_reflect_above_count(), config.get_reflect_above_gap_m() * 1e3},
        {reflect_panel::Zone::CENTER,    "CENTER",    config.get_reflect_center_width_m() * 1e3, 1, 0.0},
        {reflect_panel::Zone::BELOW,     "BELOW",     config.get_reflect_below_width_m() * 1e3,
                                          config.get_reflect_below_count(), config.get_reflect_below_gap_m() * 1e3},
        {reflect_panel::Zone::FAR_BELOW, "FAR_BELOW", config.get_reflect_far_below_width_m() * 1e3,
                                          config.get_reflect_far_below_count(), 0.0},
    };

    const int W = 320;
    const int ROW_H = 26;
    const int TITLE_H = 20;
    const int H = TITLE_H + (int)rows.size() * ROW_H;
    const int LABEL_X = 4;
    const int LABEL_W = 80;   // 존 이름(우측 정렬) — FAR_ABOVE/FAR_BELOW 9자 기준
    const int BAR_X = LABEL_X + LABEL_W + 4;
    const int BAR_MAX_PX = 100;
    const double BAR_GAP_PX = 3.0; // gap_mm이 없는 존(FAR_BELOW)의 조각 구분용 고정 간격

    double max_mm = 1.0;
    for(const auto& row : rows)
    {
        double span_mm = row.piece_mm * row.count + std::max(row.gap_mm, 0.0) * (row.count - 1);
        max_mm = std::max(max_mm, span_mm);
    }
    double px_per_mm = BAR_MAX_PX / max_mm;

    QPixmap pixmap(W, H);
    pixmap.fill(Qt::white);
    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing);

    QFont f = painter.font();
    f.setPointSize(8);
    painter.setFont(f);
    painter.setPen(Qt::black);
    painter.drawText(QRect(LABEL_X, 0, W - LABEL_X * 2, TITLE_H), Qt::AlignLeft | Qt::AlignVCenter,
                      "설정된 패턴 (config.json, 위→아래)");

    int y = TITLE_H;
    for(const auto& row : rows)
    {
        int r, g, b;
        zone_color(row.zone, r, g, b);
        painter.setPen(QPen(QColor(r, g, b).darker(130), 1));
        painter.setBrush(QColor(r, g, b));

        int bar_h = 14;
        int bar_y = y + (ROW_H - bar_h) / 2;
        double piece_px = row.piece_mm * px_per_mm;
        double advance_px = piece_px + ((row.gap_mm > 0.0) ? row.gap_mm * px_per_mm : BAR_GAP_PX);
        double bx = BAR_X;
        for(int i = 0; i < row.count; ++i)
        {
            painter.drawRect(QRectF(bx, bar_y, piece_px, bar_h));
            bx += advance_px;
        }
        double bar_end_x = bx - advance_px + piece_px; // 마지막 조각의 오른쪽 끝

        painter.setPen(Qt::black);
        painter.drawText(QRect(LABEL_X, y, LABEL_W, ROW_H), Qt::AlignRight | Qt::AlignVCenter, row.name);

        QString spec;
        if(row.count > 1 && row.gap_mm > 0.0)
            spec = QString("%1mm x%2 (간격%3mm)").arg(row.piece_mm, 0, 'f', 0).arg(row.count).arg(row.gap_mm, 0, 'f', 0);
        else if(row.count > 1)
            spec = QString("%1mm x%2").arg(row.piece_mm, 0, 'f', 0).arg(row.count);
        else
            spec = QString("%1mm").arg(row.piece_mm, 0, 'f', 0);
        painter.drawText(QRect((int)bar_end_x + 4, y, W - (int)bar_end_x - 8, ROW_H), Qt::AlignLeft | Qt::AlignVCenter, spec);

        y += ROW_H;
    }

    ui->lb_pattern_legend->setPixmap(pixmap);
}

void MainWindow::plot_loop()
{
    plot_timer.stop();
    plot_text();
    plot_img();
    plot_coor();
    plot_pts();
    cam_calib();
    lidar_cam_calib();
    lidar_align();
    lidar_matching();
    map_check();
    reflect_panel_check();
    plot_scan_plane();
    plot_level_gauge();
    plot_pattern_legend();

    ui->qvtkWidget->renderWindow()->Render();


    plot_timer.start();
}


