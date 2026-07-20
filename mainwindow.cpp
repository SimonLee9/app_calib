#include "mainwindow.h"
#include "ui_mainwindow.h"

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
    connect(ui->bt_set_tf, SIGNAL(clicked()), this, SLOT(bt_set_tf()));
    connect(ui->bt_capture, SIGNAL(clicked()), this, SLOT(bt_capture()));
    connect(ui->bt_load_map, SIGNAL(clicked()), this, SLOT(bt_load_map()));
    connect(ui->bt_pose_capture, SIGNAL(clicked()), this, SLOT(bt_pose_capture()));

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
    return QMainWindow::eventFilter(watched, event);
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

    ui->lb_info->setText(info);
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

    ui->qvtkWidget->renderWindow()->Render();


    plot_timer.start();
}


