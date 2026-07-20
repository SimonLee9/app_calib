#include "auto_calibration.h"

AUTO_CALIB::AUTO_CALIB(QObject* parent) : QObject(parent)
{
}

AUTO_CALIB::~AUTO_CALIB()
{
    // stop 플래그를 먼저 세우지 않으면 join이 영원히 기다림 (앱 종료 시 행)
    if(matching_thread != nullptr)
    {
        matching_stop_flag = true;
        matching_thread->join();
        delete matching_thread;
        matching_thread = nullptr;
    }

    if(align_thread != nullptr)
    {
        align_stop_flag = true;
        align_thread->join();
        delete align_thread;
        align_thread = nullptr;
    }

    if(lidar_cam_thread != nullptr)
    {
        lidar_cam_stop_flag = true;
        lidar_cam_thread->join();
        delete lidar_cam_thread;
        lidar_cam_thread = nullptr;
    }

    if(map_thread != nullptr)
    {
        map_stop_flag = true;
        map_thread->join();
        delete map_thread;
        map_thread = nullptr;
    }
}



void AUTO_CALIB::set_config(CONFIG *config)
{
    this->config = config;
    printf(COLOR_WHITE "[AUTO_CALIB] config path : %s\n" COLOR_WHITE, this->config->get_config_path().toLocal8Bit().data());
}

void AUTO_CALIB::set_lidar(LIDAR *lidar)
{
    this->lidar = lidar;
    printf(COLOR_WHITE "[AUTO_CALIB] config path : %s\n" COLOR_WHITE, this->config->get_config_path().toLocal8Bit().data());
}

void AUTO_CALIB::set_cam(CAM *cam)
{
    this->cam = cam;
    printf(COLOR_WHITE "[AUTO_CALIB] cam set\n" COLOR_WHITE);
}

void AUTO_CALIB::stop_align()
{
    align_stop_flag = true;

    if(align_thread != nullptr)
    {
        align_thread->join();
        delete align_thread;
        align_thread = nullptr;
    }
}

void AUTO_CALIB::stop_matching()
{
    matching_stop_flag = true;

    if(matching_thread != nullptr)
    {
        matching_thread->join();
        delete matching_thread;
        matching_thread = nullptr;
    }
}

void AUTO_CALIB::run_align()
{
    if(config->get_lidar_sensor_num() == 0)
    {
        printf(COLOR_RED "[AUTO_CALIB] lidar sensor num is 0\n" COLOR_WHITE);
        return;
    }

    LIDAR_TYPE = config->get_lidar_type();

    if(align_thread == nullptr)
    {
        //        matching_thread_flag = true;
        align_stop_flag = false;

        if(LIDAR_TYPE[0] == "sick")
        {
            align_thread = new std::thread(&AUTO_CALIB::auto_align_2d, this);
        }
    }
}

void AUTO_CALIB::run_matching(int index)
{
    if(config->get_lidar_sensor_num() == 0)
    {
        printf(COLOR_RED "[AUTO_CALIB] lidar sensor num is 0\n" COLOR_WHITE);
        return;
    }

    if(index >= config->get_lidar_sensor_num() || index < 0)
    {
        printf(COLOR_RED "[AUTO_CALIB] improper index\n" COLOR_WHITE);
        return;
    }

    LIDAR_TYPE = config->get_lidar_type();

    if(matching_thread == nullptr)
    {
        //        matching_thread_flag = true;
        matching_stop_flag = false;

        if(LIDAR_TYPE[index] == "sick")
        {
            matching_thread = new std::thread(&AUTO_CALIB::auto_calibration_2d, this, index);
        }
        else
        {
            matching_thread = new std::thread(&AUTO_CALIB::auto_calibration_3d, this);
        }
    }

    // 3d 일경우도 생각해야함.
}


void AUTO_CALIB::auto_calibration_3d()
{
    printf(COLOR_WHITE "[AUTO_CALIB] run_matching\n" COLOR_WHITE);

    while(!matching_stop_flag)
    {

    }
}

bool AUTO_CALIB::try_get_tf(Eigen::Matrix4d& tf)
{
    if(matching_stop_flag || matching_thread == nullptr)
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(mtx);
    tf = new_tf;
    return true;
}


void AUTO_CALIB::auto_calibration_2d(int index)
{
    while(!matching_stop_flag)
    {
        icp_between_two_lidar(index);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

void AUTO_CALIB::auto_align_2d()
{
    while(!align_stop_flag)
    {
        if(corner_mode)
        {
            corner_matching();
        }
        else
        {
            line_matching();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}


void AUTO_CALIB::load_model(QString map_path, QString robot_path)
{
    tree_ptr.reset(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile(map_path.toStdString(), *tree_ptr);

    if(tree_ptr->empty())
    {
        printf(COLOR_RED "[AUCO_CALIB] tree load failed\n" COLOR_WHITE);
        return;
    }

    Eigen::Isometry3d robot_tf = Eigen::Isometry3d::Identity();
    load_robot(robot_path, robot_tf);
}


void AUTO_CALIB::load_robot(QString& robot_path, Eigen::Isometry3d& robot_tf)
{
    robot_ptr.reset(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::io::loadPCDFile(robot_path.toStdString(), *robot_ptr);

    for(auto& p : robot_ptr->points)
    {
        p.x *= 1.0e-3;
        p.y *= 1.0e-3;
        p.z *= 1.0e-3;
    }

    if(robot_ptr->empty())
    {
        printf(COLOR_RED "[AUCO_CALIB] robot load failed\n" COLOR_WHITE);
        return;
    }

    //    model_to_model_icp(robot_tf);
}


bool AUTO_CALIB::try_get_model(std::vector<Eigen::Vector3d>& pts)
{
    if(!tree_ptr || tree_ptr->empty())
    {
        printf(COLOR_YELLOW "[AUCO_CALIB] model is not loaded\n" COLOR_WHITE);
        return false;
    }

    pts.clear();
    pts.reserve(tree_ptr->size());
    for(size_t i =0; i < tree_ptr->size(); ++i)
    {
        pts.emplace_back(tree_ptr->points[i].x, tree_ptr->points[i].y, tree_ptr->points[i].z);
    }


    return true;
}

bool AUTO_CALIB::try_get_robot(pcl::PointCloud<pcl::PointXYZ>::Ptr& ptr)
{
    if(!robot_ptr || robot_ptr->empty())
    {
        printf(COLOR_YELLOW "[AUCO_CALIB] robot is not loaded\n" COLOR_WHITE);
        return false;
    }

    ptr = robot_ptr;
    return true;
}

void AUTO_CALIB::icp_between_two_lidar(int idx)
{
    RAW_PT_XYZR pt_0;
    RAW_PT_XYZR pt_1;

    if(!lidar->try_get_cur_scan_by_idx(pt_0, 0))
    {
        return;
    }
    if(!lidar->try_get_cur_scan_by_idx(pt_1, 1))
    {
        return;
    }

    Eigen::Matrix4d tf_0(config->get_lidar_calib_tf(0));
    Eigen::Matrix4d G(config->get_lidar_calib_tf(1));

    std::cout << "tf_0 : " << tf_0 << std::endl;
    std::cout << "G : " << G << std::endl;

    // pt_0, target
    EIGEN_CLOUD tree_cloud;
    std::unique_ptr<KD_TREE_EIGEN> tree(new KD_TREE_EIGEN(3, tree_cloud, nanoflann::KDTreeSingleIndexAdaptorParams(10)));
    {
        std::vector<Eigen::Vector3d> temp;
        temp.reserve(pt_0.pt.size());
        for(auto& p : pt_0.pt)
        {
            Eigen::Vector3d pt(p.x, p.y, p.z);
            temp.emplace_back(tf_0.block(0,0,3,3)*pt + tf_0.block(0,3,3,1));
        }

        tree_cloud.pts = std::move(temp);
    }
    tree->buildIndex();

    std::vector<int> idx_list;
    std::vector<Eigen::Vector3d> pts;
    for(size_t p = 0; p < pt_1.pt.size(); p++)
    {
        idx_list.push_back(p);
        Eigen::Vector3d _P(pt_1.pt[p].x, pt_1.pt[p].y, pt_1.pt[p].z);

        Eigen::Vector3d P = G.block(0,0,3,3)*_P + G.block(0,3,3,1);
        pts.push_back(P);
    }

    Eigen::Matrix4d _G = Eigen::Matrix4d::Identity();

    // optimization param
    const int max_iter = 30;
    double lambda = 1.0;
    double first_err   = std::numeric_limits<double>::max();
    double last_err    = std::numeric_limits<double>::max();
    double convergence = std::numeric_limits<double>::max();
    int num_correspondence = 0;

    const double cost_threshold0 = 1.0;
    const double cost_threshold = 0.3;
    const int num_feature = 2000;
    const int pt_surfel_num = 1;
    const double sq_d_max0 = 0.1;

    // for rmt
    double tm0 = 0;
    double tm1 = 0;

    int iter = 0;
    for(iter = 0; iter < max_iter; iter++)
    {
        // shuffle (default_random_engine()은 매 iter 같은 시드 → 같은 순열만 반복)
        std::shuffle(idx_list.begin(), idx_list.end(), rng_);

        Eigen::Matrix3d _R0 = _G.block(0,0,3,3);
        Eigen::Vector3d _t0 = _G.block(0,3,3,1);

        std::vector<double> costs;
        std::vector<COST_JACOBIAN> cj_set;

        for(size_t p = 0; p < idx_list.size(); p++)
        {
            // get index
            int i = idx_list[p];

            // local to global
            Eigen::Vector3d P1 = pts[i];
            Eigen::Vector3d _P1 = _R0*P1 + _t0;

            // knn points
            Eigen::Vector3d P0(0, 0, 0);
            {
                std::vector<unsigned int> ret_near_idxs(pt_surfel_num);
                std::vector<double> ret_near_sq_dists(pt_surfel_num);

                double near_query_pt[3] = {_P1[0], _P1[1], _P1[2]};
                tree->knnSearch(&near_query_pt[0], pt_surfel_num, &ret_near_idxs[0], &ret_near_sq_dists[0]);

                int sq_threshold_cnt = 0;
                int cnt = 0;
                int idx0 = ret_near_idxs[0];
                double sq_d_max = sq_d_max0 * sq_d_max0;

                double dist_x = near_query_pt[0] - tree_cloud.pts[idx0].x();
                double dist_y = near_query_pt[1] - tree_cloud.pts[idx0].y();
                double gate = (iter < 5) ? 0.25 : 0.05;

                if(dist_x*dist_x + dist_y*dist_y > gate) continue;

                for(int q = 0; q < pt_surfel_num; ++q)
                {
                    int idx = ret_near_idxs[q];
                    double dx = tree_cloud.pts[idx].x() - tree_cloud.pts[idx0].x();
                    double dy = tree_cloud.pts[idx].y() - tree_cloud.pts[idx0].y();
                    double sq_d = dx*dx + dy*dy;
                    if(sq_d > sq_d_max)
                    {
                        continue;
                    }
                    P0 += Eigen::Vector3d(tree_cloud.pts[idx].x(), tree_cloud.pts[idx].y(), tree_cloud.pts[idx].z());
                    cnt++;
                }
                if(cnt == 0) continue;
                P0 /= cnt;
            }

            // rmt
            double rmt = 1.0;
            if(iter >= 1 && tm0 > 1e-12)
            {
                rmt = tm1 / tm0;
                if(rmt > 1.0) rmt = 1.0;
            }

            Eigen::Vector3d p_rot = _P1 - _t0;   // = _R0 * P1


            const double rx = _P1[0] - P0[0];
            const double ry = _P1[1] - P0[1];
            const double yaw = std::atan2(_G(1, 0), _G(0, 0));

            double s = std::sin(yaw);
            double c = std::cos(yaw);

//            const double cost = (_P1 - P0).squaredNorm();
            const double cost = std::sqrt(rx*rx + ry*ry);

            const double Jrx_tx = 1.0;
            const double Jrx_ty = 0.0;
            const double Jrx_rz = -p_rot.y();
            const double Jry_tx = 0.0;
            const double Jry_ty = 1.0;
            const double Jry_rz =  p_rot.x();

            if(!std::isfinite(Jrx_rz) || !std::isfinite(Jry_rz)) continue;

            COST_JACOBIAN cj;
            cj.c  = cost;
            cj.w  = 1;
            cj.rx = rx;
            cj.ry = ry;

            cj.Jrx[0] = Jrx_tx;
            cj.Jrx[1] = Jrx_ty;
            cj.Jrx[2] = Jrx_rz;
            cj.Jry[0] = Jry_tx;
            cj.Jry[1] = Jry_ty;
            cj.Jry[2] = Jry_rz;

            cj_set.push_back(cj);
            costs.push_back(cost);

            if((int)cj_set.size() == num_feature) break;
        }

        // num of correspondence
        num_correspondence = cj_set.size();
        if(num_correspondence < 200)
        {
            printf("not enough correspondences %d\n", num_correspondence);
            set_status(QString::asprintf("[L2L ICP] not enough correspondences: %d (< 200)", num_correspondence));
            return;
        }

        // calc mu
        std::nth_element(costs.begin(), costs.begin() + costs.size() / 2, costs.end());
        double mu = costs[costs.size() / 2];

        // calc sigma
        std::vector<double> vars(costs.size());
        for (size_t p = 0; p < costs.size(); p++)
        {
            vars[p] = std::abs(costs[p] - mu);
        }
        std::nth_element(vars.begin(), vars.begin() + vars.size() / 2, vars.end());
        double sigma = vars[vars.size() / 2];
        if(sigma < 1e-6)
        {
            sigma = 1e-6;
        }

        // calc weight
        for (size_t p = 0; p < cj_set.size(); p++)
        {
            double c = cj_set[p].c;
            double V0 = 10;
            double w = (V0 + 1.0) / (V0 + ((c - mu) / sigma) * ((c - mu) / sigma));
            cj_set[p].w *= w;
        }

        double _A[3*3] = {0,};
        double _b[3] = {0,};
        double err = 0;
        double err_cnt = 0;

        for(size_t p = 0; p < cj_set.size(); p++)
        {
            const double w  = cj_set[p].w;
            const double rx = cj_set[p].rx;
            const double ry = cj_set[p].ry;

            const double* Jrx = cj_set[p].Jrx;
            const double* Jry = cj_set[p].Jry;

            _A[0*3+0] += w * (Jrx[0]*Jrx[0] + Jry[0]*Jry[0]);
            _A[0*3+1] += w * (Jrx[0]*Jrx[1] + Jry[0]*Jry[1]);
            _A[0*3+2] += w * (Jrx[0]*Jrx[2] + Jry[0]*Jry[2]);

            _A[1*3+0] += w * (Jrx[1]*Jrx[0] + Jry[1]*Jry[0]);
            _A[1*3+1] += w * (Jrx[1]*Jrx[1] + Jry[1]*Jry[1]);
            _A[1*3+2] += w * (Jrx[1]*Jrx[2] + Jry[1]*Jry[2]);

            _A[2*3+0] += w * (Jrx[2]*Jrx[0] + Jry[2]*Jry[0]);
            _A[2*3+1] += w * (Jrx[2]*Jrx[1] + Jry[2]*Jry[1]);
            _A[2*3+2] += w * (Jrx[2]*Jrx[2] + Jry[2]*Jry[2]);

            _b[0] += w * (Jrx[0]*rx + Jry[0]*ry);
            _b[1] += w * (Jrx[1]*rx + Jry[1]*ry);
            _b[2] += w * (Jrx[2]*rx + Jry[2]*ry);

            err += w * (rx*rx + ry*ry);
            err_cnt += w;
        }

        err /= std::max(1e-12, err_cnt);

        // set first error
        if(iter == 0)
        {
            first_err = err;
        }

        // solve
        Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>> A(_A);
        Eigen::Map<Eigen::Matrix<double,3,1>> b(_b);

        A += 1e-6 * Eigen::Matrix3d::Identity();
        Eigen::Matrix3d diagA = A.diagonal().asDiagonal();

        Eigen::Vector3d X = (A + lambda * diagA).ldlt().solve(-b);

        // lambda update
        if(err < last_err) lambda *= 0.5;
        else lambda *= 2;
        last_err = err;

        // pose update
        Eigen::Vector3d xi;
        xi[0] = X(0, 0);
        xi[1] = X(1, 0);
        xi[2] = X(2, 0);

        Eigen::Matrix4d tf = Eigen::Matrix4d::Identity();
        tf(0, 3) = xi[0];
        tf(1, 3) = xi[1];
        double rz = xi[2];
        tf(0, 0) = std::cos(rz);
        tf(0, 1) = -std::sin(rz);
        tf(1, 0) = std::sin(rz);
        tf(1, 1) = std::cos(rz);

        _G = Sophus::SE3d::fitToSE3(tf * _G).matrix();

        // for rmt
        tm0 = tm1;
        tm1 = _G.block(0,3,3,1).norm();

        // convergence check
        convergence = X.cwiseAbs().maxCoeff();
        if(convergence < 1e-7)
        {
            break;
        }
    }

    Sophus::SE3d Delta = Sophus::SE3d::fitToSE3(_G);
    Sophus::SE3d::Tangent d = Delta.log();
    d[2] = 0.0; d[3] = 0.0; d[4] = 0.0;

    double alpha = 0.1;
    Sophus::SE3d Delta_robot = Sophus::SE3d::exp(alpha * d);

    Sophus::SE3d T_ro = Sophus::SE3d::fitToSE3(G);
    Sophus::SE3d T_or_delta = T_ro.inverse() * Delta_robot * T_ro;

    Sophus::SE3d T_or_old = Sophus::SE3d::fitToSE3(config->get_lidar_tf_offset(1));
    Sophus::SE3d T_or_new = T_or_delta * T_or_old;

    config->set_lidar_tf_offset(1, T_or_new.matrix());

    // last_err는 가중평균 제곱잔차(m²) → RMS(m)로 변환해 config 임계값과 비교, pass/fail 뱃지
    double rms = std::sqrt(std::max(0.0, last_err));
    bool ok = rms < config->get_threshold_icp_fitness_m();
    set_status(QString::asprintf("[L2L ICP] %s rms: %.4fm, corr: %d, iter: %d",
                                 ok ? "[OK]" : "[WARN]", rms, num_correspondence, iter));
}


static double wrapPi(double a)
{
    while(a >  M_PI) a -= 2.0*M_PI;
    while(a < -M_PI) a += 2.0*M_PI;
    return a;
}

static double deg2rad(double d){ return d * M_PI / 180.0; }

// 라인은 180도 대칭이라 ref에 더 가까운 방향으로 정렬
static double alignLineAngle(double theta_obs, double theta_ref)
{
    double d1 = std::abs(wrapPi(theta_obs - theta_ref));
    double d2 = std::abs(wrapPi((theta_obs + M_PI) - theta_ref));
    return (d2 < d1) ? wrapPi(theta_obs + M_PI) : wrapPi(theta_obs);
}

// lidar0 스캔을 로봇 프레임(CALIB 적용)으로 변환 후 2D 라인 추출 (line/corner matching 공용)
bool AUTO_CALIB::extract_lines_robot_frame(std::vector<line2d::LineModel>& lines)
{
    RAW_PT_XYZR pt_0 = lidar->get_cur_scan(0);
    if(pt_0.pt.empty())
    {
        std::cout << " pt_0 is empty" << std::endl;
        return false;
    }

    Eigen::Matrix4d tf_0(config->get_lidar_calib_tf(0));
    auto R_0 = tf_0.block<3,3>(0,0);
    auto t_0 = tf_0.block<3,1>(0,3);

    std::vector<Eigen::Vector2d> scan_pts;
    scan_pts.reserve(pt_0.pt.size());

    for(auto& p : pt_0.pt)
    {
        Eigen::Vector3d _P(p.x, p.y, 0);
        Eigen::Vector3d P = R_0*_P + t_0;

        scan_pts.emplace_back(P[0], P[1]);
    }

    line2d::Params prm;
    prm.delta_theta_rad = 0.25 * M_PI / 180.0;
    prm.jump_k = 3.0;
    prm.jump_b = 0.03;
    prm.split_th = 0.03;

    prm.piece_min_pts = 8;
    prm.max_rms = 0.03;
    prm.straight_ratio_max = 0.02;
    prm.min_length = 0.30;

    lines = line2d::extractLines2D(scan_pts, prm);
    return true;
}

void AUTO_CALIB::line_matching()
{
    std::vector<line2d::LineModel> lines;
    if(!extract_lines_robot_frame(lines))
    {
        return;
    }

    const double theta_ref_lidar = 0;
    int best_idx = -1;
    double best_score = -1e18;

    const double theta_gate = deg2rad(20.0);
    const double min_len = 0.35;
    const double max_rms = 0.03;
    const double max_ratio = 0.02;
    const double origin_line_dist = 0.6;

    std::cout << "Line detection start : " << lines.size() << std::endl;

    for(size_t i=0; i<lines.size(); ++i)
    {
        const auto& L = lines[i];

        if (L.length < min_len) continue;
        if (L.rms > max_rms) continue;
        if (L.straight_ratio > max_ratio) continue;

        double theta_obs = std::atan2(L.dir.y(), L.dir.x());
        theta_obs = alignLineAngle(theta_obs, theta_ref_lidar);
        const double dtheta = std::abs(wrapPi(theta_obs - theta_ref_lidar));
        if (dtheta > theta_gate) continue;

        // score: 길이 크고, rms 작고, ratio 작을수록 좋게
        const double score = (L.length) - 0.05*(L.rms) - 0.1*(L.straight_ratio);

        std::cout << "[Line " << i << "]  L.length : " << L.length
                  << "   straight_ratio : " << L.straight_ratio
                  << "   theta_obs : " << theta_obs
                  << "\n  line : " << L.n.transpose() << "  " << L.c
                  << "   mu : " << L.mu
                  << "   pts size : " << L.pts.size() << "\n";

        if(origin_line_dist > std::abs(L.c)&& score > best_score)
        {
            best_score = score;
            best_idx = (int)i;

            std::lock_guard<std::mutex> lock(line_mtx);
            line_pts = L.pts;
            cnt_line = 0;
        }
    }

    if(best_idx < 0)
    {
        std::cout << "can not find Line" << std::endl;
        set_status("[ALIGN] no wall line found (check range/angle to wall)");
        return;
    }

    const auto& Lbest = lines[best_idx];

    double theta_obs = std::atan2(Lbest.dir.y(), Lbest.dir.x());
    theta_obs = alignLineAngle(theta_obs, theta_ref_lidar);
    const double dpsi = wrapPi(theta_obs - theta_ref_lidar);

    std::cout << "[LINE_YAW] best=" << best_idx
              << " ref(deg)=" << (theta_ref_lidar*180.0/M_PI)
              << " obs(deg)=" << (theta_obs*180.0/M_PI)
              << " dpsi(deg)=" << (dpsi*180.0/M_PI)
              << " len=" << Lbest.length
              << " rms=" << Lbest.rms
              << " ratio=" << Lbest.straight_ratio
              << "\n"
              << " line : " << Lbest.n.transpose() << " " << Lbest.c
              << " mu : " << Lbest.mu << "\n";


    // dpsi는 이미 라디안(atan2 결과). 기존 /180*M_PI 재변환은 보정량을 ~57배 축소시켰고,
    // 센서 프레임 post-multiply는 마운트 자세(rx=180 뒤집힘 여부)에 따라 부호가 반전됨.
    // → icp_between_two_lidar와 동일하게 로봇 프레임 보정을 CALIB로 켤레변환해 적용
    //   (numpy sim: 뒤집힘/정립 x ±5° 4케이스 모두 수렴 검증)
    // CALIB_new = D*B*O 를 원하므로 O_new = B^-1*D*B*O — 켤레는 base TF(B) 기준.
    // (CALIB로 켤레해도 고정점은 같아 서보는 수렴하지만, 스텝 방향이 OFFSET 회전만큼
    //  돌아가므로 마운트 회전이 OFFSET에 있는 설정에선 발산할 수 있음)
    double alpha = 0.1;
    Sophus::SE3d Delta_robot(Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, -alpha * dpsi)),
                             Eigen::Vector3d::Zero());
    Sophus::SE3d B = Sophus::SE3d::fitToSE3(config->get_lidar_origin_tf(0));
    Sophus::SE3d O_new = B.inverse() * Delta_robot * B * Sophus::SE3d::fitToSE3(config->get_lidar_tf_offset(0));
    config->set_lidar_tf_offset(0, O_new.matrix());

    set_status(QString::asprintf("[ALIGN] dpsi: %.3f deg, len: %.2f m, rms: %.4f m",
                                 dpsi*R2D, Lbest.length, Lbest.rms));
}


// G1: 코너(직교 두 벽) 기반 lidar0 extrinsic 보정 — yaw + 병진(x,y) 동시 관측.
// 전제: 지그가 로봇을 코너 대비 기지 위치에 정치, 기준 위치는 config CALIB_CORNER_WALL_X/Y_M
//       (벽 A = 로봇 x축 평행한 측면 벽 @ y=Y_REF, 벽 B = y축 평행한 전방 벽 @ x=X_REF).
// 벽 하나(ALIGN)로는 yaw+법선거리만 관측 → 직교 두 벽이라야 (x,y,yaw) 전부 관측됨.
void AUTO_CALIB::corner_matching()
{
    double x_ref = config->get_calib_corner_wall_x();
    double y_ref = config->get_calib_corner_wall_y();
    if(x_ref == 0.0 || y_ref == 0.0)
    {
        // 벽이 로봇 원점(=로봇 몸체 안)에 있을 수는 없으므로 0.0 = 미설정 센티널
        set_status("[CORNER] set CALIB_CORNER_WALL_X_M / Y_M in config.json (jig-measured)");
        return;
    }

    std::vector<line2d::LineModel> lines;
    if(!extract_lines_robot_frame(lines))
    {
        return;
    }

    // 품질 게이트 (line_matching과 동일 기준)
    const double min_len = 0.35;
    const double max_rms = 0.03;
    const double max_ratio = 0.02;
    const double theta_gate = deg2rad(20.0);
    const double pos_gate = 0.3; // 기준 위치 ±30cm 근방 벽만 후보 (엉뚱한 평행벽 오인 방지)

    int best_a = -1, best_b = -1;
    double score_a = -1e18, score_b = -1e18;
    double dpsi_a = 0., dpsi_b = 0.;

    for(size_t i = 0; i < lines.size(); ++i)
    {
        const auto& L = lines[i];
        if(L.length < min_len || L.rms > max_rms || L.straight_ratio > max_ratio)
        {
            continue;
        }

        double theta = std::atan2(L.dir.y(), L.dir.x());
        double score = L.length - 0.05*L.rms - 0.1*L.straight_ratio;

        // 벽 A 후보: 로봇 x축 평행(측면 벽), y_ref 근방
        // 라인 n·p + c = 0 (|n|=1)의 원점 최근접점 = -c·n → 벽 y위치 = -c·n_y
        double th_a = wrapPi(alignLineAngle(theta, 0.0));
        double y_w = -L.c * L.n.y();
        if(std::abs(th_a) < theta_gate && std::abs(y_w - y_ref) < pos_gate && score > score_a)
        {
            score_a = score;
            best_a = (int)i;
            dpsi_a = th_a;
        }

        // 벽 B 후보: 로봇 y축 평행(전방 벽), x_ref 근방
        double th_b = wrapPi(alignLineAngle(theta, M_PI/2.0) - M_PI/2.0);
        double x_w = -L.c * L.n.x();
        if(std::abs(th_b) < theta_gate && std::abs(x_w - x_ref) < pos_gate && score > score_b)
        {
            score_b = score;
            best_b = (int)i;
            dpsi_b = th_b;
        }
    }

    if(best_a < 0 || best_b < 0 || best_a == best_b)
    {
        set_status(QString::asprintf("[CORNER] corner not found (side wall: %s, front wall: %s)",
                                     best_a >= 0 ? "OK" : "X", best_b >= 0 ? "OK" : "X"));
        return;
    }

    const auto& LA = lines[best_a];
    const auto& LB = lines[best_b];

    // 실제 직교 코너인지 확인 (라인 방향은 180° 대칭 → 사잇각을 [0, 90°]로)
    double th_ab = std::abs(wrapPi(std::atan2(LA.dir.y(), LA.dir.x()) - std::atan2(LB.dir.y(), LB.dir.x())));
    if(th_ab > M_PI/2.0)
    {
        th_ab = M_PI - th_ab;
    }
    if(std::abs(th_ab - M_PI/2.0) > deg2rad(3.0))
    {
        set_status(QString::asprintf("[CORNER] walls not orthogonal (%.1f deg)", th_ab * R2D));
        return;
    }

    // yaw: 두 벽에서 각각 추정 → 길이 가중 평균
    double dpsi = (dpsi_a * LA.length + dpsi_b * LB.length) / (LA.length + LB.length);

    // 관측→기대 강체변환의 병진: R(-dpsi) 회전 후의 벽 위치와 기준 위치의 차
    // (라인은 점 회전 p'=Rp에 대해 n'=Rn, c'=c 로 변환)
    Eigen::Rotation2Dd Rc(-dpsi);
    Eigen::Vector2d nA = Rc * LA.n;
    Eigen::Vector2d nB = Rc * LB.n;
    double y_w = -LA.c * nA.y();
    double x_w = -LB.c * nB.x();

    double dx = x_w - x_ref;
    double dy = y_w - y_ref;

    // 뷰어 표시용: 두 벽 포인트 합
    {
        std::lock_guard<std::mutex> lock(line_mtx);
        line_pts = LA.pts;
        line_pts.insert(line_pts.end(), LB.pts.begin(), LB.pts.end());
        cnt_line = 0;
    }

    // line_matching과 동일한 켤레변환 서보(sim 4/4 수렴 검증된 패턴)에 병진 성분 추가.
    // 보정 = 관측을 기대로 옮기는 변환: 회전 -dpsi, 병진 (x_ref - x_w, y_ref - y_w) = (-dx, -dy)
    // 켤레는 base TF(B) 기준 (CALIB_new = D*B*O → O_new = B^-1*D*B*O)
    double alpha = 0.1;
    Sophus::SE3d Delta_robot(Sophus::SO3d::exp(Eigen::Vector3d(0.0, 0.0, -alpha * dpsi)),
                             Eigen::Vector3d(-alpha * dx, -alpha * dy, 0.0));
    Sophus::SE3d B = Sophus::SE3d::fitToSE3(config->get_lidar_origin_tf(0));
    Sophus::SE3d O_new = B.inverse() * Delta_robot * B * Sophus::SE3d::fitToSE3(config->get_lidar_tf_offset(0));
    config->set_lidar_tf_offset(0, O_new.matrix());

    bool ok = std::abs(dpsi) * R2D < 0.1 && std::abs(dx) < 0.005 && std::abs(dy) < 0.005;
    set_status(QString::asprintf("[CORNER] %sdpsi: %.3f deg, dx: %+.1f mm, dy: %+.1f mm",
                                 ok ? "[OK] " : "", dpsi * R2D, dx * 1e3, dy * 1e3));
}


// ============================ G2: 공유 맵 기반 검증 ============================
// SLAMNAV2 맵의 cloud.csv(점군, "x,y,z,intensity,...") 를 2D 점군으로 로드.
// 맵이 점유격자가 아니라 점군이라 기존 KD-tree/ICP 자산을 그대로 재사용한다.
bool AUTO_CALIB::load_shared_map(const QString& csv_path)
{
    QFile f(csv_path);
    if(!f.open(QIODevice::ReadOnly | QIODevice::Text))
    {
        printf(COLOR_RED "[MAP] cannot open %s\n" COLOR_WHITE, csv_path.toLocal8Bit().data());
        set_status("[MAP] load failed (cannot open file)");
        return false;
    }

    std::vector<Eigen::Vector2d> pts;
    pts.reserve(100000);

    QTextStream in(&f);
    int line_no = 0;
    int bad = 0;
    while(!in.atEnd())
    {
        QString line = in.readLine();
        ++line_no;
        if(line.isEmpty())
        {
            continue;
        }

        QStringList tok = line.split(',');
        if(tok.size() < 2)
        {
            ++bad;
            continue;
        }

        bool ok_x = false, ok_y = false;
        double x = tok[0].toDouble(&ok_x);
        double y = tok[1].toDouble(&ok_y);
        if(!ok_x || !ok_y || !std::isfinite(x) || !std::isfinite(y))
        {
            ++bad;    // 헤더 줄이나 손상 줄은 건너뜀
            continue;
        }
        pts.emplace_back(x, y);
    }
    f.close();

    if(pts.size() < 100)
    {
        printf(COLOR_RED "[MAP] too few points (%zu) in %s\n" COLOR_WHITE, pts.size(), csv_path.toLocal8Bit().data());
        set_status(QString::asprintf("[MAP] load failed (only %zu points)", pts.size()));
        return false;
    }

    // 새 인덱스를 락 밖에서 완성한 뒤 스냅샷만 교체 (교체 순간만 락)
    auto idx = std::make_shared<MAP_INDEX>();
    idx->cloud.pts = pts;
    idx->tree.reset(new KD_TREE_EIGEN_2D(2, idx->cloud, nanoflann::KDTreeSingleIndexAdaptorParams(10)));
    idx->tree->buildIndex();

    {
        std::lock_guard<std::mutex> lock(map_mtx);
        map_index = idx;

        // 맵이 바뀌면 이전 맵 기준의 정합/표본은 전부 무효.
        // (남겨두면 맵 A에서 채집한 포즈가 맵 B 결과와 섞여 잘못된 보정이 캘리브에 커밋됨)
        map_fit_valid = false;
        map_seed_pose = Eigen::Vector3d::Zero();
        captured_poses.clear();
    }

    printf(COLOR_GREEN "[MAP] loaded %zu points (%d bad lines) from %s\n" COLOR_WHITE,
           pts.size(), bad, csv_path.toLocal8Bit().data());
    set_status(QString::asprintf("[MAP] loaded %zu points", pts.size()));
    return true;
}

bool AUTO_CALIB::has_shared_map()
{
    std::lock_guard<std::mutex> lock(map_mtx);
    return map_index != nullptr;
}

size_t AUTO_CALIB::get_shared_map_size()
{
    std::shared_ptr<const MAP_INDEX> idx;
    {
        std::lock_guard<std::mutex> lock(map_mtx);
        idx = map_index;
    }
    return idx ? idx->cloud.pts.size() : 0;
}

bool AUTO_CALIB::try_get_shared_map(std::vector<Eigen::Vector2d>& pts)
{
    std::shared_ptr<const MAP_INDEX> idx;
    {
        std::lock_guard<std::mutex> lock(map_mtx);
        idx = map_index;
    }
    if(!idx)
    {
        return false;
    }
    pts = idx->cloud.pts;   // 복사는 락 밖에서
    return true;
}

void AUTO_CALIB::set_map_seed_pose(const Eigen::Vector3d& xy_yaw)
{
    std::lock_guard<std::mutex> lock(map_mtx);
    map_seed_pose = xy_yaw;
    map_fit_valid = false;   // 재시드 시 이전 정합 결과 무효화
}

bool AUTO_CALIB::try_get_map_pose(Eigen::Vector3d& pose)
{
    std::lock_guard<std::mutex> lock(map_mtx);
    if(!map_fit_valid)
    {
        return false;
    }
    pose = map_fit_pose;
    return true;
}

// 로봇 프레임(CALIB 적용) 2D 스캔 취득
std::vector<Eigen::Vector2d> AUTO_CALIB::get_scan_robot_frame(int lidar_idx)
{
    std::vector<Eigen::Vector2d> out;
    RAW_PT_XYZR scan = lidar->get_cur_scan(lidar_idx);
    if(scan.pt.empty())
    {
        return out;
    }

    Eigen::Matrix4d tf = config->get_lidar_calib_tf(lidar_idx);
    Eigen::Matrix3d R = tf.block<3,3>(0,0);
    Eigen::Vector3d t = tf.block<3,1>(0,3);

    out.reserve(scan.pt.size());
    for(const auto& p : scan.pt)
    {
        Eigen::Vector3d P = R * Eigen::Vector3d(p.x, p.y, 0.0) + t;
        out.emplace_back(P.x(), P.y());
    }
    return out;
}

// 로봇 프레임 스캔을 맵에 정합(2D, x/y/yaw). seed 근방에서만 탐색하므로 전역 탐색 아님.
// 반환 pose = 정합된 맵 상 로봇 포즈. rms/inlier = 정합 품질.
AUTO_CALIB::MAP_FIT AUTO_CALIB::fit_scan_to_map(const std::vector<Eigen::Vector2d>& pts_robot,
                                                const Eigen::Vector3d& seed_pose)
{
    MAP_FIT res;
    if(pts_robot.size() < 50)
    {
        return res;
    }

    // 스냅샷만 락 안에서 받고, 40 iter ICP는 락 밖에서 수행
    // (락을 통째로 잡으면 UI 스레드가 매 틱 수십 ms 블록됨 — 실측 확인)
    std::shared_ptr<const MAP_INDEX> idx;
    {
        std::lock_guard<std::mutex> lock(map_mtx);
        idx = map_index;
    }
    if(!idx || idx->cloud.pts.empty() || !idx->tree)
    {
        return res;
    }

    const KD_TREE_EIGEN_2D& tree = *idx->tree;
    const std::vector<Eigen::Vector2d>& map_pts = idx->cloud.pts;

    Eigen::Vector3d pose = seed_pose;   // (x, y, yaw)

    const int max_iter = 40;
    const double gate_far = 0.5;        // 초반 대응 게이트 [m]
    const double gate_near = 0.2;       // 후반 게이트
    double lambda = 1e-3;
    double last_rms = 0.;
    int used = 0;
    bool converged = false;

    for(int iter = 0; iter < max_iter; ++iter)
    {
        const double c = std::cos(pose.z());
        const double s = std::sin(pose.z());
        const double gate = (iter < 8) ? gate_far : gate_near;
        const double gate_sq = gate * gate;

        // 정규방정식 H dx = -g  (dx = [dx, dy, dyaw])
        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        Eigen::Vector3d g = Eigen::Vector3d::Zero();
        double err_sq = 0.;
        used = 0;

        for(const auto& p : pts_robot)
        {
            // 로봇 프레임 → 맵 프레임
            Eigen::Vector2d q(pose.x() + c * p.x() - s * p.y(),
                              pose.y() + s * p.x() + c * p.y());

            unsigned int nn_idx = 0;
            double nn_d2 = 0.;
            double query[2] = {q.x(), q.y()};
            if(tree.knnSearch(&query[0], 1, &nn_idx, &nn_d2) == 0)
            {
                continue;
            }
            if(nn_d2 > gate_sq)
            {
                continue;
            }

            const Eigen::Vector2d& m = map_pts[nn_idx];
            Eigen::Vector2d r = q - m;

            // d(q)/d(yaw) = R'(yaw) * p
            Eigen::Vector2d dq_dyaw(-s * p.x() - c * p.y(),
                                     c * p.x() - s * p.y());

            Eigen::Matrix<double, 2, 3> J;
            J(0,0) = 1.; J(0,1) = 0.; J(0,2) = dq_dyaw.x();
            J(1,0) = 0.; J(1,1) = 1.; J(1,2) = dq_dyaw.y();

            H += J.transpose() * J;
            g += J.transpose() * r;
            err_sq += r.squaredNorm();
            ++used;
        }

        if(used < 50)
        {
            break;
        }

        last_rms = std::sqrt(err_sq / used);

        Eigen::Matrix3d H_damped = H;
        for(int i = 0; i < 3; ++i)
        {
            H_damped(i, i) += lambda * (H(i, i) + 1e-9);
        }

        Eigen::Vector3d dx = H_damped.ldlt().solve(-g);
        if(!dx.allFinite())
        {
            break;
        }

        pose += dx;
        pose.z() = std::atan2(std::sin(pose.z()), std::cos(pose.z()));

        if(dx.head<2>().norm() < 1e-6 && std::abs(dx.z()) < 1e-7)
        {
            converged = true;
            break;
        }
    }

    if(used < 50)
    {
        return res;
    }

    const double inlier = (double)used / (double)pts_robot.size();

    // 성공 판정에는 rms와 inlier 비율이 둘 다 필요하다.
    // - rms만 보면 통과하는 오정합이 실재: 90deg 틀린 포즈가 스캔의 15%(108/720점)만
    //   맞추면서 rms 40mm로 50mm 한계를 통과한다(sim 실측). 소수의 점만 잘 맞춘 것.
    // - inlier가 판별자: 정답 100% vs 오답 15~22%로 확연히 갈린다.
    // 동적 환경(사람/파렛트)을 감안해 바닥선은 50%.
    const double inlier_floor = 0.5;
    if(!converged || last_rms > config->get_threshold_icp_fitness_m() || inlier < inlier_floor)
    {
        return res;
    }

    res.ok = true;
    res.pose = pose;
    res.rms = last_rms;
    res.inlier = inlier;
    res.used = used;
    return res;
}

// 현재 정합 포즈를 4방위 표본으로 채집 (품질 게이트 통과 시에만)
// 맵이 조밀하면 잘못 수렴한 해도 대응점은 넉넉히 잡혀 ok=true가 되므로,
// 채집 단계에서 rms로 한 번 더 거른다 — 오염된 표본 하나가 e 추정 전체를 망침.
bool AUTO_CALIB::capture_map_pose(QString& reason)
{
    std::lock_guard<std::mutex> lock(map_mtx);
    if(!map_fit_valid)
    {
        reason = "아직 정합 결과가 없습니다 (수렴 대기)";
        return false;
    }

    const double rms_limit = config->get_threshold_icp_fitness_m();
    if(map_fit_rms > rms_limit)
    {
        reason = QString::asprintf("정합 품질 미달: rms %.1f mm > %.1f mm (seed/위치 확인)",
                                   map_fit_rms * 1e3, rms_limit * 1e3);
        return false;
    }

    // 같은 방위 중복 채집 거부: 중복 표본은 관측을 늘리지 않으면서 LSQ를 정칙으로 만들어
    // 모델 잔차를 0으로 위장시킨다(위생검사 무력화). 방위가 실제로 바뀐 뒤 채집해야 함.
    for(const auto& p : captured_poses)
    {
        double d = std::abs(std::atan2(std::sin(map_fit_pose.z() - p.z()),
                                       std::cos(map_fit_pose.z() - p.z())));
        if(d < deg2rad(10.0))
        {
            reason = QString::asprintf("직전 표본과 방위가 %.1f deg 차이뿐입니다.\n"
                                       "제자리에서 회전한 뒤(권장 90deg) 재수렴을 확인하고 채집하세요.",
                                       d * R2D);
            return false;
        }
    }

    captured_poses.push_back(map_fit_pose);
    return true;
}

int AUTO_CALIB::get_captured_pose_count()
{
    std::lock_guard<std::mutex> lock(map_mtx);
    return (int)captured_poses.size();
}

void AUTO_CALIB::clear_captured_poses()
{
    std::lock_guard<std::mutex> lock(map_mtx);
    captured_poses.clear();
}

// t_i = t_r - R(theta_i) * e  를 [t_r, e] 4미지수 최소제곱으로 풀이.
// 표본 3개 이상 + 방위가 서로 충분히 달라야 함(전부 같은 방위면 특이).
// residual_m: 모델 부적합도 — 로봇이 방위 전환 중 실제로 이동했으면 크게 나옴(자체 위생검사).
bool AUTO_CALIB::solve_common_mode_translation(Eigen::Vector2d& e, Eigen::Vector2d& t_r,
                                               double& residual_m, double& cond_no)
{
    std::vector<Eigen::Vector3d> poses;
    {
        std::lock_guard<std::mutex> lock(map_mtx);
        poses = captured_poses;
    }

    if((int)poses.size() < 3)
    {
        return false;
    }

    // 방위 다양성 확인: 서로 다른 방위쌍이 최소 하나는 30도 이상 벌어져야 관측 가능
    double max_sep = 0.;
    for(size_t i = 0; i < poses.size(); ++i)
    {
        for(size_t j = i + 1; j < poses.size(); ++j)
        {
            double d = std::abs(std::atan2(std::sin(poses[i].z() - poses[j].z()),
                                           std::cos(poses[i].z() - poses[j].z())));
            max_sep = std::max(max_sep, d);
        }
    }
    if(max_sep < deg2rad(30.0))
    {
        return false;
    }

    const int n = (int)poses.size();
    Eigen::MatrixXd A(2 * n, 4);
    Eigen::VectorXd b(2 * n);
    A.setZero();

    for(int i = 0; i < n; ++i)
    {
        const double c = std::cos(poses[i].z());
        const double s = std::sin(poses[i].z());

        A(2*i + 0, 0) = 1.0;
        A(2*i + 1, 1) = 1.0;
        // -R(theta)
        A(2*i + 0, 2) = -c;  A(2*i + 0, 3) =  s;
        A(2*i + 1, 2) = -s;  A(2*i + 1, 3) = -c;

        b(2*i + 0) = poses[i].x();
        b(2*i + 1) = poses[i].y();
    }

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::Vector4d sol = svd.solve(b);
    if(!sol.allFinite())
    {
        return false;
    }

    // 조건수: 방위가 몰려 있으면(예: 0/30/30) 포즈 잡음이 e로 몇 배 증폭된다.
    // 4x90도 배치면 1.0. 잔차만으로는 이 위험이 드러나지 않으므로 함께 보고.
    const auto& sv = svd.singularValues();
    cond_no = (sv(sv.size() - 1) > 1e-12) ? (sv(0) / sv(sv.size() - 1))
                                          : std::numeric_limits<double>::infinity();

    t_r = sol.head<2>();
    e = sol.tail<2>();
    residual_m = std::sqrt((A * sol - b).squaredNorm() / (2 * n));
    return true;
}

// common-mode 병진오차 e를 전 라이다에 동일 보정(로봇 프레임 -e 평행이동).
// 켤레변환 패턴은 line/corner 서보와 동일.
void AUTO_CALIB::apply_common_mode_translation(const Eigen::Vector2d& e)
{
    Sophus::SE3d Delta_robot(Sophus::SO3d(), Eigen::Vector3d(-e.x(), -e.y(), 0.0));

    for(int idx = 0; idx < config->get_lidar_sensor_num(); ++idx)
    {
        // CALIB = B*O 이고 목표는 CALIB_new = D*B*O 이므로 O_new = B^-1*D*B*O.
        // 즉 켤레는 base TF(B)로 해야 한다. CALIB(=B*O)로 켤레하면 실제 이동량이
        // OFFSET 자신의 회전만큼 돌아가고, 마운트 회전이 OFFSET에 들어있는 설정에선 부호까지 뒤집힘.
        Sophus::SE3d B = Sophus::SE3d::fitToSE3(config->get_lidar_origin_tf(idx));
        Sophus::SE3d O = Sophus::SE3d::fitToSE3(config->get_lidar_tf_offset(idx));
        Sophus::SE3d O_new = B.inverse() * Delta_robot * B * O;
        config->set_lidar_tf_offset(idx, O_new.matrix());
    }

    printf(COLOR_GREEN "[MAP] applied common-mode translation (%.1f, %.1f) mm to all lidars\n" COLOR_WHITE,
           -e.x() * 1e3, -e.y() * 1e3);
}

void AUTO_CALIB::run_map_check()
{
    if(!has_shared_map())
    {
        set_status("[MAP] load a map first");
        return;
    }

    if(map_thread == nullptr)
    {
        map_stop_flag = false;
        map_thread = new std::thread(&AUTO_CALIB::map_check_loop, this);
    }
}

void AUTO_CALIB::stop_map_check()
{
    map_stop_flag = true;

    if(map_thread != nullptr)
    {
        map_thread->join();
        delete map_thread;
        map_thread = nullptr;
    }
}

// 라이다 개별 해 vs 통합 해를 함께 산출한다.
// - 통합 rms: 이 로봇이 공유 맵에 얼마나 맞는가 (절차 §3의 4방위 기록값)
// - L0/L1 포즈 불일치: 두 라이다가 서로 다른 로봇 포즈를 주장 = lidar↔lidar extrinsic 불일치.
//   맵 정합은 rigid 성분을 포즈로 흡수하므로, 이 불일치가 남으면 L2L 문제로 특정된다.
// 정지 요청에 빠르게 반응하도록 잘게 나눠 대기
// (통짜 sleep이면 stop_map_check()의 join이 UI 스레드를 그만큼 붙잡음)
void AUTO_CALIB::map_sleep_ms(int total_ms)
{
    const int step = 20;
    for(int t = 0; t < total_ms && !map_stop_flag; t += step)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(step));
    }
}

void AUTO_CALIB::map_check_loop()
{
    printf(COLOR_WHITE "[MAP] scan-to-map check started\n" COLOR_WHITE);

    while(!map_stop_flag)
    {
        Eigen::Vector3d seed;
        {
            std::lock_guard<std::mutex> lock(map_mtx);
            seed = map_seed_pose;
        }

        std::vector<Eigen::Vector2d> s0 = get_scan_robot_frame(0);
        std::vector<Eigen::Vector2d> s1;
        if(config->get_lidar_sensor_num() > 1)
        {
            s1 = get_scan_robot_frame(1);
        }

        std::vector<Eigen::Vector2d> all = s0;
        all.insert(all.end(), s1.begin(), s1.end());

        MAP_FIT f_all = fit_scan_to_map(all, seed);

        // 4방위 절차는 제자리 90도 회전을 반복한다. 90도 돌면 스캔이 정합 basin을 완전히
        // 벗어나 트래킹이 끊기고, seed가 직전 포즈에 묶여 스스로는 영영 재획득하지 못한다
        // (체크박스를 껐다 켜서 재시드해야 했음). 절차가 예상하는 회전각을 가설로 재시도.
        if(!f_all.ok)
        {
            const double hypo[] = {M_PI/2.0, -M_PI/2.0, M_PI};
            for(double dh : hypo)
            {
                Eigen::Vector3d s2 = seed;
                s2.z() = std::atan2(std::sin(seed.z() + dh), std::cos(seed.z() + dh));
                MAP_FIT f2 = fit_scan_to_map(all, s2);
                if(f2.ok)
                {
                    f_all = f2;
                    printf(COLOR_WHITE "[MAP] re-locked after %+.0f deg rotation\n" COLOR_WHITE, dh * R2D);
                    break;
                }
                if(map_stop_flag)
                {
                    break;
                }
            }
        }

        if(!f_all.ok)
        {
            // 실패 시 직전 성공 포즈를 무효화해야 한다. 남겨두면 4방위 채집이
            // 같은 포즈를 중복 기록하고, 중복 표본은 LSQ를 정칙(4식 4미지수)으로 만들어
            // 모델 잔차가 0.000으로 나오며 오염된 e가 "완벽"으로 보고됨.
            {
                std::lock_guard<std::mutex> lock(map_mtx);
                map_fit_valid = false;
            }
            set_status("[MAP] fit failed (check seed pose / scan)");
            map_sleep_ms(200);
            continue;
        }

        // 수렴한 해를 다음 프레임 seed로 (정지 검증이므로 트래킹으로 락 유지)
        {
            std::lock_guard<std::mutex> lock(map_mtx);
            map_seed_pose = f_all.pose;
            map_fit_pose = f_all.pose;
            map_fit_rms = f_all.rms;
            map_fit_valid = true;
        }

        // 통합 해를 seed로 각 라이다 단독 정합 → 두 해의 불일치가 L2L 신호
        MAP_FIT f0 = fit_scan_to_map(s0, f_all.pose);
        MAP_FIT f1 = s1.empty() ? MAP_FIT() : fit_scan_to_map(s1, f_all.pose);

        QString msg = QString::asprintf("[MAP] rms %.1f mm, inlier %.0f%%, pose(%.3f, %.3f, %.2f deg)",
                                        f_all.rms * 1e3, f_all.inlier * 100.0,
                                        f_all.pose.x(), f_all.pose.y(), f_all.pose.z() * R2D);

        if(f0.ok)
        {
            msg += QString::asprintf("\n  L0 rms %.1f mm (%.0f%%)", f0.rms * 1e3, f0.inlier * 100.0);
        }
        if(f1.ok)
        {
            msg += QString::asprintf(", L1 rms %.1f mm (%.0f%%)", f1.rms * 1e3, f1.inlier * 100.0);
        }

        if(f0.ok && f1.ok)
        {
            double d_xy = (f1.pose.head<2>() - f0.pose.head<2>()).norm() * 1e3;
            double d_yaw = std::atan2(std::sin(f1.pose.z() - f0.pose.z()),
                                      std::cos(f1.pose.z() - f0.pose.z())) * R2D;
            bool l2l_ok = d_xy < 20.0 && std::abs(d_yaw) < 0.3;
            msg += QString::asprintf("\n  L0-L1 pose gap: %.1f mm, %.2f deg %s",
                                     d_xy, d_yaw, l2l_ok ? "[OK]" : "[WARN: L2L extrinsic]");
        }

        set_status(msg);
        map_sleep_ms(200);
    }

    printf(COLOR_WHITE "[MAP] scan-to-map check stopped\n" COLOR_WHITE);
}


QString AUTO_CALIB::get_status_str()
{
    std::lock_guard<std::mutex> lock(status_mtx);
    return status_str;
}

void AUTO_CALIB::set_status(const QString& s)
{
    std::lock_guard<std::mutex> lock(status_mtx);
    status_str = s;
}

std::vector<Eigen::Vector2d> AUTO_CALIB::get_line_pts()
{
    std::lock_guard<std::mutex> lock(line_mtx);

    ++cnt_line;
    if(cnt_line > 2)
    {
        line_pts.clear();
        return std::vector<Eigen::Vector2d>();
    }
    return line_pts;
}

void AUTO_CALIB::stop_lidar_cam_calib()
{
    lidar_cam_stop_flag = true;

    if(lidar_cam_thread != nullptr)
    {
        lidar_cam_thread->join();
        delete lidar_cam_thread;
        lidar_cam_thread = nullptr;
    }
}

void AUTO_CALIB::run_lidar_cam_calib(int lidar_idx, int cam_idx)
{
    if(cam == nullptr)
    {
        printf(COLOR_RED "[AUTO_CALIB] cam is not set\n" COLOR_WHITE);
        return;
    }

    if(lidar_idx >= config->get_lidar_sensor_num() || lidar_idx < 0)
    {
        printf(COLOR_RED "[AUTO_CALIB] invalid lidar index: %d\n" COLOR_WHITE, lidar_idx);
        return;
    }

    if(cam_idx >= config->get_cam_sensor_num() || cam_idx < 0)
    {
        printf(COLOR_RED "[AUTO_CALIB] invalid cam index: %d\n" COLOR_WHITE, cam_idx);
        return;
    }

    lidar_cam_lidar_idx = lidar_idx;
    lidar_cam_cam_idx = cam_idx;

    if(lidar_cam_thread == nullptr)
    {
        lidar_cam_stop_flag = false;
        lidar_cam_thread = new std::thread(&AUTO_CALIB::lidar_cam_icp_loop, this);
    }
}

void AUTO_CALIB::lidar_cam_icp_loop()
{
    printf(COLOR_WHITE "[AUTO_CALIB] LiDAR-Camera ICP calibration started (lidar=%d, cam=%d)\n" COLOR_WHITE,
           lidar_cam_lidar_idx, lidar_cam_cam_idx);

    while(!lidar_cam_stop_flag)
    {
        lidar_cam_icp(lidar_cam_lidar_idx, lidar_cam_cam_idx);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    printf(COLOR_WHITE "[AUTO_CALIB] LiDAR-Camera ICP calibration stopped\n" COLOR_WHITE);
}

bool AUTO_CALIB::lidar_cam_icp(int lidar_idx, int cam_idx)
{
    // Get LiDAR scan
    RAW_PT_XYZR lidar_scan;
    if(!lidar->try_get_cur_scan_by_idx(lidar_scan, lidar_idx))
    {
        return false;
    }

    // Get camera depth point cloud
    auto& depth_que = cam->get_depth_que();
    if(cam_idx >= (int)depth_que.size())
    {
        return false;
    }

    RAW_PT_XYZR cam_pts;
    if(!depth_que[cam_idx].try_pop(cam_pts))
    {
        return false;
    }

    if(lidar_scan.pt.size() < 100 || cam_pts.pt.size() < 100)
    {
        printf(COLOR_YELLOW "[AUTO_CALIB] Not enough points (lidar=%zu, cam=%zu)\n" COLOR_WHITE,
               lidar_scan.pt.size(), cam_pts.pt.size());
        return false;
    }

    // Get current transforms
    Eigen::Matrix4d tf_lidar = config->get_lidar_calib_tf(lidar_idx);
    Eigen::Matrix4d tf_cam = config->get_cam_calib_tf(cam_idx);

    // Transform LiDAR points to global frame (target)
    std::vector<Eigen::Vector3d> lidar_pts_global;
    lidar_pts_global.reserve(lidar_scan.pt.size());
    for(const auto& p : lidar_scan.pt)
    {
        Eigen::Vector3d pt(p.x, p.y, p.z);
        Eigen::Vector3d pt_global = tf_lidar.block<3,3>(0,0) * pt + tf_lidar.block<3,1>(0,3);
        lidar_pts_global.push_back(pt_global);
    }

    // Transform camera points to global frame (source)
    std::vector<Eigen::Vector3d> cam_pts_global;
    cam_pts_global.reserve(cam_pts.pt.size());
    for(const auto& p : cam_pts.pt)
    {
        Eigen::Vector3d pt(p.x, p.y, p.z);
        Eigen::Vector3d pt_global = tf_cam.block<3,3>(0,0) * pt + tf_cam.block<3,1>(0,3);
        cam_pts_global.push_back(pt_global);
    }

    // Run 6-DOF ICP
    ICP_Result icp_result = icp_3d(cam_pts_global, lidar_pts_global,
                                    Eigen::Matrix4d::Identity(),
                                    50,     // max_iterations
                                    1e-6,   // convergence_threshold
                                    0.3);   // max_correspondence_dist

    // final_error는 가중평균 제곱잔차(m²) → 0.1을 선형 m처럼 비교하면 실제 RMS 31.6cm까지 통과시킴.
    // RMS 10cm 초과 미수렴 결과는 적용 거부 (아래 상태뱃지와 단위 일치)
    double reject_rms = std::sqrt(std::max(0.0, icp_result.final_error));
    if(!icp_result.converged && reject_rms > 0.1)
    {
        printf(COLOR_YELLOW "[AUTO_CALIB] ICP did not converge well (rms=%.4f m)\n" COLOR_WHITE,
               reject_rms);
        return false;
    }

    // Apply result to camera offset with smoothing
    Sophus::SE3d Delta = Sophus::SE3d::fitToSE3(icp_result.transform);
    Sophus::SE3d::Tangent d = Delta.log();

    double alpha = 0.1;  // Smoothing factor
    Sophus::SE3d Delta_update = Sophus::SE3d::exp(alpha * d);

    Sophus::SE3d T_rc = Sophus::SE3d::fitToSE3(tf_cam);
    Sophus::SE3d T_offset_delta = T_rc.inverse() * Delta_update * T_rc;

    Sophus::SE3d T_offset_old = Sophus::SE3d::fitToSE3(config->get_cam_tf_offset(cam_idx));
    Sophus::SE3d T_offset_new = T_offset_delta * T_offset_old;

    config->set_cam_tf_offset(cam_idx, T_offset_new.matrix());

    printf(COLOR_GREEN "[AUTO_CALIB] LiDAR-Camera 6DOF ICP applied (err=%.4f, iter=%d, corr=%d)\n" COLOR_WHITE,
           icp_result.final_error, icp_result.iterations, icp_result.num_correspondences);

    // final_error도 가중평균 제곱잔차(m²) → RMS(m)로 변환
    double rms = std::sqrt(std::max(0.0, icp_result.final_error));
    bool ok = icp_result.converged && rms < config->get_threshold_icp_fitness_m();
    set_status(QString::asprintf("[L2C ICP] %s rms: %.4fm, corr: %d, iter: %d%s",
                                 ok ? "[OK]" : "[WARN]", rms, icp_result.num_correspondences,
                                 icp_result.iterations, icp_result.converged ? " (converged)" : ""));

    return true;
}

ICP_Result AUTO_CALIB::icp_3d(const std::vector<Eigen::Vector3d>& source_pts,
                              const std::vector<Eigen::Vector3d>& target_pts,
                              const Eigen::Matrix4d& initial_guess,
                              int max_iterations,
                              double convergence_threshold,
                              double max_correspondence_dist)
{
    ICP_Result result;
    result.transform = initial_guess;
    result.final_error = std::numeric_limits<double>::max();
    result.iterations = 0;
    result.num_correspondences = 0;
    result.converged = false;

    if(source_pts.size() < 50 || target_pts.size() < 50)
    {
        printf(COLOR_YELLOW "[ICP_3D] Not enough points (src=%zu, tgt=%zu)\n" COLOR_WHITE,
               source_pts.size(), target_pts.size());
        return result;
    }

    // Build KD-tree from target points
    EIGEN_CLOUD tree_cloud;
    tree_cloud.pts = target_pts;
    std::unique_ptr<KD_TREE_EIGEN> tree(new KD_TREE_EIGEN(3, tree_cloud, nanoflann::KDTreeSingleIndexAdaptorParams(10)));
    tree->buildIndex();

    // Prepare index list for random sampling
    std::vector<int> idx_list(source_pts.size());
    std::iota(idx_list.begin(), idx_list.end(), 0);

    // Current transformation (accumulated delta)
    Sophus::SE3d T_current = Sophus::SE3d::fitToSE3(initial_guess);

    // Optimization parameters
    double lambda = 1.0;
    double last_err = std::numeric_limits<double>::max();
    const int max_features = std::min(3000, (int)source_pts.size());
    const double max_dist_sq = max_correspondence_dist * max_correspondence_dist;

    for(int iter = 0; iter < max_iterations; iter++)
    {
        result.iterations = iter + 1;

        // Shuffle with proper random engine
        std::shuffle(idx_list.begin(), idx_list.end(), rng_);

        Eigen::Matrix3d R_curr = T_current.rotationMatrix();
        Eigen::Vector3d t_curr = T_current.translation();

        // Collect correspondences and compute Jacobians
        std::vector<COST_JACOBIAN_6DOF> correspondences;
        correspondences.reserve(max_features);
        std::vector<double> costs;
        costs.reserve(max_features);

        for(int idx : idx_list)
        {
            if((int)correspondences.size() >= max_features) break;

            // Transform source point
            Eigen::Vector3d p_src = source_pts[idx];
            Eigen::Vector3d p_transformed = R_curr * p_src + t_curr;

            // Find nearest neighbor
            std::vector<unsigned int> nn_idx(1);
            std::vector<double> nn_dist_sq(1);
            double query[3] = {p_transformed.x(), p_transformed.y(), p_transformed.z()};
            tree->knnSearch(query, 1, nn_idx.data(), nn_dist_sq.data());

            // Distance gate (using squared distance correctly)
            double adaptive_gate = (iter < 5) ? max_dist_sq : max_dist_sq * 0.25;
            if(nn_dist_sq[0] > adaptive_gate) continue;

            Eigen::Vector3d p_tgt = tree_cloud.pts[nn_idx[0]];

            // Residual: r = p_transformed - p_tgt
            Eigen::Vector3d residual = p_transformed - p_tgt;
            double cost = residual.norm();

            // Jacobian: dr/d(tx,ty,tz,rx,ry,rz)
            // p_transformed = R * p_src + t
            // dr/dt = I (3x3)
            // dr/dR = ... using Lie algebra: dr/d(theta) = -[R*p_src]_x
            Eigen::Vector3d Rp = R_curr * p_src;

            COST_JACOBIAN_6DOF cj;
            cj.cost = cost;
            cj.weight = 1.0;
            cj.residual = residual;

            // Jacobian matrix [3 x 6]: [dr/dtx, dr/dty, dr/dtz, dr/drx, dr/dry, dr/drz]
            cj.jacobian.setZero();

            // Translation part: dr/dt = I
            cj.jacobian(0, 0) = 1.0;  // dr_x/dtx
            cj.jacobian(1, 1) = 1.0;  // dr_y/dty
            cj.jacobian(2, 2) = 1.0;  // dr_z/dtz

            // Rotation part: dr/d(theta) = -skew(R*p_src)
            // skew(v) = [0, -vz, vy; vz, 0, -vx; -vy, vx, 0]
            cj.jacobian(0, 3) = 0.0;
            cj.jacobian(0, 4) = Rp.z();
            cj.jacobian(0, 5) = -Rp.y();

            cj.jacobian(1, 3) = -Rp.z();
            cj.jacobian(1, 4) = 0.0;
            cj.jacobian(1, 5) = Rp.x();

            cj.jacobian(2, 3) = Rp.y();
            cj.jacobian(2, 4) = -Rp.x();
            cj.jacobian(2, 5) = 0.0;

            correspondences.push_back(cj);
            costs.push_back(cost);
        }

        result.num_correspondences = correspondences.size();

        if(correspondences.size() < 30)
        {
            printf(COLOR_YELLOW "[ICP_3D] Iter %d: Not enough correspondences (%zu)\n" COLOR_WHITE,
                   iter, correspondences.size());
            break;
        }

        // Robust weighting using t-distribution (MAD-based)
        std::vector<double> sorted_costs = costs;
        std::nth_element(sorted_costs.begin(), sorted_costs.begin() + sorted_costs.size()/2, sorted_costs.end());
        double mu = sorted_costs[sorted_costs.size()/2];

        std::vector<double> deviations(costs.size());
        for(size_t i = 0; i < costs.size(); i++)
        {
            deviations[i] = std::abs(costs[i] - mu);
        }
        std::nth_element(deviations.begin(), deviations.begin() + deviations.size()/2, deviations.end());
        double sigma = std::max(deviations[deviations.size()/2] * 1.4826, 1e-6);  // MAD to std approximation

        const double nu = 5.0;  // t-distribution degrees of freedom
        for(auto& cj : correspondences)
        {
            double z = (cj.cost - mu) / sigma;
            cj.weight = (nu + 1.0) / (nu + z * z);
        }

        // Build normal equation: H * dx = -g
        // H = sum(w * J^T * J), g = sum(w * J^T * r)
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
        double err = 0.0;
        double w_sum = 0.0;

        for(const auto& cj : correspondences)
        {
            H += cj.weight * cj.jacobian.transpose() * cj.jacobian;
            g += cj.weight * cj.jacobian.transpose() * cj.residual;
            err += cj.weight * cj.residual.squaredNorm();
            w_sum += cj.weight;
        }

        err = err / std::max(w_sum, 1e-12);

        // Levenberg-Marquardt damping
        Eigen::Matrix<double, 6, 6> H_damped = H;
        for(int i = 0; i < 6; i++)
        {
            H_damped(i, i) += lambda * (H(i, i) + 1e-6);
        }

        // Solve for update
        Eigen::Matrix<double, 6, 1> dx = H_damped.ldlt().solve(-g);

        // Check for valid solution
        if(!dx.allFinite())
        {
            printf(COLOR_YELLOW "[ICP_3D] Iter %d: Invalid solution, increasing lambda\n" COLOR_WHITE, iter);
            lambda *= 10.0;
            continue;
        }

        // Update lambda based on error change
        if(err < last_err)
        {
            lambda = std::max(lambda * 0.5, 1e-7);
        }
        else
        {
            lambda = std::min(lambda * 2.0, 1e7);
        }
        last_err = err;
        result.final_error = err;

        // Apply update using Sophus (SE3 tangent = [translation, rotation] — dx 순서 그대로)
        // 기존 스왑(twist << dx(3..5), dx(0..2))은 회전량이 병진 슬롯에 들어가 매 iter 업데이트 오염
        Sophus::SE3d delta = Sophus::SE3d::exp(dx);
        T_current = delta * T_current;

        // Convergence check
        double max_update = dx.cwiseAbs().maxCoeff();
        if(max_update < convergence_threshold)
        {
            result.converged = true;
            printf(COLOR_GREEN "[ICP_3D] Converged at iter %d (err=%.6f, correspondences=%zu)\n" COLOR_WHITE,
                   iter, err, correspondences.size());
            break;
        }
    }

    result.transform = T_current.matrix();

    if(!result.converged)
    {
        printf(COLOR_YELLOW "[ICP_3D] Did not converge after %d iterations (err=%.6f)\n" COLOR_WHITE,
               result.iterations, result.final_error);
    }

    return result;
}
