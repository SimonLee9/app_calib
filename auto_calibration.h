#ifndef AUTO_CALIB_H
#define AUTO_CALIB_H

#include <QObject>

#include "global_defines.h"
#include "utile.h"
#include "config.h"
#include "color.h"
#include "lidar.h"
#include "cam.h"

#include <pcl/ModelCoefficients.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/io/pcd_io.h>

#include <random>
#include <numeric>

#include "line.h"



struct EIGEN_CLOUD
{
    std::vector<Eigen::Vector3d> pts;
    inline size_t kdtree_get_point_count() const
    {
        return pts.size();
    }
    inline double kdtree_get_pt(const size_t idx, const size_t dim) const
    {
        return pts[idx][dim];
    }
    template <class BBOX>
    bool kdtree_get_bbox(BBOX& bb) const
    {
        return false;
    }
};

using KD_TREE_EIGEN =
    nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double, EIGEN_CLOUD>, EIGEN_CLOUD, 3>;

// 2D 전용 (공유 맵은 z=0 평면 점군 → 2D 탐색이 더 빠르고 정확)
struct EIGEN_CLOUD_2D
{
    std::vector<Eigen::Vector2d> pts;
    inline size_t kdtree_get_point_count() const
    {
        return pts.size();
    }
    inline double kdtree_get_pt(const size_t idx, const size_t dim) const
    {
        return pts[idx][dim];
    }
    template <class BBOX>
    bool kdtree_get_bbox(BBOX& bb) const
    {
        return false;
    }
};

using KD_TREE_EIGEN_2D =
    nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double, EIGEN_CLOUD_2D>, EIGEN_CLOUD_2D, 2>;

struct COST_JACOBIAN {
    double c;
    double w;
    double rx, ry;
    double Jrx[3];
    double Jry[3];
};

struct COST_JACOBIAN_6DOF {
    double cost;
    double weight;
    Eigen::Vector3d residual;
    Eigen::Matrix<double, 3, 6> jacobian;  // 3 residuals x 6 params (tx,ty,tz,rx,ry,rz)
};

struct ICP_Result {
    Eigen::Matrix4d transform;
    double final_error;
    int iterations;
    int num_correspondences;
    bool converged;
};

// prosac param
struct ProsacParam {
    double dist_thresh = 0.10;
    int    max_iters   = 2000;
    int    min_inliers = 80;
    uint64_t seed      = 42;
    std::string file_name = "color.pcd";
};


class AUTO_CALIB : public QObject
{
    Q_OBJECT

public:
    explicit AUTO_CALIB(QObject* parent = nullptr);
    AUTO_CALIB(const AUTO_CALIB&) = delete;
    AUTO_CALIB& operator=(const AUTO_CALIB&) = delete;
    ~AUTO_CALIB();

public:
    void set_config(CONFIG* config);
    void set_lidar(LIDAR *lidar);
    void set_cam(CAM* cam);
    void stop_align();
    void run_align();
    void stop_matching();
    void run_matching(int index);
    void stop_lidar_cam_calib();
    void run_lidar_cam_calib(int lidar_idx, int cam_idx);

    void load_model(QString map_path, QString robot_path);
    void load_robot(QString& robot_path, Eigen::Isometry3d& robot_tf);
    bool try_get_model(std::vector<Eigen::Vector3d>& pts);
    bool try_get_robot(pcl::PointCloud<pcl::PointXYZ>::Ptr& ptr);
    bool try_get_tf(Eigen::Matrix4d& tf);


    std::vector<Eigen::Vector2d> line_pts;
    std::mutex line_mtx;
    std::vector<Eigen::Vector2d> get_line_pts();
    int cnt_line = 0;

    // 캘리브 스레드 → UI 상태 표시용 (수렴 오차/대응점수)
    QString get_status_str();

    // G1: align 스레드에서 벽(yaw) 대신 코너(yaw+병진) 모드로 동작
    void set_corner_mode(bool on) { corner_mode = on; }

    // G2: 공유 맵(SLAMNAV2 cloud.csv 점군) 기반 scan-to-map 검증
    bool load_shared_map(const QString& csv_path);
    bool has_shared_map();
    size_t get_shared_map_size();
    bool try_get_shared_map(std::vector<Eigen::Vector2d>& pts);
    // 초기 포즈(로봇의 맵 상 위치) 설정 후 검증 실행. 라이다별 잔차와 포즈 불일치를 산출.
    void set_map_seed_pose(const Eigen::Vector3d& xy_yaw);
    bool try_get_map_pose(Eigen::Vector3d& pose);   // 마지막 정합 포즈 (뷰어 오버레이용)
    void run_map_check();
    void stop_map_check();

    // 4방위 절차: 제자리 회전하며 방위별 정합 포즈를 모으면
    // t_i = t_r - R(theta_i)*e 관계에서 common-mode 병진오차 e를 최소제곱 복원할 수 있다.
    // (yaw 오차는 모든 방위에 동일 상수로 실려 맵만으로는 분리 불가 → 지그/코너 캘리브 담당)
    // 채집은 정합 품질 게이트를 통과할 때만 (엉뚱하게 수렴한 포즈가 e 추정을 오염시키는 것 방지)
    bool capture_map_pose(QString& reason);
    int get_captured_pose_count();
    void clear_captured_poses();
    // cond_no: 설계행렬 조건수. 4x90도면 1.0, 방위가 몰릴수록 커지고 그만큼 포즈잡음이 e로 증폭됨
    bool solve_common_mode_translation(Eigen::Vector2d& e, Eigen::Vector2d& t_r,
                                       double& residual_m, double& cond_no);
    void apply_common_mode_translation(const Eigen::Vector2d& e);


private:
    CONFIG* config = nullptr;
    LIDAR* lidar = nullptr;
    CAM* cam = nullptr;

    std::thread* lidar_cam_thread = nullptr;
    std::atomic<bool> lidar_cam_stop_flag{false};
    int lidar_cam_lidar_idx = 0;
    int lidar_cam_cam_idx = 0;

    std::mutex mtx;
    std::atomic<bool> calib_thread_flag = {false};
    std::atomic<bool> calib_done_flag = {false};
    int lidar_sensor_num = 0;
    std::vector<std::string> LIDAR_TYPE;

    std::thread* matching_thread = nullptr;
    std::atomic<bool> matching_stop_flag{false};
    Eigen::Matrix4d new_tf;

//    KD_TREE_EIGEN* tree_ptr;
//    EIGEN_CLOUD tree_cloud;

    pcl::PointCloud<pcl::PointXYZ>::Ptr tree_ptr;
    pcl::PointCloud<pcl::PointXYZ>::Ptr robot_ptr;


    std::thread* align_thread = nullptr;
    std::atomic<bool> align_stop_flag{false};
    std::atomic<bool> corner_mode{false};

    // G2 상태
    // 맵 점군과 KD-tree는 한 덩어리로 묶어 shared_ptr로 스냅샷 교체한다.
    // (tree가 cloud를 참조하므로 수명이 함께 가야 하고, 워커가 락을 짧게 잡고
    //  스냅샷만 받아간 뒤 락 없이 탐색할 수 있어 UI 정지 시간이 줄어든다)
    struct MAP_INDEX
    {
        EIGEN_CLOUD_2D cloud;
        std::unique_ptr<KD_TREE_EIGEN_2D> tree;
    };

    std::thread* map_thread = nullptr;
    std::atomic<bool> map_stop_flag{false};
    std::mutex map_mtx;                          // map_index 교체 / seed / fit 결과 보호
    std::shared_ptr<const MAP_INDEX> map_index;
    Eigen::Vector3d map_seed_pose = Eigen::Vector3d::Zero();
    Eigen::Vector3d map_fit_pose = Eigen::Vector3d::Zero();
    double map_fit_rms = 0.;
    bool map_fit_valid = false;
    std::vector<Eigen::Vector3d> captured_poses;   // 4방위 절차용


    const double param_range_distance_abs = 0.1f;
    const double param_range_distance_ratio = 0.1f;
    const size_t param_min_cluster_pts_size = 3;
    const double param_intersect_inverse_matrix_threshold = 1e-9;
    const double param_edge_min_length = 1e-3;

    const double param_angle_min_degree = 15.0f;
    const double param_angle_max_degree = 15.0f;

    struct ICP_Param
    {
        int cloud_size = 0;
        int max_iter = 50;
        int num_feature = 0;
        int max_feature_num = 1000;
        int knn_search_num = 3;
        double lambda0 = 0.1;
        double cost_threshold_sq = 0.1;
        double knn_search_range = 0.1;
        double min_range = 0.01;
        double max_range_sq = 0.4;
        double rmt_sigma = 0.01;
        double sigma_eps_sq = 1e-12;
        double t_dist_v0 = 15;
        double first_err = std::numeric_limits<double>::max();
        double last_err = std::numeric_limits<double>::max();
        double lambda = 0.1;
        double lambda_inc = 2;
        double lambda_dec = 0.3;
        double convergence = 0;
        double error_threshold = 0.2;
        double solve_eps = 1e-6;

        ICP_Param(int _cloud_size) : cloud_size(_cloud_size)
        {
            num_feature = std::min<int>(cloud_size, max_feature_num);
        }
    };


private:
    void model_to_model_icp(Eigen::Isometry3d& G);

    void icp_2d(const RAW_PT_XYZR& cloud, Eigen::Matrix4d& G);
    void auto_calibration_2d(int index);
    void auto_calibration_3d();
    void auto_align_2d();

    bool planeFrom3(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                     const Eigen::Vector3d& c, Eigen::Vector4d& pl);

    double pointPlaneAbsDist(const Eigen::Vector3d& p, const Eigen::Vector4d& pl);

    void orientPlaneToUp(Eigen::Vector4d& pl, const Eigen::Vector3d& up);

    std::vector<double> makePrior(const pcl::PointCloud<pcl::PointXYZINormal>& cloud,
                         const Eigen::Vector3d& up, bool floor_mode);

    bool prosacSegmentPlane(const pcl::PointCloud<pcl::PointXYZINormal>::Ptr& cloud,
                       pcl::PointIndices& out_inliers,
                       pcl::ModelCoefficients& out_coeffs,
                       const Eigen::Vector3d& up = Eigen::Vector3d::UnitZ(),
                       const ProsacParam& prm = ProsacParam(),
                       bool floor_mode = true);

    void model_location_init(std::vector<Eigen::Vector6d>& pts, std::vector<Eigen::Vector3d>& result);
    Eigen::Isometry3d alignPlaneToXY(const Eigen::Vector4d& plane);
    bool is_Ceiling(const pcl::ModelCoefficients::Ptr coef, const Eigen::Vector3d& up = Eigen::Vector3d::UnitZ());

    void icp_between_two_lidar(int idx);
    void line_matching();
    void corner_matching();
    bool extract_lines_robot_frame(std::vector<line2d::LineModel>& lines);

    // G2 내부
    struct MAP_FIT
    {
        bool ok = false;
        Eigen::Vector3d pose = Eigen::Vector3d::Zero(); // 맵 상 로봇 포즈 (x, y, yaw)
        double rms = 0.;        // scan-to-map 잔차 RMS [m]
        double inlier = 0.;     // 대응 채택 비율 [0..1]
        int used = 0;           // 사용 포인트 수
    };
    MAP_FIT fit_scan_to_map(const std::vector<Eigen::Vector2d>& pts_robot,
                            const Eigen::Vector3d& seed_pose);
    std::vector<Eigen::Vector2d> get_scan_robot_frame(int lidar_idx);
    void map_check_loop();
    void map_sleep_ms(int total_ms);
    void lidar_cam_icp_loop();
    bool lidar_cam_icp(int lidar_idx, int cam_idx);

    // 6-DOF 3D ICP
    ICP_Result icp_3d(const std::vector<Eigen::Vector3d>& source_pts,
                      const std::vector<Eigen::Vector3d>& target_pts,
                      const Eigen::Matrix4d& initial_guess = Eigen::Matrix4d::Identity(),
                      int max_iterations = 50,
                      double convergence_threshold = 1e-6,
                      double max_correspondence_dist = 0.5);

    std::mt19937 rng_{std::random_device{}()};  // Proper random engine

    void set_status(const QString& s);
    QString status_str;
    std::mutex status_mtx;

};
#endif
