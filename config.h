#ifndef CONFIG_H
#define CONFIG_H

#include <QObject>

#include "global_defines.h"
#include "utile.h"
#include "color.h"


class CONFIG : public QObject
{
    Q_OBJECT


public:
    explicit CONFIG(QObject* parent = nullptr);
    CONFIG(const CONFIG&) = delete;
    CONFIG& operator=(const CONFIG&) = delete;
    ~CONFIG();


public:
    const QString& get_config_path(void);
    void set_config_path(const QString& path);

    void load_config(void);
    void save_config(void);

    const bool is_load();

    double& get_robot_size_x(int idx);
    double& get_robot_size_y(int idx);
    double& get_robot_size_z(int idx);


    // lidar
    int get_lidar_sensor_num(void);

    Eigen::Matrix4d get_lidar_origin_tf(int idx);

    Eigen::Matrix4d get_lidar_tf_offset(int idx);
    void set_lidar_tf_offset(int idx, const Eigen::Matrix4d& new_offset);

    Eigen::Matrix4d get_lidar_calib_tf(int idx);
    void set_lidar_calib_tf(int idx, const Eigen::Matrix4d& new_tf);

    Eigen::Matrix4d get_lidar_tf_offset_all(void);
    void set_lidar_tf_offset_all(const Eigen::Matrix4d& new_tf);

    const std::vector<std::string>& get_lidar_type(void);
    const std::string& get_lidar_host_ip(void);
    const std::vector<std::string>& get_lidar_ip();
    const std::string& get_robot_model(void); // slamnav2 자동 로드된 모델명 (미로드 시 빈 문자열)

    void cal_lidar_calib_tf(int idx);
    void cal_lidar_calib_tf_all();

    const double get_sick_lidar_min_range();
    const double get_sick_lidar_max_range();
    const double get_sick_lidar_min_angle();
    const double get_sick_lidar_max_angle();
    const double get_sick_lidar_angle_offset();
    const double get_sick_lidar_recent_time_limit();

    // 코너 캘리브 기준 위치 (지그 정치 시 로봇 원점 기준 전방벽 x / 측면벽 y, 부호 포함, 0.0=미설정)
    double get_calib_corner_wall_x();
    double get_calib_corner_wall_y();

    // 반사테이프 패널 roll/pitch 레벨링 (reflect_panel.h)
    double get_reflect_intensity_threshold();
    double get_reflect_cluster_gap_m();
    int    get_reflect_min_points();
    double get_reflect_max_width_ratio();
    double get_reflect_max_gap_ratio();
    double get_reflect_center_width_m();
    double get_reflect_below_width_m();
    int    get_reflect_below_count();
    double get_reflect_below_gap_m();
    double get_reflect_above_width_m();
    int    get_reflect_above_count();
    double get_reflect_above_gap_m();
    double get_reflect_group_gap_m();
    double get_reflect_reference_width_m();
    double get_reflect_reference_healthy_min();
    double get_reflect_far_above_width_m();
    int    get_reflect_far_below_count();
    double get_reflect_far_below_width_m();

    const std::vector<std::array<std::uint8_t, 3>>& get_lidar_point_cloud_color();


    // cam
    int get_cam_sensor_num();
    Eigen::Matrix4d get_cam_origin_tf(int idx);
    Eigen::Matrix4d get_cam_tf_offset(int idx);
    void set_cam_tf_offset(int idx, const Eigen::Matrix4d& new_offset);
    Eigen::Matrix4d get_cam_calib_tf(int idx);
    void set_cam_calib_tf(int idx, const Eigen::Matrix4d& new_tf);
    // Eigen::Matrix4d get_cam_tf_offset_all(void);
    // void set_cam_tf_offset_all(const Eigen::Matrix4d& new_tf);
    void cal_cam_calib_tf(int idx);
    void cal_cam_calib_tf_all();
    const std::vector<std::string>& get_cam_type(void);
    const std::vector<std::string>& get_cam_serial_number();
    std::vector<CAM_INTRINSIC> get_orbbec_intrinsic();  // RVO
    void set_orbbec_intrinsic(int idx, CAM_INTRINSIC param);
    double get_orbbec_max_height();
    double get_orbbec_min_height();
    int get_orbbec_depth_profile();
    int get_orbbec_color_profile();
    double get_orbbec_voxel_size();


    // charuco
    int get_charuco_squares_column();
    int get_charuco_squares_row();
    double get_charuco_squares_length();
    double get_charuco_marker_length();
    int get_aruco_marker_dictionary();
    Eigen::Matrix4d get_tf_robot_to_front_bumper();
    Eigen::Matrix4d get_tf_front_bumper_to_marker();

    // pass/fail 임계값 (레퍼런스 툴 관행: 하드코딩 대신 config화)
    double get_threshold_intrinsic_reproj_px();
    double get_threshold_icp_fitness_m();
    double get_threshold_repeat_yaw_deg();
    double get_threshold_repeat_trans_mm();



private:
    void memory_reserve(void);
    void cal_lidar_calib_tf_nolock(int idx);
    void cal_cam_calib_tf_nolock(int idx);
    // slamnav2 실배포 config(~/slamnav2/config)에서 이 로봇의 실제 라이다 IP/TF를 읽어와
    // 위에서 파싱한 app_calib 자체 값 위에 덮어씀 (없으면 조용히 스킵)
    void load_slamnav2_lidar_config(void);

private:
    QString config_path;
    std::atomic<bool> config_is_load = {false};

    // TF 행렬은 UI 스레드 + 캘리브 스레드(align/matching/lidar_cam)가 동시 읽기/쓰기
    // → TF 계열 get/set/cal 및 load/save만 락. 스칼라 게터는 load 시 1회 기록이라 비보호.
    std::mutex config_mtx;

    double ROBOT_SIZE_X[2];
    double ROBOT_SIZE_Y[2];
    double ROBOT_SIZE_Z[2];

    // lidar
    int lidar_sensor_num = 0;
    int sick_lidar_num = 0;
//    int lvx_lidar_num;

    std::vector<Eigen::Matrix4d> TF_ROBOT_TO_LDIAR;
    std::vector<Eigen::Matrix4d> TF_OFFSET_ROBOT_TO_LDIAR;
    std::vector<Eigen::Matrix4d> CALIB_TF_ROBOT_TO_LDIAR;
    Eigen::Matrix4d TF_OFFSET_ROBOT_TO_LDIAR_ALL = Eigen::Matrix4d::Identity();

    std::vector<std::array<std::uint8_t, 3>> CALIB_POINT_CLOUD_COLOR;

    // sick, lvx, etc...
    std::vector<std::string> LIDAR_TYPE;
    std::vector<std::string> LIDAR_IP_ADDRESS;
    std::string SICK_LIDAR_HOST_IP;
    std::string ROBOT_MODEL; // slamnav2 common.json에서 자동 로드 (없으면 빈 문자열 유지)

    double SICK_LIDAR_MIN_RANGE;
    double SICK_LIDAR_MAX_RANGE;
    double SICK_LIDAR_MIN_ANGLE;
    double SICK_LIDAR_MAX_ANGLE;
    double SICK_LIDAR_ANGLE_OFFSET;
    double SICK_LIDAR_RECENT_TIME_LIMIT;

    double CALIB_CORNER_WALL_X_M = 0.0;
    double CALIB_CORNER_WALL_Y_M = 0.0;

    double REFLECT_INTENSITY_THRESHOLD = 0.90;
    double REFLECT_CLUSTER_GAP_M = 0.025; // ABOVE 조각 간격(40mm)보다 작아야 함, 08-19
    int    REFLECT_MIN_POINTS = 3;
    double REFLECT_MAX_WIDTH_RATIO = 1.6;
    double REFLECT_MAX_GAP_RATIO = 1.4; // 세트 조각 빈 간격 허용비 (폭보다 타이트, 08-20)
    double REFLECT_CENTER_WIDTH_M = 0.200;
    // ABOVE/BELOW: 조각 폭이 둘 다 같아(60mm) 개수+조각 간격으로 구분 (08-19 재정의)
    double REFLECT_BELOW_WIDTH_M = 0.020;
    int    REFLECT_BELOW_COUNT = 2;
    double REFLECT_BELOW_GAP_M = 0.080;
    double REFLECT_ABOVE_WIDTH_M = 0.010;
    int    REFLECT_ABOVE_COUNT = 3;
    double REFLECT_ABOVE_GAP_M = 0.040;
    // 낱장 스트립 간 간격이 이 값 이하면 "같은 세트"로 묶어 ABOVE/BELOW/FAR_BELOW 판정
    // (cluster_gap_m 보다 크게: 낱장은 분리하되 세트로는 묶여야 함)
    double REFLECT_GROUP_GAP_M = 0.15;
    // 자가진단 기준 패치(공인 반사율): 폭으로 식별(기존 2x 사다리 연장) + 최소 건전 반사율
    double REFLECT_REFERENCE_WIDTH_M = 0.480;
    double REFLECT_REFERENCE_HEALTHY_MIN = 0.90;
    // FAR_ABOVE=단일 조각 폭 매칭, FAR_BELOW=조각 개수+폭 매칭 (지그 설계 확정 전이라
    // 자주 바뀔 수 있어 config화, 08-06 재정의)
    double REFLECT_FAR_ABOVE_WIDTH_M = 0.040;
    int    REFLECT_FAR_BELOW_COUNT = 2;
    double REFLECT_FAR_BELOW_WIDTH_M = 0.020;

    // camera
    int cam_sensor_num = 0;
    int orbbec_cam_num = 0;
    int realsense_cam_num = 0;

    std::vector<Eigen::Matrix4d> TF_ROBOT_TO_CAM;
    std::vector<Eigen::Matrix4d> TF_OFFSET_ROBOT_TO_CAM;
    std::vector<Eigen::Matrix4d> CALIB_TF_ROBOT_TO_CAM;

    // cam type
    std::vector<std::string> CAM_TYPE;
    std::vector<std::string> CAM_SERIAL_NUMBER;
    // cx,cy,fx,fy,k1,k2,k3,k4,k5,k6,p1,p2
    std::vector<std::array<double, 12>> CAM_INTRINSIC_VECTOR;

    // orbbec - INTRINSIC 12
    double ORBBEC_MAX_HEIGHT;
    double ORBBEC_MIN_HEIGHT;
    int depth_profile_idx;
    int color_profile_idx;
    double ORBBEC_VOXEL_SIZE;

    // realsense - INTRINSIC 9
    double REALSENSE_MAX_HEIGHT;
    double REALSENSE_MIN_HEIGHT;
    int REALSENSE_COLOR_W;
    int REALSENSE_COLOR_H;
    int REALSENSE_IR_W;
    int REALSENSE_IR_H;

    // charuco maeker
    int CHARUCO_SQUARES_COLUMN;
    int CHARUCO_SQUARES_ROW;
    double CHARUCO_SQUARES_LENGTH;
    double CHARUCO_MARKER_LENGTH;
    int ARUCO_MARKER_DICTIONARY;
    Eigen::Matrix4d TF_ROBOT_TO_FRONT_BUMPER;
    Eigen::Matrix4d TF_FRONT_BUMPER_TO_MARKER;

    // thresholds
    double THRESHOLD_INTRINSIC_REPROJ_PX = 1.0;
    double THRESHOLD_ICP_FITNESS_M = 0.05;
    double THRESHOLD_REPEAT_YAW_DEG = 0.1;
    double THRESHOLD_REPEAT_TRANS_MM = 5.0;

signals:
};


#endif
