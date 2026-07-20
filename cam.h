#ifndef CAM_H
#define CAM_H

#include "global_defines.h"
#include "utile.h"

#include "config.h"
#include <libobsensor/ObSensor.hpp>

#include <QObject>

class CAM : public QObject
{
    Q_OBJECT

public:
    explicit CAM(QObject* parent = nullptr);
    CAM(const CAM&) = delete;
    CAM& operator=(const CAM&) = delete;
    ~CAM();

public:
    void set_config(CONFIG* config);
    void open();
    void intrinsic_select(INTRINSIC_OPTION option = INTRINSIC_OPTION::INTERNEAL);

    // cv::Mat get_img(int cam_idx);
    TIME_IMG get_time_img(int cam_idx);
    bool try_get_intrinsic(int idx, CAM_INTRINSIC& param);
    // Eigen::Matrix4d get_extrinsic(int cam_idx);
    RAW_PT_XYZR get_scan(int cam_idx);
    QString get_cam_info_str();

    std::vector<tbb::concurrent_queue<RAW_PT_XYZR>>& get_depth_que();
    std::vector<tbb::concurrent_queue<TIME_IMG>>& get_color_que();


private:
    std::mutex mtx;

    CONFIG* config = nullptr;

    int camera_count = 0;

    std::shared_ptr<ob::Context> ctx;

    std::vector<std::string> camera_type_str;

    std::vector<std::atomic<bool>> cam_flag;
    std::vector<std::thread*> cam_thread_ptr;

    std::vector<std::atomic<bool>> is_connected;
    std::vector<std::atomic<bool>> use_custom_intrinsic;

    std::vector<TIME_IMG> cur_time_img;
    std::vector<RAW_PT_XYZR> cur_scan;

    std::vector<std::string> serial_number_str;

    // 카메라별 grab 스레드가 각자 기록 + UI/콜백이 읽음 → per-cam atomic
    std::vector<std::atomic<int>> cur_w_color;
    std::vector<std::atomic<int>> cur_h_color;
    std::vector<std::atomic<int>> cur_w_depth;
    std::vector<std::atomic<int>> cur_h_depth;

    std::vector<std::atomic<int>> cur_pts_size;
    std::vector<CAM_INTRINSIC> intrinsic;

    // open() 전에 intrinsic_select가 불려도 선택이 유실되지 않도록 보관
    INTRINSIC_OPTION intrinsic_option = INTRINSIC_OPTION::INTERNEAL;


private:
    void init();
    void memory_reserve();
    void apply_intrinsic_option();

    void orbbec_grap_loop(int idx);

    template<typename T>
    std::vector<std::atomic<T>> set_atomic_vector(T value)
    {
        std::vector<std::atomic<T>> vec(camera_count);
        for (auto& elem : vec) elem.store(value);
        return vec;
    }

    std::vector<tbb::concurrent_queue<RAW_PT_XYZR>> depth_que;
    std::vector<tbb::concurrent_queue<TIME_IMG>> color_que;

};



#endif
