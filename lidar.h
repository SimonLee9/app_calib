#ifndef LIDAR_H
#define LIDAR_H

#include <QObject>

// Sick Lidar
#include "sick_safetyscanners_base/SickSafetyscanners.h"
#include "sick_safetyscanners_base/Exceptions.h"
#include "sick_safetyscanners_base/Types.h"
#include "sick_safetyscanners_base/datastructure/CommSettings.h"

#include "global_defines.h"
#include "utile.h"
#include "config.h"
#include "color.h"

class LIDAR : public QObject
{
    Q_OBJECT

public:
    explicit LIDAR(QObject* parent = nullptr);
    LIDAR(const LIDAR&) = delete;
    LIDAR& operator=(const LIDAR&) = delete;
    ~LIDAR();

public:
    void set_config(CONFIG* config);
    void init(void);
    void open(void);
    void sync(int idx);

    tbb::concurrent_queue<std::vector<RAW_PT_XYZR>>& get_cc_sync_scan(void);
    QString get_lidar_info_str(void);

    bool try_get_cur_scan_by_idx(RAW_PT_XYZR& pts, int idx);

    RAW_PT_XYZR get_cur_scan(int idx);
    // reflect_panel 전용: is_reflect 비트로 드롭되지 않은 별도 스캔 (반사테이프가 정확히
    // 이 비트를 켜서 get_cur_scan()에서는 통째로 사라짐 — 08-05 실기로 확인됨)
    RAW_PT_XYZR get_cur_reflect_scan(int idx);

private:
    void memory_allocation(void);
    void sick_grab_loop(int idx);
    void sync_loop(void);

    // grab 스레드와 UI/캘리브 스레드가 공유하는 플래그는 모두 atomic (cam.h와 동일 패턴)
    template<typename T>
    std::vector<std::atomic<T>> set_atomic_vector(T value)
    {
        std::vector<std::atomic<T>> vec(lidar_sensor_num);
        for(auto& elem : vec) elem.store(value);
        return vec;
    }

    CONFIG* config = nullptr;
    int lidar_sensor_num = 0;

    std::vector<std::string> lidar_type_str;

    std::vector<std::atomic<int>> cur_pts_size;
    std::vector<std::atomic<bool>> is_connected;
    std::vector<std::atomic<bool>> is_sync;
    std::vector<double> offset_t;

    std::string host_ip_str;
    std::vector<std::string> lidar_ip_str;

    std::vector<std::atomic<bool>> grab_flag;
    std::vector<std::thread*> grab_thread_ptr;

    std::atomic<bool> sync_flag = {false};
    std::thread* sync_thread_ptr = nullptr;
    tbb::concurrent_queue<std::vector<RAW_PT_XYZR>> sync_scan;

    std::vector<std::unique_ptr<sick::SyncSickSafetyScanner>> safety_scanner;

    std::vector<tbb::concurrent_queue<RAW_PT_XYZR>> cur_scan;
    std::vector<RAW_PT_XYZR> latest_scan;
    std::vector<std::unique_ptr<std::mutex>> latest_scan_mtx;

    // reflect_panel 전용 (is_reflect로 드롭하지 않음). latest_scan_mtx로 함께 잠금.
    std::vector<RAW_PT_XYZR> latest_reflect_scan;
};



#endif
