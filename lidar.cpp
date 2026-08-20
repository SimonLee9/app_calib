#include "lidar.h"

LIDAR::LIDAR(QObject* parent) : QObject(parent)
{
}

LIDAR::~LIDAR()
{
    for(int idx = 0; idx < lidar_sensor_num; ++idx)
    {
        if(grab_thread_ptr[idx] != nullptr)
        {
            grab_flag[idx] = false;
            grab_thread_ptr[idx]->join();
            delete grab_thread_ptr[idx];
            grab_thread_ptr[idx] = nullptr;
        }
    }

    if(sync_thread_ptr != nullptr)
    {
        sync_flag = false;
        sync_thread_ptr->join();
        delete sync_thread_ptr;
        sync_thread_ptr = nullptr;
    }

}

void LIDAR::set_config(CONFIG* config)
{
    this->config = config;
    printf(COLOR_WHITE "[LIDAR] config path : %s\n" COLOR_WHITE, this->config->get_config_path().toLocal8Bit().data());
}

void LIDAR::memory_allocation()
{
    cur_pts_size = set_atomic_vector<int>(0);
    is_connected = set_atomic_vector<bool>(false);
    is_sync = set_atomic_vector<bool>(false);
    grab_flag = set_atomic_vector<bool>(false);

    offset_t.resize(lidar_sensor_num);
    grab_thread_ptr.resize(lidar_sensor_num);
    safety_scanner.resize(lidar_sensor_num);
    cur_scan.resize(lidar_sensor_num);
    latest_scan.resize(lidar_sensor_num);
    latest_reflect_scan.resize(lidar_sensor_num);
    latest_scan_mtx.resize(lidar_sensor_num);
    for(int i = 0; i < lidar_sensor_num; ++i) latest_scan_mtx[i] = std::make_unique<std::mutex>();

    std::fill(offset_t.begin(), offset_t.end(), 0.);
    std::fill(grab_thread_ptr.begin(), grab_thread_ptr.end(), nullptr);
}

void LIDAR::init()
{
    lidar_sensor_num = config->get_lidar_sensor_num();
    if(lidar_sensor_num == 0)
    {
        printf(COLOR_RED "[SICK] no lidar sensor or connot connect to config.json\n" COLOR_WHITE);
        return;
    }

    lidar_type_str = config->get_lidar_type();
    host_ip_str = config->get_lidar_host_ip();
    lidar_ip_str = config->get_lidar_ip();


    memory_allocation();
}

void LIDAR::open()
{
    init();

    for(int idx = 0; idx < lidar_sensor_num; ++idx)
    {
        if(grab_thread_ptr[idx] != nullptr)
        {
            continue;
        }

        grab_flag[idx] = true;
        if(lidar_type_str[idx] == "sick")
        {
            grab_thread_ptr[idx] = new std::thread(&LIDAR::sick_grab_loop, this, idx);
        }
        // elseif lvx grab loop
    }

    if(sync_thread_ptr == nullptr)
    {
        sync_flag = true;
        sync_thread_ptr = new std::thread(&LIDAR::sync_loop, this);
    }
}


QString LIDAR::get_lidar_info_str(void)
{
    // QString::asprintf는 static이라 인스턴스 호출로는 str이 안 바뀜 + 매 루프 덮어쓰기였음
    QStringList lines;
    for(int idx = 0; idx < lidar_sensor_num; ++idx)
    {
        lines << QString::asprintf("[LiDAR] %d LiDAR connection: %s, pts: %d",
                                   idx, is_connected[idx] ? "YES" : "NO", cur_pts_size[idx].load());
    }
    return lines.join('\n');
}


bool LIDAR::try_get_cur_scan_by_idx(RAW_PT_XYZR& pts, int idx)
{
    if(cur_scan[idx].empty())
    {
        return false;
    }

    while(cur_scan[idx].try_pop(pts));
    return true;
}


RAW_PT_XYZR LIDAR::get_cur_scan(int idx)
{
    std::lock_guard<std::mutex> lock(*latest_scan_mtx[idx]);
    return latest_scan[idx];
}

RAW_PT_XYZR LIDAR::get_cur_reflect_scan(int idx)
{
    std::lock_guard<std::mutex> lock(*latest_scan_mtx[idx]);
    return latest_reflect_scan[idx];
}


void LIDAR::sync(int idx)
{
    is_sync[idx] = true;
    printf(COLOR_WHITE "[LIDAR] %d LiDAR time sync\n" COLOR_WHITE, idx);
}

tbb::concurrent_queue<std::vector<RAW_PT_XYZR>>& LIDAR::get_cc_sync_scan(void)
{
    return sync_scan;
}


void LIDAR::sick_grab_loop(int idx)
{
    printf(COLOR_GREEN "[SICK] start %d lidar grab loop\n" COLOR_WHITE, idx);

    printf(COLOR_GREEN "[SICK] %d host ip : %s\n" COLOR_WHITE, idx, host_ip_str.c_str());
    printf(COLOR_GREEN "[SICK] %d lidar ip : %s\n" COLOR_WHITE, idx, lidar_ip_str[idx].c_str());
    // sick 구현. lidar_2d.cpp 450줄
    sick::types::ip_address_t sensor_ip = boost::asio::ip::address_v4::from_string(lidar_ip_str[idx]);
    sick::types::port_t tcp_port{2122};

    sick::datastructure::CommSettings comm_settings;
    comm_settings.host_ip = boost::asio::ip::address_v4::from_string(host_ip_str);
    comm_settings.host_udp_port = 0;
    comm_settings.e_interface_type = 4; // E_NONSAFE_ETHERNET
    comm_settings.publishing_frequency = 2; // 1:25 hz, 2:12.5 hz

    try
    {
        safety_scanner[idx] = std::make_unique<sick::SyncSickSafetyScanner>(sensor_ip, tcp_port, comm_settings);
    }
    catch(...)
    {
        printf(COLOR_RED "[SICK] %d lidar not connected\n" COLOR_WHITE, idx);
        is_connected[idx] = false;
        return;
    }

    is_connected[idx] = true;

    int drop_cnt = 100;
    printf(COLOR_GREEN "[SICK] %d lidar start grab loop\n" COLOR_WHITE, idx);

    while(grab_flag[idx])
    {
        if(!safety_scanner[idx]->isDataAvailable())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        sick::datastructure::Data data;
        try
        {
            auto timeout = boost::posix_time::seconds(1);
            data = safety_scanner[idx]->receive(timeout);
        }
        catch(const std::exception& e)
        {
            // receive는 타임아웃/소켓 오류 시 throw 가능 → 스레드 종료(std::terminate) 방지
            printf(COLOR_YELLOW "[SICK] %d lidar receive failed: %s\n" COLOR_WHITE, idx, e.what());
            continue;
        }

        if(drop_cnt > 0)
        {
            --drop_cnt;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        double pc_t = get_time();
        double lidar_t = data.getDataHeaderPtr()->getTimestampTime()*M2S;

        if(is_sync[idx])
        {
            is_sync[idx] = false;
            offset_t[idx] = pc_t - lidar_t;

            printf(COLOR_WHITE "[SICK] sync, lidar_t: %lf, offset_t: %lf\n" COLOR_WHITE, lidar_t, offset_t[idx]);
            continue;
        }

        std::vector<sick::ScanPoint> sp = data.getMeasurementDataPtr()->getScanPointsVector();

        double scan_time = data.getDerivedValuesPtr()->getScanTime()*M2S;
        double time_increment = scan_time / sp.size();

        double t0 = lidar_t + offset_t[idx];
        double t1 = t0 + scan_time;

        double min_range = config->get_sick_lidar_min_range();
        double max_range = config->get_sick_lidar_max_range();
        double min_angle = config->get_sick_lidar_min_angle() + config->get_sick_lidar_angle_offset();
        double max_angle = config->get_sick_lidar_max_angle() - config->get_sick_lidar_angle_offset();

        RAW_PT_XYZR cloud;
        cloud.pt.reserve(sp.size());
        cloud.t0 = t0;
        cloud.t1 = t1;
        cloud.t_inc = time_increment;

        // reflect_panel 전용: is_reflect로 드롭하지 않은 병렬 스캔.
        // 실기 확인(08-05, D1000 .239): 반사테이프 히트가 정확히 is_reflect 비트를 켜서
        // 위 cloud(=get_cur_scan)에서는 통째로 사라짐 — 다른 기능(코너캘리브/ICP 등)은
        // 기존 필터를 그대로 유지해야 하므로 별도 채널로 분리.
        RAW_PT_XYZR reflect_cloud;
        reflect_cloud.pt.reserve(sp.size());
        reflect_cloud.t0 = t0;
        reflect_cloud.t1 = t1;
        reflect_cloud.t_inc = time_increment;

        for(size_t p = 0; p < sp.size(); ++p)
        {
            bool is_infinite = sp[p].getInfiniteBit();
            bool is_glare = sp[p].getGlareBit();
            bool is_reflect = sp[p].getReflectorBit();
            bool is_contamination = (sp[p].getContaminationBit() || sp[p].getContaminationWarningBit());

            double deg = sp[p].getAngle();
            double dist = (double)sp[p].getDistance()*1.0e-3;

            if(deg < min_angle || deg > max_angle)
            {
                continue;
            }

            if(dist < min_range || dist > max_range)
            {
                continue;
            }

            if(is_infinite || is_glare || is_reflect || is_contamination)
            {
                // is_reflect만으로 걸러진 포인트는 reflect_cloud로는 살린다 (아래)
                if(!is_infinite && !is_glare && !is_contamination && is_reflect)
                {
                    PT_XYZR rpt;
                    rpt.x = dist * std::cos(deg*D2R);
                    rpt.y = dist * std::sin(deg*D2R);
                    rpt.z = 0.;
                    rpt.r = dist;
                    rpt.intensity = (double)sp[p].getReflectivity() / 255.0;
                    reflect_cloud.pt.push_back(rpt);
                }
                continue;
            }

            // resize+continue 방식은 필터링된 인덱스가 (0,0,0) 유령 포인트로 남아
            // ICP/라인추출 원점 오염 → 유효 포인트만 압축 저장
            PT_XYZR pt;
            pt.x = dist * std::cos(deg*D2R);
            pt.y = dist * std::sin(deg*D2R);
            pt.z = 0.;
            // auto_calibration edge detection (rssi 대신 dist 보관)
            pt.r = dist;
            // 반사테이프 검출용 (app_slamnav2 sick.cpp와 동일 규약: rssi/255, is_reflect 비트와는 별개 신호)
            pt.intensity = (double)sp[p].getReflectivity() / 255.0;
            cloud.pt.push_back(pt);
            reflect_cloud.pt.push_back(pt);
        }

        cur_pts_size[idx] = (int)cloud.pt.size();

        {
            std::lock_guard<std::mutex> lock(*latest_scan_mtx[idx]);
            latest_scan[idx] = cloud;
            latest_reflect_scan[idx] = reflect_cloud;
        }

        if(cur_scan[idx].unsafe_size() > 3)
        {
            cur_scan[idx].clear();
        }
        cur_scan[idx].push(std::move(cloud));
    }

    printf(COLOR_GREEN "[SICK] stop grab loop\n" COLOR_WHITE);
}

void LIDAR::sync_loop(void)
{
    printf(COLOR_WHITE "[LIDAR] start sync loop\n" COLOR_WHITE);

    while(sync_flag)
    {
        std::vector<RAW_PT_XYZR> sync_pt(lidar_sensor_num);

        // time sync 없이, 센서별 가장 최근 데이터만 모아서 사용
        bool all_ready = true;
        for(int idx = 0; idx < lidar_sensor_num; ++idx)
        {
            std::lock_guard<std::mutex> lock(*latest_scan_mtx[idx]);
            if(latest_scan[idx].t1 <= 0.)
            {
                all_ready = false;
                break;
            }
            sync_pt[idx] = latest_scan[idx];
        }

        if(!all_ready)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        sync_scan.push(std::move(sync_pt));
        // 소비(UI 50ms)보다 생산(10ms)이 빠름 → 캡 없으면 무한 성장
        if(sync_scan.unsafe_size() > 5)
        {
            std::vector<RAW_PT_XYZR> dump;
            sync_scan.try_pop(dump);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}
