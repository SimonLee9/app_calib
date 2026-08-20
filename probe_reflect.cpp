// probe_reflect.cpp — SICK lidar 반사테이프 실기 진단용 독립 실행 파일.
// lidar.cpp의 sick_grab_loop과 동일한 연결 절차를 쓰되, is_reflect 비트로 드롭하지 않고
// 원시 getReflectivity()/getReflectorBit()를 그대로 출력한다.
// 목적: production 필터(is_infinite||is_glare||is_reflect||is_contamination -> drop)가
// 우리가 노리는 반사테이프 히트까지 함께 지우는지, 실기에서 직접 확인.
#include "sick_safetyscanners_base/SickSafetyscanners.h"
#include "sick_safetyscanners_base/Exceptions.h"
#include "sick_safetyscanners_base/Types.h"
#include "sick_safetyscanners_base/datastructure/CommSettings.h"

#include <boost/asio.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>
#include <vector>

static std::atomic<bool> g_run{true};
static void on_sigint(int) { g_run = false; }

int main(int argc, char** argv)
{
    std::string lidar_ip = argc > 1 ? argv[1] : "192.168.2.10";
    std::string host_ip  = argc > 2 ? argv[2] : "192.168.2.2";
    int max_scans = argc > 3 ? std::atoi(argv[3]) : 0; // 0 = Ctrl-C까지 무한
    int r_min = argc > 4 ? std::atoi(argv[4]) : 230;   // hi 히트 목록 문턱 (기본 0.90*255)

    std::signal(SIGINT, on_sigint);

    printf("[PROBE] lidar_ip=%s host_ip=%s max_scans=%d r_min=%d\n", lidar_ip.c_str(), host_ip.c_str(), max_scans, r_min);

    sick::types::ip_address_t sensor_ip = boost::asio::ip::address_v4::from_string(lidar_ip);
    sick::types::port_t tcp_port{2122};

    sick::datastructure::CommSettings comm_settings;
    comm_settings.host_ip = boost::asio::ip::address_v4::from_string(host_ip);
    comm_settings.host_udp_port = 0;
    comm_settings.e_interface_type = 4; // E_NONSAFE_ETHERNET
    comm_settings.publishing_frequency = 2; // 1:25hz, 2:12.5hz

    std::unique_ptr<sick::SyncSickSafetyScanner> scanner;
    try
    {
        scanner = std::make_unique<sick::SyncSickSafetyScanner>(sensor_ip, tcp_port, comm_settings);
    }
    catch(const std::exception& e)
    {
        printf("[PROBE] CONNECT FAILED: %s\n", e.what());
        return 1;
    }
    printf("[PROBE] connected OK, warm-up...\n");

    int drop_cnt = 100; // 연결 직후 워밍업 스캔은 lidar.cpp와 동일하게 버림
    int scan_no = 0;

    while(g_run && (max_scans == 0 || scan_no < max_scans))
    {
        if(!scanner->isDataAvailable())
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        sick::datastructure::Data data;
        try
        {
            auto timeout = boost::posix_time::seconds(1);
            data = scanner->receive(timeout);
        }
        catch(const std::exception& e)
        {
            printf("[PROBE] receive failed: %s\n", e.what());
            continue;
        }

        if(drop_cnt > 0)
        {
            --drop_cnt;
            continue;
        }

        std::vector<sick::ScanPoint> sp = data.getMeasurementDataPtr()->getScanPointsVector();

        int n_total = 0, n_reflect_bit = 0, n_glare = 0, n_infinite = 0, n_contam = 0, n_hi = 0;
        uint8_t max_r = 0;
        double sum_r = 0;

        struct Hit { double deg; double dist; int r; bool reflect_bit; };
        std::vector<Hit> hi_hits;

        for(auto& p : sp)
        {
            n_total++;
            bool is_infinite = p.getInfiniteBit();
            bool is_glare = p.getGlareBit();
            bool is_reflect = p.getReflectorBit();
            bool is_contam = (p.getContaminationBit() || p.getContaminationWarningBit());
            uint8_t r = p.getReflectivity();

            if(is_infinite) n_infinite++;
            if(is_glare) n_glare++;
            if(is_reflect) n_reflect_bit++;
            if(is_contam) n_contam++;
            max_r = std::max(max_r, r);
            sum_r += r;

            if(r >= r_min)
            {
                n_hi++;
                if(hi_hits.size() < 40)
                {
                    hi_hits.push_back({p.getAngle(), (double)p.getDistance() * 1.0e-3, (int)r, is_reflect});
                }
            }
        }

        scan_no++;
        printf("[SCAN %d] pts=%d reflect_bit=%d glare=%d infinite=%d contam=%d max_r=%d avg_r=%.1f hi(r>=230)=%d\n",
               scan_no, n_total, n_reflect_bit, n_glare, n_infinite, n_contam,
               (int)max_r, n_total ? sum_r / n_total : 0.0, n_hi);

        for(auto& h : hi_hits)
        {
            printf("    deg=%7.2f dist=%6.2fm r=%3d(%.2f) reflect_bit=%s\n",
                   h.deg, h.dist, h.r, h.r / 255.0, h.reflect_bit ? "YES" : "no");
        }
    }

    printf("[PROBE] stopped after %d scans\n", scan_no);
    return 0;
}
