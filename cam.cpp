#include "cam.h"

CAM::CAM(QObject* parent) : QObject(parent)
{
}

CAM::~CAM()
{
    for(int i = 0; i < camera_count; ++i)
    {
        is_connected[i] = false;

        if(cam_thread_ptr[i] != nullptr)
        {
            cam_flag[i] = false;
            cam_thread_ptr[i]->join();
            delete cam_thread_ptr[i];
            cam_thread_ptr[i] = nullptr;
        }
    }
}

void CAM::set_config(CONFIG* config)
{
    this->config = config;
    printf(COLOR_WHITE "[CAM] config path : %s\n" COLOR_WHITE, this->config->get_config_path().toLocal8Bit().data());
}

void CAM::memory_reserve()
{
    cam_flag = set_atomic_vector<bool>(false);
    is_connected = set_atomic_vector<bool>(false);
    cur_pts_size = set_atomic_vector<int>(0);
    use_custom_intrinsic = set_atomic_vector<bool>(false);
    cur_w_color = set_atomic_vector<int>(0);
    cur_h_color = set_atomic_vector<int>(0);
    cur_w_depth = set_atomic_vector<int>(0);
    cur_h_depth = set_atomic_vector<int>(0);

    serial_number_str.resize(camera_count);
    depth_que.resize(camera_count);
    color_que.resize(camera_count);

    cam_thread_ptr.resize(camera_count);
    cur_time_img.resize(camera_count);
    cur_scan.resize(camera_count);
    intrinsic.resize(camera_count);

    std::fill(cam_thread_ptr.begin(), cam_thread_ptr.end(), nullptr);
//    std::fill(cur_time_img.begin(), cur_time_img.end(), nullptr);
//    std::fill(cur_scan.begin(), cur_scan.end(), nullptr);
//    std::fill(serial_number_str.begin(), serial_number_str.end(), nullptr);
//    std::fill(intrinsic.begin(), intrinsic.end(), nullptr);
}

void CAM::init()
{
    camera_count = config->get_cam_sensor_num();
    if(camera_count == 0)
    {
        printf(COLOR_RED "[CAM] no camera sensor or connot connect to config.json\n" COLOR_WHITE);
        return;
    }

    if (!ctx)
    {
        ctx = std::make_shared<ob::Context>();
        ctx->setLoggerSeverity(OB_LOG_SEVERITY_FATAL);
    }

    camera_type_str = config->get_cam_type();
    memory_reserve();
    apply_intrinsic_option();
}

void CAM::intrinsic_select(INTRINSIC_OPTION option)
{
    // open() 전 호출 시 camera_count==0이라 즉시 적용 불가 → 저장 후 init()에서 적용
    intrinsic_option = option;

    if(camera_count > 0)
    {
        apply_intrinsic_option();
    }
}

void CAM::apply_intrinsic_option()
{
    if(intrinsic_option == INTRINSIC_OPTION::CUSTOM)
    {
        intrinsic = config->get_orbbec_intrinsic();
        use_custom_intrinsic = set_atomic_vector<bool>(true);
        printf(COLOR_WHITE "[ORBBEC] use custom intrinsic param\n" COLOR_WHITE);
    }
    else
    {
        use_custom_intrinsic = set_atomic_vector<bool>(false);
        printf(COLOR_WHITE "[ORBBEC] use internal intrinsic param\n" COLOR_WHITE);
    }
}

bool CAM::try_get_intrinsic(int idx, CAM_INTRINSIC& param)
{
    if(!is_connected[idx])
    {
        printf(COLOR_YELLOW "[CAM] not ready to get intrinsic param %d\n" COLOR_WHITE, idx);
        return false;
    }

    param = intrinsic[idx];
    return true;
}

QString CAM::get_cam_info_str()
{
    QStringList lines;
    for(int p = 0; p < camera_count; p++)
    {
        lines << QString("[ORBBEC] %1 connection: %2, color: %3x%4, depth: %5x%6, pts: %7")
                 .arg(p).arg(is_connected[p] ? "YES" : "NO")
                 .arg(cur_w_color[p].load()).arg(cur_h_color[p].load())
                 .arg(cur_w_depth[p].load()).arg(cur_h_depth[p].load())
                 .arg(cur_pts_size[p].load());
    }
    return lines.join('\n');
}

std::vector<tbb::concurrent_queue<RAW_PT_XYZR>>& CAM::get_depth_que()
{
    return depth_que;
}

std::vector<tbb::concurrent_queue<TIME_IMG>>& CAM::get_color_que()
{
    return color_que;
}

TIME_IMG CAM::get_time_img(int cam_idx)
{
    std::lock_guard<std::mutex> lock(mtx);
    TIME_IMG res = cur_time_img[cam_idx];
    return res;
}

RAW_PT_XYZR CAM::get_scan(int cam_idx)
{
    std::lock_guard<std::mutex> lock(mtx);
    RAW_PT_XYZR res = cur_scan[cam_idx];
    return res;
}

void CAM::open()
{
    init();

    for(int idx = 0; idx < camera_count; ++idx)
    {
        if(cam_thread_ptr[idx] != nullptr)
        {
            continue;
        }

        if(camera_type_str[idx] == "orbbec")
        {
            cam_flag[idx] = true;
            cam_thread_ptr[idx] = new std::thread(&CAM::orbbec_grap_loop, this, idx);
        }
    }
}

void CAM::orbbec_grap_loop(int idx)
{
//    {
//        ob::Version version;
//        printf(COLOR_RED "version.getMajor() : %d\n" COLOR_WHITE, version.getMajor());
//        printf(COLOR_RED "version.getMinor() : %d\n" COLOR_WHITE, version.getMinor());
//        printf(COLOR_RED "version.getPatch() : %d\n" COLOR_WHITE, version.getPatch());
//        printf(COLOR_RED "version.getVersion() : %d\n" COLOR_WHITE, version.getVersion());
//        printf(COLOR_RED "version.getStageVersion() : %s\n" COLOR_WHITE, version.getStageVersion());
//    }

    std::shared_ptr<ob::DeviceList> dev_list;
    {
        std::lock_guard<std::mutex> lock(mtx);
        dev_list = ctx->queryDeviceList();
    }
    auto orbbec_sensor_count = dev_list->deviceCount();

    if((int)orbbec_sensor_count <= idx)
    {
        // 설정 대수 > 실제 연결 대수면 getDevice(idx)가 throw → 스레드 탈출 → std::terminate
        cam_flag[idx] = false;
        printf(COLOR_RED "[ORBBEC] camera %d not found (connected: %d)\n" COLOR_WHITE, idx, (int)orbbec_sensor_count);
        return;
    }

    std::shared_ptr<ob::Pipeline> pipe;
    // 콜백은 SDK 스레드에서 이 함수 종료 후에도 불릴 수 있음 → 스택 참조([&]) 캡처 금지, shared_ptr 값 캡처
    auto point_cloud = std::make_shared<ob::PointCloudFilter>();
    auto filter_param_set = std::make_shared<bool>(false);

    try
    {

    serial_number_str[idx] = std::string(dev_list->getDevice(idx)->getDeviceInfo()->serialNumber());

    printf(COLOR_WHITE "[CAM] detected Orbbec %d Serial : %s\n" COLOR_WHITE, idx, serial_number_str[idx].c_str());

    auto dev = dev_list->getDevice(idx);
    dev->setBoolProperty(OB_PROP_COLOR_MIRROR_BOOL, false);
    dev->setBoolProperty(OB_PROP_DEPTH_MIRROR_BOOL, false);


//    {
//        auto info = dev->getDeviceInfo();
//        printf(COLOR_RED "info->firmwareVersion(); : %s\n" COLOR_WHITE, info->firmwareVersion());
//        printf(COLOR_RED "info->hardwareVersion(); : %s\n" COLOR_WHITE, info->hardwareVersion());
//        printf(COLOR_RED "info->supportedMinSdkVersion(); : %s\n" COLOR_WHITE, info->supportedMinSdkVersion());
//        printf(COLOR_RED "info->extensionInfo(); : %s\n" COLOR_WHITE, info->extensionInfo());
//        printf(COLOR_RED "info->connectionType(); : %s\n" COLOR_WHITE, info->connectionType());
//    }

    pipe = std::make_shared<ob::Pipeline>(dev);

    auto depth_profile_list = pipe->getStreamProfileList(OB_SENSOR_DEPTH);
    auto depth_profile = depth_profile_list->getProfile(config->get_orbbec_depth_profile())->as<ob::VideoStreamProfile>();

    printf(COLOR_WHITE "[ORBBEC] depth_profile(%d), w:%d, h:%d, fps:%d, format:%d\n" COLOR_WHITE, config->get_orbbec_depth_profile(),
           depth_profile->width(), depth_profile->height(), depth_profile->fps(), depth_profile->format());

    cur_w_depth[idx] = depth_profile->width();
    cur_h_depth[idx] = depth_profile->height();

//    for(size_t p = 0; p < depth_profile_list->count(); p++)
//    {
//        auto profile = depth_profile_list->getProfile(p)->as<ob::VideoStreamProfile>();
//        printf("depth_profile(%d), w:%d, h:%d, fps:%d, format:%d\n", p, profile->width(), profile->height(), profile->fps(), profile->format());
//    }

    auto color_profile_list = pipe->getStreamProfileList(OB_SENSOR_COLOR);
    auto color_profile = color_profile_list->getProfile(config->get_orbbec_color_profile())->as<ob::VideoStreamProfile>();

    printf(COLOR_WHITE "[ORBBEC] color_profile(%d), w:%d, h:%d, fps:%d, format:%d\n" COLOR_WHITE, config->get_orbbec_color_profile(),
           color_profile->width(), color_profile->height(), color_profile->fps(), color_profile->format());

    cur_w_color[idx] = color_profile->width();
    cur_h_color[idx] = color_profile->height();

//    for(size_t p = 0; p < color_profile_list->count(); p++)
//    {
//        auto profile = color_profile_list->getProfile(p)->as<ob::VideoStreamProfile>();
//        printf("color_profile(%d), w:%d, h:%d, fps:%d, format:%d\n", p, profile->width(), profile->height(), profile->fps(), profile->format());
//    }



//    auto extrinsics = depth_profile->getExtrinsicTo(color_profile);
//    std::cout << "extrinsics.rot : \n";
//    for(int i =0; i < 3; ++i)
//    {
//        std::cout << "  " << extrinsics.rot[i*3] << "  " << extrinsics.rot[i*3+1] << "  " << extrinsics.rot[i*3+2] << std::endl;
//    }

//    std::cout << "extrinsics.trans : \n";
//    std::cout << "  " << extrinsics.trans[0] << "  " << extrinsics.trans[1] << "  " << extrinsics.trans[2] << std::endl;







    std::shared_ptr<ob::Config> cam_config = std::make_shared<ob::Config>();
    cam_config->enableStream(depth_profile);
    cam_config->enableStream(color_profile);
    cam_config->setAlignMode(ALIGN_DISABLE);
//    cam_config->setAlignMode(ALIGN_D2C_SW_MODE);  //바로 터짐
//    cam_config->setAlignMode(ALIGN_D2C_HW_MODE);

    pipe->start(cam_config, [this, idx, pipe, point_cloud, filter_param_set](std::shared_ptr<ob::FrameSet> fs){
        try {
            if(fs->depthFrame() != nullptr)
            {
                uint64_t ts = fs->depthFrame()->systemTimeStamp();

                double t = static_cast<double>(ts) * 1.0e-3;

                if(!(*filter_param_set))
                {
                    auto camera_param = pipe->getCameraParam();
                    point_cloud->setCameraParam(camera_param);
                    point_cloud->setCreatePointFormat(OB_FORMAT_POINT);
                    *filter_param_set = true;
                }

                auto scale = fs->depthFrame()->getValueScale();
                point_cloud->setPositionDataScaled(scale);

                std::shared_ptr<ob::Frame> frame = point_cloud->process(fs);
                if(frame == nullptr)
                {
                    return;
                }
                OBPoint* point = reinterpret_cast<OBPoint *>(frame->data());

                std::vector<PT_XYZR> pts;
                // W*H 가정 대신 실제 프레임 크기 기준 (필터 출력이 줄면 OOB read)
                int pts_size = (int)(frame->dataSize() / sizeof(OBPoint));
                pts.reserve(pts_size);
                {
                    for(int p =0; p < pts_size; ++p)
                    {
                        // camera to world
                        PT_XYZR pt;
//                        pt.x = point[p].z * 1.0e-3;
//                        pt.y = -point[p].x * 1.0e-3;
//                        pt.z = -point[p].y * 1.0e-3;
                        pt.x = point[p].x * 1.0e-3;
                        pt.y = point[p].y * 1.0e-3;
                        pt.z = point[p].z * 1.0e-3;
                        pt.r = std::sqrt(pt.x*pt.x + pt.y*pt.y + pt.z*pt.z);

                        if(pt.r < 0.1)
                        {
                            continue;
                        }
                        pts.emplace_back(pt);
                    }
                }
                cur_pts_size[idx] = pts.size();

                RAW_PT_XYZR scan;
                scan.t0 = t;
                scan.pt = std::move(pts);
                {
                    std::lock_guard<std::mutex> lock(mtx);
                    cur_scan[idx] = scan;
                }

                depth_que[idx].push(std::move(scan));
                if(depth_que[idx].unsafe_size() > 10)
                {
                    RAW_PT_XYZR dummy;
                    depth_que[idx].try_pop(dummy);
                }
            }

            if(fs->colorFrame() != nullptr)
            {
                uint64_t ts = fs->colorFrame()->systemTimeStamp();

                double t = static_cast<double>(ts) * 1.0e-3;

                std::shared_ptr<ob::ColorFrame> colorFrame = fs->colorFrame();
                if(colorFrame->data() == nullptr)
                {
                    std::cerr << "colorFrame->data() is nullptr!" << std::endl;
                    return;
                }
                int w = cur_w_color[idx];
                int h = cur_h_color[idx];
                if (h <= 0 || w <= 0) {
                    printf(COLOR_RED "[ORBBEC] Invalid image size: %d x %d\n" COLOR_WHITE, w, h);
                    return;
                }
                if (colorFrame->dataSize() < (uint64_t)w * h * 3) {
                    // MJPG/YUY2 등 비RGB888 프로파일이면 버퍼 < w*h*3 → cvtColor가 힙 over-read
                    printf(COLOR_RED "[ORBBEC] color frame %llu bytes < expected %d (check ORBBEC_COLOR_PROFILE_INDEX format)\n" COLOR_WHITE,
                           (unsigned long long)colorFrame->dataSize(), w * h * 3);
                    return;
                }

                cv::Mat raw(h, w, CV_8UC3, colorFrame->data());

                cv::Mat img;
                cv::cvtColor(raw, img, cv::COLOR_RGB2BGR);

                if(!img.empty())
                {
                    TIME_IMG time_img;
                    time_img.t = t;
                    time_img.cam_idx = idx;
                    time_img.img = std::move(img);

                    {
                        std::lock_guard<std::mutex> lock(mtx);
                        cur_time_img[idx] = time_img;
                    }

                    color_que[idx].push(std::move(time_img));
                    if(color_que[idx].unsafe_size() > 10)
                    {
                        TIME_IMG dummy;
                        color_que[idx].try_pop(dummy);
                    }
                }
            }

        // intrinsic 채우기도 try 안에서: getCameraParam() throw가 SDK 스레드로 새면 terminate
        if(!is_connected[idx] && !use_custom_intrinsic[idx])
        {
            auto camera_param = pipe->getCameraParam();

            intrinsic[idx].fx = camera_param.rgbIntrinsic.fx;
            intrinsic[idx].fy = camera_param.rgbIntrinsic.fy;
            intrinsic[idx].cx = camera_param.rgbIntrinsic.cx;
            intrinsic[idx].cy = camera_param.rgbIntrinsic.cy;
            intrinsic[idx].k1 = camera_param.rgbDistortion.k1;
            intrinsic[idx].k2 = camera_param.rgbDistortion.k2;
            intrinsic[idx].k3 = camera_param.rgbDistortion.k3;
            intrinsic[idx].k4 = camera_param.rgbDistortion.k4;
            intrinsic[idx].k5 = camera_param.rgbDistortion.k5;
            intrinsic[idx].k6 = camera_param.rgbDistortion.k6;
            intrinsic[idx].p1 = camera_param.rgbDistortion.p1;
            intrinsic[idx].p2 = camera_param.rgbDistortion.p2;
            intrinsic[idx].coef_num = 12;

            printf("[ORBBEC] intrinsic%d, fx:%f, fy:%f, cx:%f, cy:%f\n" COLOR_WHITE, idx,
                   intrinsic[idx].fx, intrinsic[idx].fy, intrinsic[idx].cx, intrinsic[idx].cy);

            is_connected[idx] = true;
        }

        }
        catch (const ob::Error &e)
        {
            QString str = QString::fromLocal8Bit(e.getMessage());
            printf(COLOR_RED "[ORBBEC] Error : %s" COLOR_WHITE, str.toStdString().c_str());
        }
        catch (const std::exception &e)
        {
            printf(COLOR_RED "[ORBBEC] Error : %s\n" COLOR_WHITE, e.what());
        }
    });

    }
    catch(const ob::Error &e)
    {
        // 장치/프로파일 인덱스 오류가 std::thread 밖으로 던져지면 std::terminate로 앱 전체 다운
        QString str = QString::fromLocal8Bit(e.getMessage());
        printf(COLOR_RED "[ORBBEC] %d camera setup failed : %s\n" COLOR_WHITE, idx, str.toStdString().c_str());
        cam_flag[idx] = false;
        is_connected[idx] = false;
        return;
    }
    catch(const std::exception &e)
    {
        printf(COLOR_RED "[ORBBEC] %d camera setup failed : %s\n" COLOR_WHITE, idx, e.what());
        cam_flag[idx] = false;
        is_connected[idx] = false;
        return;
    }

    printf(COLOR_WHITE "[ORBBEC] grab loop started\n" COLOR_WHITE);
    std::this_thread::sleep_for(std::chrono::milliseconds(idx * 500));
    while(cam_flag[idx])
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    try { pipe->stop(); } catch(...) {}
    printf(COLOR_WHITE "[ORBBEC] grab loop stopped\n" COLOR_WHITE);
}

