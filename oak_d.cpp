#include "oak_d.h"

OAK_D::OAK_D(QObject *parent) : QObject{parent}
{
}

OAK_D::~OAK_D()
{
}

cv::Mat OAK_D::get_rgb_img(int cam_idx)
{
    mtx.lock();
    cv::Mat res = cur_rbg_img[cam_idx].clone();
    mtx.unlock();

    return res;
}

cv::Mat OAK_D::get_depth_img(int cam_idx)
{
    mtx.lock();
    cv::Mat res = cur_depth_img[cam_idx].clone();
    mtx.unlock();

    return res;
}

CAM_PARAMS OAK_D::get_rgb_params(int cam_idx)
{
    mtx.lock();
    CAM_PARAMS res = cur_rgb_params[cam_idx];
    mtx.unlock();

    return res;
}

CAM_PARAMS OAK_D::get_depth_params(int cam_idx)
{
    mtx.lock();
    CAM_PARAMS res = cur_depth_params[cam_idx];
    mtx.unlock();

    return res;
}

std::vector<Eigen::Vector3d> OAK_D::get_cur_pts(int cam_idx)
{
    mtx.lock();
    std::vector<Eigen::Vector3d> res = cur_pts[cam_idx];
    mtx.unlock();

    return res;
}

bool OAK_D::grab_rgb(int cam_idx)
{
    try
    {
        printf("[OAK_D] start cam %d\n", cam_idx);

        // Create pipeline
        dai::Pipeline pipe;

        // Define sources and outputs
        auto rgb = pipe.create<dai::node::ColorCamera>();

        // rgb camera setting, THE_1080_P: 1920 × 1080
        int rgb_w = 1920;
        int rgb_h = 1080;
        rgb->setBoardSocket(dai::CameraBoardSocket::CAM_A);
        rgb->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);
        rgb->setFps(30);

        // init output node
        auto xout_rgb = pipe.create<dai::node::XLinkOut>();
        xout_rgb->setStreamName("rgb");

        // Linking
        rgb->video.link(xout_rgb->input);

        // set pipeline to device
        auto deviceInfo = dai::Device::getDeviceByMxId(config->SERIAL_NUMBER[cam_idx]);
        dai::Device device(pipe, std::get<1>(deviceInfo));
        device.setIrLaserDotProjectorIntensity(1.0);
        device.setIrFloodLightIntensity(1.0);

        // get calibration data
        auto calib = device.readCalibration();

        // get rgb camera calibrations
        CAM_PARAMS rgb_params;
        {
            std::vector<float> coef = calib.getDistortionCoefficients(dai::CameraBoardSocket::CAM_A);
            std::vector<std::vector<float>> intr = calib.getCameraIntrinsics(dai::CameraBoardSocket::CAM_A, rgb_w, rgb_h);
            rgb_params.w = rgb_w;
            rgb_params.h = rgb_h;
            rgb_params.fx = intr[0][0];
            rgb_params.fy = intr[1][1];
            rgb_params.cx = intr[0][2];
            rgb_params.cy = intr[1][2];
            rgb_params.k1 = coef[0];
            rgb_params.k2 = coef[1];
            rgb_params.p1 = coef[2];
            rgb_params.p2 = coef[3];
            rgb_params.k3 = coef[4];
            rgb_params.k4 = coef[5];
            rgb_params.k5 = coef[6];
            rgb_params.k6 = coef[7];
            rgb_params.coef_num = 8;
        }

        // printf("[OAK_D] rgb Camera Intrinsics (%d, %d):\n", rgb_params.w, rgb_params.h);
        // printf("[OAK_D] Focal Length (fx, fy): %f, %f\n", rgb_params.fx, rgb_params.fy);
        // printf("[OAK_D] Principal Point (cx, cy): %f, %f\n", rgb_params.cx, rgb_params.cy);
        // printf("[OAK_D] Radial (k1, k2, p1, p2, k3, k4, k5, k6): %f, %f, %f, %f, %f, %f, %f, %f\n",
        //        rgb_params.k1, rgb_params.k2,  rgb_params.p1, rgb_params.p2, rgb_params.k3, rgb_params.k4, rgb_params.k5, rgb_params.k6);

        // extract data from que
        auto rgb_queue = device.getOutputQueue("rgb", 10, true);

        // delete initial frames
        for(int i = 0; i < 10; i++)
        {
            rgb_queue->get<dai::ImgFrame>();
        }

        cv::Mat rgb_frm = rgb_queue->get<dai::ImgFrame>()->getCvFrame();
        if(rgb_frm.empty())
        {
            throw std::runtime_error("[OAK_D] No RGB frame found in synced stream!");
        }

        mtx.lock();
        cur_rbg_img[cam_idx] = rgb_frm.clone();
        cur_rgb_params[cam_idx] = rgb_params;
        mtx.unlock();

        Q_EMIT signal_captured(cam_idx);

        return true;
    }
    catch(const std::runtime_error &e)
    {
        printf("Caught exception: %s\n", e.what());
    }
    catch(...)
    {
        printf("[OAK_D] error %d\n", cam_idx);
        return false;
    }
}

bool OAK_D::grab_rgb_depth(int cam_idx)
{
    try
    {
        printf("[OAK_D] start cam %d\n", cam_idx);

        // Create pipeline
        dai::Pipeline pipe;

        // Define sources and outputs
        auto rgb = pipe.create<dai::node::ColorCamera>();
        auto mono_l = pipe.create<dai::node::MonoCamera>();
        auto mono_r = pipe.create<dai::node::MonoCamera>();
        auto stereo = pipe.create<dai::node::StereoDepth>();
        auto sync   = pipe.create<dai::node::Sync>();

        auto xout_grp = pipe.create<dai::node::XLinkOut>();
        xout_grp->setStreamName("xout");

        // rgb camera setting, THE_1080_P: 1920 × 1080
        int rgb_w = 1920;
        int rgb_h = 1080;
        rgb->setBoardSocket(dai::CameraBoardSocket::CAM_A);
        rgb->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);
        rgb->setFps(30);

        // depth camera setting, THE_720_P: 1280×720
        int depth_w = 1280;
        int depth_h = 720;
        mono_l->setBoardSocket(dai::CameraBoardSocket::CAM_B);
        mono_l->setResolution(dai::MonoCameraProperties::SensorResolution::THE_720_P);
        mono_l->setFps(15);

        mono_r->setBoardSocket(dai::CameraBoardSocket::CAM_C);
        mono_r->setResolution(dai::MonoCameraProperties::SensorResolution::THE_720_P);
        mono_r->setFps(15);

        stereo->setDefaultProfilePreset(dai::node::StereoDepth::PresetMode::HIGH_ACCURACY);

        stereo->initialConfig.setMedianFilter(dai::MedianFilter::KERNEL_7x7);
        stereo->initialConfig.setConfidenceThreshold(150);
        stereo->setLeftRightCheck(true);
        stereo->setSubpixel(true);
        stereo->setExtendedDisparity(false);

        // sync node setting
        sync->setSyncThreshold(std::chrono::milliseconds(5));

        // Linking
        mono_l->out.link(stereo->left);
        mono_r->out.link(stereo->right);

        rgb->video.link(sync->inputs["rgb"]);
        mono_l->out.link(sync->inputs["mono_l"]);
        mono_r->out.link(sync->inputs["mono_r"]);
        stereo->depth.link(sync->inputs["depth"]);

        sync->out.link(xout_grp->input);

        // set pipeline to device
        auto deviceInfo = dai::Device::getDeviceByMxId(config->SERIAL_NUMBER[cam_idx]);
        dai::Device device(pipe, std::get<1>(deviceInfo));
        device.setIrLaserDotProjectorIntensity(1.0);
        device.setIrFloodLightIntensity(1.0);

        // get calibration data
        auto calib = device.readCalibration();

        // get rgb camera calibrations
        CAM_PARAMS rgb_params;
        {
            std::vector<float> coef = calib.getDistortionCoefficients(dai::CameraBoardSocket::CAM_A);
            std::vector<std::vector<float>> intr = calib.getCameraIntrinsics(dai::CameraBoardSocket::CAM_A, rgb_w, rgb_h);
            rgb_params.w = rgb_w;
            rgb_params.h = rgb_h;
            rgb_params.fx = intr[0][0];
            rgb_params.fy = intr[1][1];
            rgb_params.cx = intr[0][2];
            rgb_params.cy = intr[1][2];
            rgb_params.k1 = coef[0];
            rgb_params.k2 = coef[1];
            rgb_params.p1 = coef[2];
            rgb_params.p2 = coef[3];
            rgb_params.k3 = coef[4];
            rgb_params.k4 = coef[5];
            rgb_params.k5 = coef[6];
            rgb_params.k6 = coef[7];
            rgb_params.coef_num = 8;
        }

        // get depth camera calibrations
        CAM_PARAMS depth_params;
        {
            std::vector<float> coef = calib.getDistortionCoefficients(dai::CameraBoardSocket::CAM_B);
            std::vector<std::vector<float>> intr = calib.getCameraIntrinsics(dai::CameraBoardSocket::CAM_B,depth_w,depth_h);
            depth_params.w = depth_w;
            depth_params.h = depth_h;
            depth_params.fx = intr[0][0];
            depth_params.fy = intr[1][1];
            depth_params.cx = intr[0][2];
            depth_params.cy = intr[1][2];
        }

        // printf("[OAK_D] rgb Camera Intrinsics (%d, %d):\n", rgb_params.w, rgb_params.h);
        // printf("[OAK_D] Focal Length (fx, fy): %f, %f\n", rgb_params.fx, rgb_params.fy);
        // printf("[OAK_D] Principal Point (cx, cy): %f, %f\n", rgb_params.cx, rgb_params.cy);
        // printf("[OAK_D] Radial (k1, k2, p1, p2, k3, k4, k5, k6): %f, %f, %f, %f, %f, %f, %f, %f\n",
        //        rgb_params.k1, rgb_params.k2,  rgb_params.p1, rgb_params.p2, rgb_params.k3, rgb_params.k4, rgb_params.k5, rgb_params.k6);

        // printf("[OAK_D] depth Camera Intrinsics (%d, %d):\n",depth_params.w, depth_params.h);
        // printf("[OAK_D] Focal Length (fx, fy): %f, %f\n", depth_params.fx, depth_params.fy);
        // printf("[OAK_D] Principal Point (cx, cy): %f, %f\n", depth_params.cx, depth_params.cy);


        // extract data from que
        auto queue = device.getOutputQueue("xout", 10, true);
        auto msg_grp = queue->get<dai::MessageGroup>();

        // delete initial frames
        for(int i = 0; i < 10; i++)
        {
            msg_grp->get<dai::ImgFrame>("rgb");
            msg_grp->get<dai::ImgFrame>("depth");
        }

        cv::Mat rgb_frm = msg_grp->get<dai::ImgFrame>("rgb")->getCvFrame();
        cv::Mat depth_frm= msg_grp->get<dai::ImgFrame>("depth")->getCvFrame();
        if(rgb_frm.empty())
        {
            throw std::runtime_error("[OAK_D] No RGB frame found in synced stream!");
        }

        // cv::imshow("color", rgb_frm);
        // cv::imshow("depth", depth_frm);

        mtx.lock();
        cur_rbg_img[cam_idx] = rgb_frm.clone();
        cur_rgb_params[cam_idx] = rgb_params;

        cur_depth_img[cam_idx] = depth_frm.clone();
        cur_depth_params[cam_idx] = depth_params;
        mtx.unlock();

        // Q_EMIT signal_captured(cam_idx);
        make_pts(cam_idx);

        return true;
    }
    catch(const std::runtime_error &e)
    {
        printf("Caught exception: %s\n", e.what());
    }
    catch(...)
    {
        printf("[OAK_D] error %d\n", cam_idx);
        return false;
    }
}

void OAK_D::make_pts(int cam_idx)
{
    cv::Mat depth = get_depth_img(cam_idx);
    if(depth.empty())
    {
        printf("[REALSENSE] Depth image is empty!\n");
        return;
    }
    if(depth.type() != CV_16UC1)
    {
        printf("[OAK_D] Converting %d type to CV_16UC1...\n",depth.type());
        depth.convertTo(depth, CV_16UC1);
    }

    CAM_PARAMS depth_params = get_depth_params(cam_idx);

    float near    = 0.1f;
    float far     = 3.0f;
    int w_step = 5;
    int h_step = 5;

    // set points
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(depth_params.h/h_step * depth_params.w/w_step);

    for(int v = 0; v < depth_params.h; v+=h_step)
    {
        for(int u = 0; u < depth_params.w; u+=w_step)
        {
            const float z = depth.at<uint16_t>(v, u) * 0.001f;

            if(z < near || far < z)
                continue;
            const float x = (u - depth_params.cx) * z / depth_params.fx;
            const float y = (v - depth_params.cy) * z / depth_params.fy;

            pts.push_back(Eigen::Vector3d(x,y,z));
        }
    }

    if(pts.size() > 0)
    {
        // update
        mtx.lock();
        cur_pts[cam_idx] = pts;
        mtx.unlock();
    }
    else
    {
        printf("[OAK_D] pts are empty\n");
    }
}
