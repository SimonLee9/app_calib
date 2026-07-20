#ifndef OAK_D_H
#define OAK_D_H

#include "global_defines.h"
#include "utils.h"

// depthai
#include "depthai/depthai.hpp"

#include <QObject>

// modules
#include "config.h"

class OAK_D : public QObject
{
    Q_OBJECT
public:
    explicit OAK_D(QObject *parent = nullptr);
    ~OAK_D();

    // storage
    std::mutex mtx;

    // other modules
    CONFIG *config = NULL;

    cv::Mat get_rgb_img(int cam_idx);
    cv::Mat get_depth_img(int cam_idx);

    CAM_PARAMS get_rgb_params(int cam_idx);
    CAM_PARAMS get_depth_params(int cam_idx);

    std::vector<Eigen::Vector3d> get_cur_pts(int cam_idx);

    // funcs
    bool grab(int cam_idx);
    bool grab_rgb(int cam_idx);
    bool grab_rgb_depth(int cam_idx);

    void make_pts(int cam_idx);

    // storage
    cv::Mat cur_rbg_img[6];
    cv::Mat cur_depth_img[6];

    CAM_PARAMS cur_rgb_params[6];
    CAM_PARAMS cur_depth_params[6];

    std::vector<Eigen::Vector3d> cur_pts[6];

Q_SIGNALS:
    void signal_captured(int cam_idx);
};

#endif // OAK_D_H
