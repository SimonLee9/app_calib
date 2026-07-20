#ifndef UTILE_H
#define UTILE_H

#include "global_defines.h"

#include <opencv2/aruco/charuco.hpp>

double get_time();
QString get_time_str(); // return RVO

Eigen::Matrix4d ZYX_to_TF(double tx, double ty, double tz, double rx, double ry, double rz); // return RVO
Eigen::Vector6d TF_to_ZYX(const Eigen::Matrix4d& TF); // return RVO
Eigen::Matrix4d string_to_TF(const QString& str); // return RVO
QString TF_to_string(const Eigen::Matrix4d& TF); // return RVO

Eigen::Vector6d TF_to_POSE(const Eigen::Matrix4d &TF); // return RVO
Eigen::Matrix4d POSE_to_TF(const Eigen::Vector6d& xi); // return RVO
void refine_pose(Eigen::Matrix4d& G);

std::array<std::uint8_t, 3> string_to_COLOR(const QString& str); // return RVO

std::array<double, 12> string_to_ORBBEC_INTRINSIC(const QString& str); // return RVO
std::vector<CAM_INTRINSIC> array_to_ORBBEC_INTRINSIC(const std::vector<std::array<double, 12>>& arr); // return RVO
std::array<double, 12> ORBBEC_INTRINSIC_to_array(CAM_INTRINSIC param); // return RVO

int string_to_CHARUCO_DICT(const QString& str);

inline double rad2deg(double r) { return r * 180.0 / M_PI; }
#endif
