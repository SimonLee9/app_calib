#ifndef GLOBAL_DEFINES_H
#define GLOBAL_DEFINES_H


// qt
#include <QObject>
#include <QFileInfo>
#include <QTimer>
#include <QDir>
#include <QJsonObject>
#include <QJsonDocument>
#include <QJsonArray>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QString>
#include <QSettings>
#include <QTextStream>
#include <QJsonDocument>
#include <QJsonValue>
#include <QJsonArray>
#include <QJsonObject>


// Eigen
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
namespace Eigen
{
typedef Eigen::Matrix<double,5,1> Vector5d;
typedef Eigen::Matrix<double,6,1> Vector6d;
typedef Eigen::Matrix<double,7,1> Vector7d;
}


// vtk
#include <QVTKOpenGLNativeWidget.h>
// #include <vtkCamera.h>
// #include <vtkCubeSource.h>
// #include <vtkDataObjectToTable.h>
#include <vtkElevationFilter.h>
#include <vtkGenericOpenGLRenderWindow.h>
// #include <vtkNamedColors.h>
// #include <vtkNew.h>
// #include <vtkPolyDataMapper.h>
// #include <vtkQtTableView.h>
#include <vtkRenderWindow.h>
#include <vtkRenderer.h>
#include <vtkSphereSource.h>
// #include <vtkVersion.h>
// #include <vtkWindowToImageFilter.h>


// pcl
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/visualization/cloud_viewer.h>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/obj_io.h>
#include <pcl/kdtree/kdtree_flann.h>


// sophus
#define SOPHUS_USE_BASIC_LOGGING
#include <sophus/geometry.hpp>
#include <sophus/se3.hpp>
#include <sophus/interpolate.hpp>


// STL
#include <iostream>
#include <thread>
#include <mutex>
#include <queue>
#include <stdint.h>

#ifdef emit
#undef emit
#endif
#include <tbb/concurrent_queue.h>


// nanoflann
#include "nanoflann.hpp"


// opencv
#include "cv_to_qt.h"
#include <opencv2/opencv.hpp>
#include <opencv2/ximgproc.hpp>


// pdal
#include <pdal/PointTable.hpp>
#include <pdal/PointView.hpp>
#include <pdal/Dimension.hpp>
#include <pdal/Options.hpp>
#include <pdal/io/BufferReader.hpp>
#include <pdal/io/LasWriter.hpp>
#include <pdal/io/LasReader.hpp>
#include <pdal/StageFactory.hpp>



// defines
#define ACC_G 9.80665
#define N2S (1.0e-9)
#define S2N (1.0e9)
#define U2S (1.0e-6) // microsec to sec
#define S2U (1.0e6) // sec to microsec
#define M2S (1.0e-3) // millisec to sec
#define S2M (1.0e3) // sec to millisec
#define D2R (M_PI/180.0)
#define R2D (180.0/M_PI)
#define toWrap(rad) (std::atan2(std::sin(rad), std::cos(rad)))
#define deltaRad(ed,st) (std::atan2(std::sin(ed - st), std::cos(ed - st)))

struct PT_XYZR
{
    double x = 0;
    double y = 0;
    double z = 0;
    double r = 0;
    double intensity = 0;   // SICK getReflectivity()/255.0 (0..1). app_slamnav2 reflects[]와 동일 규약
};

struct RAW_PT_XYZR
{
    double t0 = 0.;
    double t1 = 0.;
    double t_inc = 0.;

    std::vector<PT_XYZR> pt;

    RAW_PT_XYZR() = default;

    RAW_PT_XYZR(const RAW_PT_XYZR& other)
        : t0(other.t0),
          t1(other.t1),
          t_inc(other.t_inc),
          pt(other.pt)
    {
    }

    RAW_PT_XYZR& operator=(const RAW_PT_XYZR& other)
    {
        if(this != &other)
        {
            t0 = other.t0;
            t1 = other.t1;
            t_inc = other.t_inc;
            pt = other.pt;
        }
        return *this;
    }

    RAW_PT_XYZR(RAW_PT_XYZR&& other) noexcept
        : t0(other.t0),
          t1(other.t1),
          t_inc(other.t_inc),
          pt(std::move(other.pt))
    {
    }

    RAW_PT_XYZR& operator=(RAW_PT_XYZR&& other) noexcept
    {
        if (this != &other) {
            t0 = other.t0;
            t1 = other.t1;
            t_inc = other.t_inc;
            pt = std::move(other.pt);
        }
        return *this;
    }
};

struct TIME_IMG
{
    double t = 0.;
    int cam_idx = -1;   // 프레임 출처 카메라 (stale/타카메라 서보 방지)
    cv::Mat img;

    TIME_IMG() = default;
    TIME_IMG(const TIME_IMG& img)
        : t(img.t), cam_idx(img.cam_idx)
    {
        this->img = img.img.clone();
    }
    TIME_IMG& operator=(const TIME_IMG& img)
    {
        if (this != &img)
        {
            this->t = img.t;
            this->cam_idx = img.cam_idx;
            this->img = img.img.clone();
        }
        return *this;
    }
};

struct CAM_INTRINSIC
{
    int w = 0;
    int h = 0;

    double fx = 0.;
    double fy = 0.;
    double cx = 0.;
    double cy = 0.;

    double k1 = 0.;
    double k2 = 0.;
    double k3 = 0.;
    double k4 = 0.;
    double k5 = 0.;
    double k6 = 0.;
    double p1 = 0.;
    double p2 = 0.;

    int coef_num = 0;

    CAM_INTRINSIC()
    {
    }

    CAM_INTRINSIC(const CAM_INTRINSIC& p)
        : w(p.w), h(p.h),
          fx(p.fx), fy(p.fy), cx(p.cx), cy(p.cy),
          k1(p.k1), k2(p.k2), k3(p.k3), k4(p.k4), k5(p.k5), k6(p.k6),
          p1(p.p1), p2(p.p2), coef_num(p.coef_num)
    {
    }

    CAM_INTRINSIC& operator=(const CAM_INTRINSIC& p)
    {
        w = p.w;
        h = p.h;

        fx = p.fx;
        fy = p.fy;
        cx = p.cx;
        cy = p.cy;

        k1 = p.k1;
        k2 = p.k2;
        k3 = p.k3;
        k4 = p.k4;
        k5 = p.k5;
        k6 = p.k6;
        p1 = p.p1;
        p2 = p.p2;

        coef_num = p.coef_num;
        return *this;
    }
};

enum class INTRINSIC_OPTION
{
    INTERNEAL,
    CUSTOM
};

#endif
