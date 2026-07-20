#ifndef UTILE_CPP
#define UTILE_CPP

#include "utile.h"
#include "color.h"

double st_time_for_get_time = get_time();
double get_time()
{
    std::chrono::time_point<std::chrono::system_clock> t = std::chrono::system_clock::now();
    auto time_stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
    return (time_stamp * 1.0e-9) - st_time_for_get_time;
}

QString get_time_str()
{
    QString str = QDateTime::currentDateTime().toString("yyyy-MM-dd_hh:mm:ss.zzz");
    str.replace("-", "_");
    str.replace(",", "_");
    str.replace(".", "_");
    return str;
}

Eigen::Matrix4d ZYX_to_TF(double tx, double ty, double tz, double rx, double ry, double rz)
{
    // rx, ry, rz must be radian
    Eigen::AngleAxisd Rz(rz, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd Ry(ry, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rx(rx, Eigen::Vector3d::UnitX());

    Eigen::Quaternion<double> q = Rz * Ry * Rx;

    Eigen::Matrix4d res;
    res.setIdentity();

    res.block(0,0,3,3) = q.matrix();
    res(0,3) = tx;
    res(1,3) = ty;
    res(2,3) = tz;
    res(3,3) = 1;
    return res;
}

Eigen::Vector6d TF_to_ZYX(const Eigen::Matrix4d& TF)
{
    double tx = TF(0,3);
    double ty = TF(1,3);
    double tz = TF(2,3);

    Eigen::Matrix3d R = TF.block(0,0,3,3);
    Eigen::Vector3d euler = R.eulerAngles(2,1,0);

    double rx = euler[2];
    double ry = euler[1];
    double rz = euler[0];

    Eigen::Vector6d res;
    res[0] = tx;
    res[1] = ty;
    res[2] = tz;
    res[3] = rx;
    res[4] = ry;
    res[5] = rz;

    return res;
}

Eigen::Matrix4d string_to_TF(const QString& str)
{
    // string is ZYX euler "tx,ty,tz,rx,ry,rz" (meter, deg)
    QStringList list = str.split(",");
    if(list.size() != 6)
    {
        printf(COLOR_YELLOW "TF string invalid\n" COLOR_WHITE);
        return Eigen::Matrix4d::Identity();
    }

    double tx = list[0].toDouble();
    double ty = list[1].toDouble();
    double tz = list[2].toDouble();
    double rx = list[3].toDouble()*D2R;
    double ry = list[4].toDouble()*D2R;
    double rz = list[5].toDouble()*D2R;

    Eigen::AngleAxisd Rz(rz, Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd Ry(ry, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rx(rx, Eigen::Vector3d::UnitX());

    Eigen::Quaternion<double> q = Rz * Ry * Rx;

    Eigen::Matrix4d res;
    res.setIdentity();

    res.block(0,0,3,3) = q.matrix();
    res(0,3) = tx;
    res(1,3) = ty;
    res(2,3) = tz;
    return res;
}

QString TF_to_string(const Eigen::Matrix4d& TF)
{
    // string is ZYX euler "tx,ty,tz,rx,ry,rz" (meter, deg)
    double tx = TF(0,3);
    double ty = TF(1,3);
    double tz = TF(2,3);

    Eigen::Matrix3d R = TF.block(0,0,3,3);
    Eigen::Vector3d euler = R.eulerAngles(2,1,0);

    double rx = euler[2]*R2D;
    double ry = euler[1]*R2D;
    double rz = euler[0]*R2D;

    // asprintf는 static: 인스턴스 호출은 결과를 버림
    QString res = QString::asprintf("%f,%f,%f,%f,%f,%f", tx, ty, tz, rx, ry, rz);
    return res;
}

Eigen::Vector6d TF_to_POSE(const Eigen::Matrix4d &TF)
{
    Sophus::Vector6d _xi = Sophus::SE3d(TF).log();

    Eigen::Vector6d xi;
    xi[0] = _xi[0];
    xi[1] = _xi[1];
    xi[2] = _xi[2];
    xi[3] = _xi[3];
    xi[4] = _xi[4];
    xi[5] = _xi[5];

    return xi;
}

Eigen::Matrix4d POSE_to_TF(const Eigen::Vector6d &xi)
{
    Sophus::Vector6d _xi;
    _xi[0] = xi[0];
    _xi[1] = xi[1];
    _xi[2] = xi[2];
    _xi[3] = xi[3];
    _xi[4] = xi[4];
    _xi[5] = xi[5];

    return Sophus::SE3d::exp(_xi).matrix();
}

void refine_pose(Eigen::Matrix4d& G)
{
    G = Sophus::SE3d::fitToSE3(G).matrix();
}

std::array<std::uint8_t, 3> string_to_COLOR(const QString& str)
{
    QStringList list = str.split(",");
    if (list.size() != 3)
    {
        printf(COLOR_YELLOW "COLOR string invalid\n" COLOR_WHITE);
        return std::array<std::uint8_t, 3>{0, 0, 0};
    }

    bool ok_r, ok_g, ok_b;
    int r = list[0].toInt(&ok_r);
    int g = list[1].toInt(&ok_g);
    int b = list[2].toInt(&ok_b);

    if (!ok_r || !ok_g || !ok_b)
    {
        printf(COLOR_YELLOW "COLOR string contains invalid numbers\n" COLOR_WHITE);
        return std::array<std::uint8_t, 3>{0, 0, 0};
    }

    // Clamp to 0~255 range
    r = std::clamp(r, 0, 255);
    g = std::clamp(g, 0, 255);
    b = std::clamp(b, 0, 255);

    return std::array<std::uint8_t, 3>{
        static_cast<std::uint8_t>(r),
        static_cast<std::uint8_t>(g),
        static_cast<std::uint8_t>(b)
    };
}

std::array<double, 12> string_to_ORBBEC_INTRINSIC(const QString& str)
{
    QStringList list = str.split(",");
    if(list.size() != 12)
    {
        printf(COLOR_YELLOW "ORBBEC INTRINSIC string invalid\n" COLOR_WHITE);
        return std::array<double, 12>{0.,};
    }

    std::array<double, 12> p;
    for(int idx = 0; idx < 12; ++idx)
    {
        p[idx] = list[idx].toDouble();
    }

    return p;
}

std::vector<CAM_INTRINSIC> array_to_ORBBEC_INTRINSIC(const std::vector<std::array<double, 12>>& arr)
{
    std::vector<CAM_INTRINSIC> param(arr.size());

    for(size_t i = 0; i < arr.size(); ++i)
    {
        param[i].cx = arr[i][0];
        param[i].cy = arr[i][1];
        param[i].fx = arr[i][2];
        param[i].fy = arr[i][3];
        param[i].k1 = arr[i][4];
        param[i].k2 = arr[i][5];
        param[i].k3 = arr[i][6];
        param[i].k4 = arr[i][7];
        param[i].k5 = arr[i][8];
        param[i].k6 = arr[i][9];
        param[i].p1 = arr[i][10];
        param[i].p2 = arr[i][11];
        // coef_num 미설정 시 0 → charuco.cpp에서 0행 왜곡계수 Mat 생성 후 ptr 접근(UB)
        param[i].coef_num = 12;
    }

    return param;
}

std::array<double, 12> ORBBEC_INTRINSIC_to_array(CAM_INTRINSIC p)
{
    std::array<double, 12> arr = {p.cx, p.cy, p.fx, p.fy, p.k1, p.k2, p.k3, p.k4, p.k5, p.k6, p.p1, p.p2};
    return arr;
}

int string_to_CHARUCO_DICT(const QString& str)
{
    static const QMap<QString, int> dict_map = {
        { "DICT_4X4_50",    cv::aruco::DICT_4X4_50 },
        { "DICT_4X4_100",   cv::aruco::DICT_4X4_100 },
        { "DICT_4X4_250",   cv::aruco::DICT_4X4_250 },
        { "DICT_4X4_1000",  cv::aruco::DICT_4X4_1000 },
        { "DICT_5X5_50",    cv::aruco::DICT_5X5_50 },
        { "DICT_5X5_100",   cv::aruco::DICT_5X5_100 },
        { "DICT_5X5_250",   cv::aruco::DICT_5X5_250 },
        { "DICT_5X5_1000",  cv::aruco::DICT_5X5_1000 },
        { "DICT_6X6_50",    cv::aruco::DICT_6X6_50 },
        { "DICT_6X6_100",   cv::aruco::DICT_6X6_100 },
        { "DICT_6X6_250",   cv::aruco::DICT_6X6_250 },
        { "DICT_6X6_1000",  cv::aruco::DICT_6X6_1000 },
        { "DICT_7X7_50",    cv::aruco::DICT_7X7_50 },
        { "DICT_7X7_100",   cv::aruco::DICT_7X7_100 },
        { "DICT_7X7_250",   cv::aruco::DICT_7X7_250 },
        { "DICT_7X7_1000",  cv::aruco::DICT_7X7_1000 },
    };

    if (!dict_map.contains(str)) {
        printf(COLOR_RED "[CONFIG] false CHARUCO DICTIONARY: %s\n" COLOR_WHITE, str.toStdString().c_str());
        return -1;
    }

    return dict_map[str];
}


#endif
