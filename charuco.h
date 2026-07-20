#ifndef CHARUCO_H
#define CHARUCO_H


#include "global_defines.h"
#include "utile.h"
#include "color.h"

#include "config.h"
#include "cam.h"

#include <QObject>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/aruco.hpp>

class CHARUCO : public QObject
{
    Q_OBJECT

public:
    explicit CHARUCO(QObject* parent = nullptr);
    ~CHARUCO();

    void set_config(CONFIG* config);
    void set_cam(CAM* cam);

    // input_img, cam_idx, output : marker tf
    // out_corners: 검출된 charuco 코너(픽셀) — pose 추정 성공여부와 무관하게 채움 (커버리지 히트맵용)
    bool detect(cv::Mat& img, int cam_idx, Eigen::Matrix4d& cTm_tf, std::vector<cv::Point2f>* out_corners = nullptr);
    // rep_error: calibrateCameraCharuco reprojection error [px] - intrinsic 정확성 지표
    // per_view_errors: (입력 img 인덱스, 해당 뷰 오차 px) — 1.0px 초과 뷰 = 제외/재촬영 후보
    bool camera_calibration(std::vector<cv::Mat>& img, int cam_idx, CAM_INTRINSIC& intrinsic, double& rep_error,
                            std::vector<std::pair<int,double>>* per_view_errors = nullptr);
    void intrinsic_calibration(int cam_idx);



private:
    CONFIG* config;
    CAM* cam;

    int charuco_squares_columns;
    int charuco_squares_rows;
    double charuco_squares_length;
    double charuco_marker_length;
    int aruco_dict;

    // config에만 의존 → 매 detect/calib마다 재생성하지 않고 set_param에서 1회 구축
    cv::Ptr<cv::aruco::Dictionary> dictionary;
    cv::Ptr<cv::aruco::CharucoBoard> board;
    cv::Ptr<cv::aruco::DetectorParameters> detector_params;

private:
    void set_param();

private Q_SLOTS:


};

#endif
