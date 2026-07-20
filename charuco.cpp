#include "charuco.h"

CHARUCO::CHARUCO(QObject* parent) : QObject(parent)
{
}

CHARUCO::~CHARUCO()
{
}

void CHARUCO::set_param()
{
    charuco_squares_columns = config->get_charuco_squares_column();
    charuco_squares_rows = config->get_charuco_squares_row();
    charuco_squares_length = config->get_charuco_squares_length();
    charuco_marker_length = config->get_charuco_marker_length();
    aruco_dict = config->get_aruco_marker_dictionary();

    if(aruco_dict < 0)
    {
        printf(COLOR_RED "[CHARUCO] invalid ARUCO dictionary, board not built\n" COLOR_WHITE);
        return;
    }

    dictionary = cv::aruco::getPredefinedDictionary(aruco_dict);
    board = cv::aruco::CharucoBoard::create(
                charuco_squares_columns, charuco_squares_rows,
                charuco_squares_length, charuco_marker_length, dictionary);
    detector_params = cv::aruco::DetectorParameters::create();
}

void CHARUCO::set_config(CONFIG* config)
{
    this->config = config;
    set_param();
}

void CHARUCO::set_cam(CAM* cam)
{
    this->cam = cam;
}


bool CHARUCO::detect(cv::Mat& img, int cam_idx, Eigen::Matrix4d& cTm_tf, std::vector<cv::Point2f>* out_corners)
{
    CAM_INTRINSIC param;
    if(!cam->try_get_intrinsic(cam_idx, param))
    {
        printf(COLOR_RED "[CHARUCO] Fail to get camera intrinsic parameter\n" COLOR_WHITE);
        return false;
    }

    if(param.coef_num < 8)
    {
        // coef_num 0으로 들어오면 0행 Mat에 ptr 접근 → UB
        printf(COLOR_RED "[CHARUCO] invalid intrinsic (coef_num=%d)\n" COLOR_WHITE, param.coef_num);
        return false;
    }

    cv::Mat dc;
    dc = cv::Mat(param.coef_num, 1, CV_64F, cv::Scalar(0));
    dc.ptr<double>(0)[0] = param.k1;
    dc.ptr<double>(1)[0] = param.k2;
    dc.ptr<double>(2)[0] = param.p1;
    dc.ptr<double>(3)[0] = param.p2;
    dc.ptr<double>(4)[0] = param.k3;
    dc.ptr<double>(5)[0] = param.k4;
    dc.ptr<double>(6)[0] = param.k5;
    dc.ptr<double>(7)[0] = param.k6;

    cv::Matx33d cm;
    cm = cv::Matx33d(      param.fx, 0, param.cx,
                     0, param.fy, param.cy,
                     0, 0, 1);

    if(board.empty())
    {
        printf(COLOR_RED "[CHARUCO] board not initialized\n" COLOR_WHITE);
        return false;
    }

//    float board_width  = (charuco_squares_columns - 1) * charuco_squares_length;
//    float board_height = (charuco_squares_rows - 1) * charuco_squares_length;

//    for (auto& corner : board->chessboardCorners) {
//        corner.x -= board_width / 2.0;
//        corner.y -= board_height / 2.0;
//    }

    // board aruco_id set
//    for(size_t i =0; i < 20; ++i)
//    {
//        board->ids[i] = i;
//    }

    std::vector<int> aruco_ids;
    std::vector<std::vector<cv::Point2f>> aruco_corners;

    cv::aruco::detectMarkers(img, board->dictionary, aruco_corners, aruco_ids, detector_params);
    if(aruco_ids.empty())
    {
        printf(COLOR_WHITE "[CHARUCO] no aruco marker\n" COLOR_WHITE);
        return false;
    }

    // printf(COLOR_YELLOW "[CHARUCO] aruco ids number : %ld\n" COLOR_WHITE, aruco_ids.size());
    cv::aruco::drawDetectedMarkers(img, aruco_corners, aruco_ids, cv::Scalar(255, 255, 255));

    std::vector<int> charuco_ids;
    std::vector<cv::Point2f> charuco_corners;

    if(aruco_corners.size() >= 4)
    {
        cv::aruco::interpolateCornersCharuco(aruco_corners, aruco_ids, img, board, charuco_corners, charuco_ids);
        // printf(COLOR_WHITE "[CHARUCO] charuco marker num : %ld\n" COLOR_WHITE, charuco_ids.size());

        if(!charuco_corners.empty())
        {
            cv::aruco::drawDetectedCornersCharuco(img, charuco_corners, charuco_ids);
        }
    }

    // pose 추정 성공 여부와 무관하게 코너 검출 자체가 커버리지 신호(mrcal 관행)
    if(out_corners != nullptr)
    {
        *out_corners = charuco_corners;
    }

    cv::Mat vec_r, vec_t;
    bool valid = cv::aruco::estimatePoseCharucoBoard(charuco_corners, charuco_ids, board, cm, dc, vec_r, vec_t);
    if(!valid)
    {

        std::cout << COLOR_YELLOW << "[CHARUCO] no valid charuco\n" << COLOR_WHITE;
        return false;
    }

    cv::drawFrameAxes(img, cm, dc, vec_r, vec_t, 0.1, 10);

    cv::Mat R_cv;
    cv::Rodrigues(vec_r, R_cv);

    cTm_tf.block<4,4>(0,0) << R_cv.at<double>(0,0), R_cv.at<double>(0,1), R_cv.at<double>(0,2), vec_t.at<double>(0),
                            R_cv.at<double>(1,0), R_cv.at<double>(1,1), R_cv.at<double>(1,2), vec_t.at<double>(1),
                            R_cv.at<double>(2,0), R_cv.at<double>(2,1), R_cv.at<double>(2,2), vec_t.at<double>(2),
                            0                   , 0                     , 0                 , 1;

    return true;
}

bool CHARUCO::camera_calibration(std::vector<cv::Mat>& img, int cam_idx, CAM_INTRINSIC& intrinsic, double& rep_error,
                                 std::vector<std::pair<int,double>>* per_view_errors)
{
    if(img.empty())
    {
        printf(COLOR_RED "[CALIBRATION] empty image, quit calibration\n" COLOR_WHITE);
        return false;
    }

    if(cam_idx >= config->get_cam_sensor_num() || cam_idx < 0)
    {
        printf(COLOR_RED "[CALIBRATION] incorrect index, quit calibration\n" COLOR_WHITE);
        return false;
    }

    if(board.empty())
    {
        printf(COLOR_RED "[CALIBRATION] board not initialized, quit calibration\n" COLOR_WHITE);
        return false;
    }

    std::vector<std::vector<cv::Point2f>> all_charuco_corners;
    std::vector<std::vector<int>> all_charuco_ids;
    std::vector<int> accepted_idx; // 채택된 뷰 → 입력 img 인덱스 (per-view 오차 매핑용)
    all_charuco_corners.reserve(img.size());
    all_charuco_ids.reserve(img.size());

    for(int i = 0; i < (int)img.size(); ++i)
    {
        std::vector<int> aruco_id;
        std::vector<std::vector<cv::Point2f>> aruco_corner;
        cv::aruco::detectMarkers(img[i], board->dictionary, aruco_corner, aruco_id, detector_params);

        // interpolateCornersCharuco는 마커 0개면 CV_Assert로 앱 전체를 죽임 → 빈 뷰 건너뜀
        if(aruco_id.empty())
        {
            printf(COLOR_YELLOW "[CHARUCO] %d idx no marker, skip\n" COLOR_WHITE, i);
            continue;
        }

        std::vector<cv::Point2f> charuco_corner;
        std::vector<int> charuco_id;
        cv::aruco::interpolateCornersCharuco(aruco_corner, aruco_id, img[i], board, charuco_corner, charuco_id);

        if(charuco_id.size() <= 3)
        {
            printf(COLOR_YELLOW "[CHARUCO] %d idx charuco corner is less than 3, skip\n" COLOR_WHITE, i);
            continue;
        }

        all_charuco_corners.push_back(charuco_corner);
        all_charuco_ids.push_back(charuco_id);
        accepted_idx.push_back(i);
    }

    // image 중 절반 이상이 유용하지 않으면
    if(all_charuco_ids.size() * 2 <= img.size())
    {
        printf(COLOR_RED "[CHARUCO] no valid image, calibration stop\n" COLOR_WHITE);
        return false;
    }

    cv::Mat cm, dc;
    std::vector<cv::Mat> r_vecs, t_vecs;
    cv::Size img_size = img[0].size();
    int flag = 0;

    cv::Mat std_dev_intr, std_dev_extr, per_view_err;
    rep_error = cv::aruco::calibrateCameraCharuco(all_charuco_corners, all_charuco_ids, board,
                                 img_size, cm, dc, r_vecs, t_vecs,
                                 std_dev_intr, std_dev_extr, per_view_err, flag);

    if(per_view_errors != nullptr)
    {
        per_view_errors->clear();
        for(int v = 0; v < (int)per_view_err.total(); ++v)
        {
            per_view_errors->emplace_back(accepted_idx[v], per_view_err.at<double>(v));
        }
    }

    std::cout << "cm : \n" << cm << "\n dc : " << dc << "\n reprojection error : " << rep_error << " px" << std::endl;

    intrinsic.fx = cm.at<double>(0,0);
    intrinsic.fy = cm.at<double>(1,1);
    intrinsic.cx = cm.at<double>(0,2);
    intrinsic.cy = cm.at<double>(1,2);

    // flags=0이면 calibrateCameraCharuco는 5계수(k1,k2,p1,p2,k3)만 출력 → 5..7 접근은 OOB
    const int n_coef = (int)dc.total();
    auto coef_at = [&](int i) { return i < n_coef ? dc.at<double>(i) : 0.0; };

    intrinsic.k1 = coef_at(0);
    intrinsic.k2 = coef_at(1);
    intrinsic.p1 = coef_at(2);
    intrinsic.p2 = coef_at(3);
    intrinsic.k3 = coef_at(4);
    intrinsic.k4 = coef_at(5);
    intrinsic.k5 = coef_at(6);
    intrinsic.k6 = coef_at(7);

    intrinsic.coef_num = 12;

    return true;
}
