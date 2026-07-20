#pragma once
#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include <iostream>

namespace line2d
{

    struct Params
    {
        // 1) Range Jump Segmentation
        double delta_theta_rad = 0.004363323; // 예: 0.25deg = 0.00436 rad
        double jump_k = 3.0;                  // 동적 임계값 계수
        double jump_b = 0.03;                 // [m] 오프셋
        int    seg_min_pts = 10;

        // 2) Split-and-Merge
        double split_th = 0.03;               // [m] point-to-line 최대 오차
        int    piece_min_pts = 8;

        double merge_theta_th_deg = 4.0;      // [deg]
        double merge_gap_th = 0.08;           // [m] 인접 조각 end-to-end gap

        // 3) Refinement / Filtering
        double max_rms = 0.03;                // [m] 라인 RMS 잔차
        double straight_ratio_max = 0.02;     // lambda2/lambda1 (작을수록 직선)
        double min_length = 0.30;             // [m] 라인 길이
    };

    struct LineModel
    {
        // ax + by + c = 0, (a,b)는 unit normal
        Eigen::Vector2d n = Eigen::Vector2d(1,0);
        double c = 0.0;

        // 대표점/방향(편의)
        Eigen::Vector2d mu = Eigen::Vector2d::Zero(); // centroid
        Eigen::Vector2d dir = Eigen::Vector2d(0,1);   // unit direction

        // quality
        double rms = 0.0;
        double length = 0.0;
        double straight_ratio = 1.0; // lambda2/lambda1
        int num_pts = 0;

        // endpoints (라인 위로 투영된 구간)
        Eigen::Vector2d p0 = Eigen::Vector2d::Zero();
        Eigen::Vector2d p1 = Eigen::Vector2d::Zero();

        std::vector<Eigen::Vector2d> pts;
    };

    // Utils
    double deg2rad(double d);
    double pointLineDistance(const Eigen::Vector2d& p,
                             const Eigen::Vector2d& a,
                             const Eigen::Vector2d& b);
    bool isFinitePoint(const Eigen::Vector2d& p);

    // 1) Range Jump Segmentation
    // 거리 기반으로 유효한 점끼리 묶음
    // // s = r * theta 가 특정 거리 내에 있으면
    std::vector<std::vector<Eigen::Vector2d>> range_Segmentation(const std::vector<Eigen::Vector2d>& pts, const Params& prm);

    // 2) Split-and-Merge (Split Recursion)
    void splitRecursive(const std::vector<Eigen::Vector2d>& seg,
                        int s, int e,
                        const Params& prm,
                        std::vector<std::pair<int,int>>& pieces);

    std::vector<std::vector<Eigen::Vector2d>>
    splitAndMergeSplit(const std::vector<Eigen::Vector2d>& seg, const Params& prm);

    // 3) PCA Fit + Quality
    LineModel fitLinePCA(const std::vector<Eigen::Vector2d>& pts);

    // 4) Merge Neighbor Pieces
    double lineAngleRad(const LineModel& lm);
    double angleDiffRad(double a, double b);

    std::vector<std::vector<Eigen::Vector2d>>
    mergePieces(const std::vector<std::vector<Eigen::Vector2d>>& pieces, const Params& prm);

    // 5) Whole Pipeline
    std::vector<LineModel>
    extractLines2D(const std::vector<Eigen::Vector2d>& ordered_scan_pts, const Params& prm);

}
