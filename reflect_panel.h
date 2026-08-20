#ifndef REFLECT_PANEL_H
#define REFLECT_PANEL_H

#include "global_defines.h"
#include "line.h"

// 반사테이프 패널 기반 라이다 roll/pitch 레벨링.
// 물리 구성(08-19 재정의): CENTER=240mm 단일 고정 조각. ABOVE=60mm 조각 3장(조각 간격
// 40mm) 세트. BELOW=60mm 조각 2장(조각 간격 80mm) 세트. FAR_ABOVE=40mm 단일 조각.
// FAR_BELOW=20mm 조각 2장 세트. REFERENCE=480mm 단일 고정 조각(자가진단). 2D 라이다는
// 수평면 1층만 보므로 "몇 mm 위/아래"를 직접 잴 수 없지만, 현재 빔이 맞은 조각(들)의 폭·
// 개수·조각 간 간격(각도*거리로 환산)은 잴 수 있다 → 이 조합으로 어느 구간인지 판정.
namespace reflect_panel
{
    // ABOVE/BELOW: 조각 폭은 둘 다 60mm로 같아 폭만으로는 구분 불가 — 개수(3 vs 2)와 조각
    // 사이 간격(40mm vs 80mm)으로 구분한다(사용자 확인, 08-19).
    // FAR_ABOVE: ABOVE/BELOW보다 더 위에 부착되는 단일 조각(40mm, 그룹 불필요, 08-06 재정의).
    // FAR_BELOW: 더 아래에 부착되는 20mm 조각 2장 세트(개수+폭 매칭). 원거리에서는 두 조각
    // 사이 간격을 라이다가 못 갈라내 하나의 ~40mm 조각으로 보여 FAR_ABOVE와 오분류될 수 있음
    // — 각분해능 한계, 실기 검증 필요.
    // REFERENCE: 공인/문서화된 반사율의 기준 패치(사용자 요청, 08-05) — roll/pitch 신호가 아니라
    // 테이프 노후화·오염·온도 드리프트로 0.90 임계값 자체가 아직 유효한지 자가진단하는 용도.
    enum class Zone { CENTER, ABOVE, BELOW, FAR_ABOVE, FAR_BELOW, REFERENCE, UNKNOWN };

    struct WidthClass
    {
        std::string name;
        double width_m = 0.0;
    };

    struct Params
    {
        double intensity_threshold = 0.90;  // rssi/255, app_slamnav2 SICK 드라이버 기본값과 동일
        // 인접점 간 이 거리 넘으면 새 클러스터. ABOVE 조각 간격(40mm)보다 작아야 한다 — 그보다
        // 크면 3조각이 첫 클러스터링 단계에서 이미 하나로 뭉쳐 group_matches()가 개수/간격을
        // 볼 기회조차 없이 폭만으로 CENTER와 오분류됨(사용자 확인, 08-19). production 기본값
        // 0.05는 일반 장애물 클러스터링용이라 이 지그의 좁은 간격엔 안 맞음.
        double cluster_gap_m = 0.025;
        int    min_points = 3;              // 최소 클러스터 크기 (10mm 패치는 5m에서 점이 적음 — 실기 조정 필요할 수 있음)
        double max_width_ratio = 1.6;       // 최근접 기대폭과 이 비율 이내여야 인정, 벗어나면 UNKNOWN
        // 세트 조각 사이 "빈 간격" 검사 허용비 — 폭보다 훨씬 타이트하게(08-20). ABOVE 간격
        // 40mm와 BELOW 간격 80mm가 정확히 2배 관계라, 폭 허용비(2.0)를 그대로 쓰면 ABOVE에서
        // 조각 하나 죽은 것(간격 40 유지)이 BELOW 검사(40~160mm)를 경계 통과해 위아래가
        // 널뜀. 간격은 중심 기반이라 측정이 정확(±10mm)해 1.4로 조여도 진짜 세트는 통과.
        double max_gap_ratio = 1.4;

        // CENTER: 단일 고정 조각, 폭 매칭만으로 판정
        double center_width_m = 0.200;

        // ABOVE: 조각 3장 세트. 조각 폭 above_width_m, 조각 사이(중심-중심) 간격은
        // above_width_m + above_gap_m 근처여야 인정.
        double above_width_m = 0.010;
        int    above_count = 3;
        double above_gap_m = 0.040;

        // BELOW: 조각 2장 세트. 조각 폭 below_width_m(=above와 동일 60mm라 폭만으로는
        // ABOVE와 구분 불가 — 개수+간격으로 구분), 간격은 below_width_m + below_gap_m.
        double below_width_m  = 0.020;
        int    below_count = 2;
        double below_gap_m = 0.080;

        // FAR_ABOVE: 단일 조각 폭 매칭(그룹 불필요, 08-06 재정의 — 기존 count 방식 폐기)
        double far_above_width_m = 0.040;

        // FAR_BELOW: 낱장 조각 간 간격이 group_gap_m 이하면 "같은 세트"로 묶고, 세트 크기가
        // far_below_count와 일치 + 각 조각 폭이 far_below_width_m에 근접해야 인정.
        // group_gap_m은 cluster_gap_m보다 커야 한다(낱장은 분리, 세트는 유지) — ABOVE/BELOW/
        // FAR_BELOW의 조각 사이 간격(40/80/20mm대) 전부보다 커야 세트로 묶인다.
        double group_gap_m = 0.15;
        int    far_below_count = 2;
        double far_below_width_m = 0.020;

        // 자가진단 기준 패치: 기존 2x 사다리(60/120/240mm)를 이어 480mm로 분리해 폭으로 식별.
        double reference_width_m = 0.480;
        // 기준 패치 실측 반사율이 이보다 낮으면 "테이프 노후화/오염/온도 드리프트 의심" 경고.
        // 실제 사용 재질의 문서화된 반사율값으로 튜닝할 것 — 기본값은 intensity_threshold와 동일한 placeholder.
        double reference_healthy_min = 0.90;
    };

    struct PanelHit
    {
        double bearing_deg = 0.0;
        double range_m = 0.0;
        double width_m = 0.0;
        int num_pts = 0;
        int piece_count = 1;   // 묶인 낱장 조각 개수(단일 조각=1) — ABOVE/BELOW/FAR_BELOW 진단용
        Zone zone = Zone::UNKNOWN;
        double avg_intensity = 0.0; // 클러스터 평균 rssi/255 — REFERENCE 자가진단용
        // line2d::fitLinePCA 품질 지표(묶인 조각이면 그 중 최댓값) — 반사점이 직선에서
        // 얼마나 벗어났는지 진단용(사용자 확인, 08-19). rms[m]=직선까지 수직거리 RMS,
        // straight_ratio=PCA 고유값비(l0/l1, 0에 가까울수록 직선)
        double rms_m = 0.0;
        double straight_ratio = 0.0;
        // 묶인 조각(piece_count>1)일 때만 의미 있음 — 조각 평균 폭/조각 간 평균(중심-중심) 간격.
        // ABOVE/BELOW 판정이 왜 실패했는지(폭 문제 vs 간격 문제) 구분하는 진단용(08-19)
        double avg_piece_width_m = 0.0;
        double avg_piece_gap_m = 0.0;
        std::vector<Eigen::Vector2d> points; // UI 마젠타 하이라이트용 원본 클러스터 포인트(라이다 원시 프레임)
    };

    // scan: 로봇/라이다 프레임 2D 포인트(이미 CALIB 적용된 좌표계면 그대로, 원시 라이다 프레임이면 원시 그대로 — 폭 측정은 강체변환에 불변이라 무관)
    std::vector<PanelHit> detect(const RAW_PT_XYZR& scan, const Params& prm);

    // Zone -> 안내 문구
    QString zone_guidance(Zone z);
}

#endif
