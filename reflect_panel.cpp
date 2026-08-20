#include "reflect_panel.h"

namespace reflect_panel
{

std::vector<PanelHit> detect(const RAW_PT_XYZR& scan, const Params& prm)
{
    std::vector<PanelHit> hits;

    // 1) intensity 게이트 (app_slamnav2 sick.cpp와 동일: rssi/255 >= threshold)
    //    순서는 원본 스캔의 각도 순서를 유지 (인접성 판정에 필요). intensity도 같이 들고 다녀야
    //    reference 패치의 실측 반사율(자가진단용)을 나중에 계산할 수 있다.
    std::vector<Eigen::Vector2d> gated;
    std::vector<double> gated_intensity;
    gated.reserve(scan.pt.size());
    gated_intensity.reserve(scan.pt.size());
    for(const auto& p : scan.pt)
    {
        if(p.intensity >= prm.intensity_threshold)
        {
            gated.emplace_back(p.x, p.y);
            gated_intensity.push_back(p.intensity);
        }
    }
    if(gated.empty())
    {
        return hits;
    }

    // 2) 인접점 물리거리로 클러스터링 (production Cluster()와 동일 원리) — 낱장 스트립 단위
    std::vector<std::vector<Eigen::Vector2d>> clusters;
    std::vector<std::vector<double>> cluster_intensity;
    std::vector<Eigen::Vector2d> cur;
    std::vector<double> cur_intensity;
    cur.push_back(gated[0]);
    cur_intensity.push_back(gated_intensity[0]);
    for(size_t i = 1; i < gated.size(); ++i)
    {
        double gap = (gated[i] - gated[i-1]).norm();
        if(gap > prm.cluster_gap_m)
        {
            clusters.push_back(cur);
            cluster_intensity.push_back(cur_intensity);
            cur.clear();
            cur_intensity.clear();
        }
        cur.push_back(gated[i]);
        cur_intensity.push_back(gated_intensity[i]);
    }
    clusters.push_back(cur);
    cluster_intensity.push_back(cur_intensity);

    // 최소 포인트 미달 클러스터 제거 + 폭/중심/평균반사율 계산 (기존 line2d PCA 재사용)
    struct ClusterInfo
    {
        std::vector<Eigen::Vector2d> pts;
        double width_m;
        Eigen::Vector2d centroid;
        double avg_intensity;
        double rms;             // line2d 직선 적합 RMS 잔차 [m]
        double straight_ratio;  // PCA 고유값비 l0/l1 (0에 가까울수록 직선)
    };
    std::vector<ClusterInfo> valid;
    for(size_t ci = 0; ci < clusters.size(); ++ci)
    {
        auto& c = clusters[ci];
        if((int)c.size() < prm.min_points)
        {
            continue;
        }
        line2d::LineModel lm = line2d::fitLinePCA(c);
        double sum_i = 0.0;
        for(double v : cluster_intensity[ci]) sum_i += v;
        valid.push_back({c, lm.length, lm.mu, sum_i / (double)cluster_intensity[ci].size(), lm.rms, lm.straight_ratio});
    }
    if(valid.empty())
    {
        return hits;
    }

    // 3) 낱장 스트립을 "세트"로 재그룹 (스트립 간 간격 <= group_gap_m 이면 같은 세트).
    //    세트 크기가 far_below_count와 일치하면 FAR_BELOW 후보. 그 외(FAR_ABOVE 포함, 단일
    //    조각)는 개별 폭 분류로 처리.
    std::vector<std::vector<size_t>> groups;
    std::vector<size_t> cur_group;
    cur_group.push_back(0);
    for(size_t i = 1; i < valid.size(); ++i)
    {
        double gap = (valid[i].centroid - valid[i-1].centroid).norm();
        if(gap > prm.group_gap_m)
        {
            groups.push_back(cur_group);
            cur_group.clear();
        }
        cur_group.push_back(i);
    }
    groups.push_back(cur_group);

    // 단일 조각으로 판정하는 존만 등록 — ABOVE/BELOW는 조각 폭이 둘 다 60mm로 같아 개수+
    // 간격 없이는 단일 조각 매칭으로 구분 불가하므로 여기 넣지 않는다(아래 그룹 판정에서 처리).
    const std::vector<WidthClass> classes = {
        {"center", prm.center_width_m},
        {"far_above", prm.far_above_width_m},
        {"reference", prm.reference_width_m},
    };

    auto width_matches = [&](double measured_m, double expected_m) -> bool
    {
        if(measured_m <= 0.0 || expected_m <= 0.0)
        {
            return false;
        }
        return std::abs(std::log(measured_m / expected_m)) <= std::log(prm.max_width_ratio);
    };

    // 세트 조각 사이 빈 간격 전용 — 폭보다 타이트한 허용비 (Params::max_gap_ratio 주석 참조)
    auto gap_matches = [&](double measured_m, double expected_m) -> bool
    {
        if(measured_m <= 0.0 || expected_m <= 0.0)
        {
            return false;
        }
        return std::abs(std::log(measured_m / expected_m)) <= std::log(prm.max_gap_ratio);
    };

    // 그룹(g)이 "조각 개수 count, 조각 폭 piece_width_m, 조각 사이 빈 간격 gap_m" 패턴에
    // 맞는지 검사. ABOVE/BELOW/FAR_BELOW가 모두 이 형태.
    // 폭은 개별 조각이 아니라 "조각 평균"으로 검사 — 개별 조각 폭은 점 2~3개 차이로 크게
    // 출렁여(실측 25~50mm) 조각 하나 때문에 프레임마다 판정이 널뛰던 것을 평균으로 상쇄.
    // 간격은 중심간격이 아니라 "모서리간격"(중심간격 - 양쪽 실측 반폭)으로 검사(08-20):
    // 연속된 단일판이 반사강도 순간 저하로 가운데가 끊기면 2조각+중심간격이 우연히 세트
    // 규격에 걸릴 수 있는데, 그 "간격"은 점 몇 개 빠진 좁은 구멍(13~40mm)일 뿐이라
    // 실제 빈 공백(BELOW 80mm 등)과 모서리간격에서 확실히 갈라짐.
    auto group_matches = [&](const std::vector<size_t>& g, int count, double piece_width_m, double gap_m) -> bool
    {
        if((int)g.size() != count)
        {
            return false;
        }
        double sum_w = 0.0;
        for(size_t idx : g)
        {
            sum_w += valid[idx].width_m;
        }
        if(!width_matches(sum_w / (double)g.size(), piece_width_m))
        {
            return false;
        }
        for(size_t i = 1; i < g.size(); ++i)
        {
            double centroid_gap = (valid[g[i]].centroid - valid[g[i-1]].centroid).norm();
            double edge_gap = centroid_gap - (valid[g[i]].width_m + valid[g[i-1]].width_m) * 0.5;
            if(edge_gap <= 0.0 || !gap_matches(edge_gap, gap_m))
            {
                return false;
            }
        }
        return true;
    };

    for(const auto& g : groups)
    {
        if(g.size() == 1)
        {
            // 단일 조각 — 근처에 다른 조각이 없으므로 폭으로만 존을 분류
            size_t idx = g[0];
            PanelHit hit;
            hit.width_m = valid[idx].width_m;
            hit.num_pts = (int)valid[idx].pts.size();
            hit.range_m = valid[idx].centroid.norm();
            hit.bearing_deg = std::atan2(valid[idx].centroid.y(), valid[idx].centroid.x()) * R2D;
            hit.points = valid[idx].pts;
            hit.avg_intensity = valid[idx].avg_intensity;
            hit.rms_m = valid[idx].rms;
            hit.straight_ratio = valid[idx].straight_ratio;

            // 로그공간에서 최근접 기대폭 클래스 선택 (배수 관계인 클래스들에 적합)
            double best_ratio = std::numeric_limits<double>::infinity();
            std::string best_name;
            for(const auto& wc : classes)
            {
                if(wc.width_m <= 0.0 || hit.width_m <= 0.0)
                {
                    continue;
                }
                double ratio = std::abs(std::log(hit.width_m / wc.width_m));
                if(ratio < best_ratio)
                {
                    best_ratio = ratio;
                    best_name = wc.name;
                }
            }

            if(best_ratio <= std::log(prm.max_width_ratio))
            {
                if(best_name == "center") hit.zone = Zone::CENTER;
                else if(best_name == "far_above") hit.zone = Zone::FAR_ABOVE;
                else if(best_name == "reference") hit.zone = Zone::REFERENCE;
            }
            else
            {
                hit.zone = Zone::UNKNOWN;
            }

            hits.push_back(hit);
            continue;
        }

        // 2개 이상 — group_gap_m 이내로 서로 붙어 있으므로 몇 개가 잡히든 항상 하나의
        // 물리적 플레이트로 간주해 하나의 hit으로 합친다(사용자 확인, 08-19: "포인트들이
        // 가까이 있으면 하나의 플레이트로 봐야 한다" — 개수가 안 맞는다고 조각조각 쪼개서
        // 따로 표시하면 안 됨). BELOW(60mm x2)와 FAR_BELOW(20mm x2)는 둘 다 조각 2장이라
        // 실측 평균폭 ~30mm가 허용율 2.0에서 두 창에 동시에 걸릴 수 있음(4.5m 실증, 08-20)
        // → 고정 순서가 아니라 로그공간에서 더 가까운 기대폭의 존을 선택.
        double avg_w = 0.0;
        for(size_t idx : g) avg_w += valid[idx].width_m;
        avg_w /= (double)g.size();

        Zone zone = Zone::UNKNOWN;
        if(group_matches(g, prm.above_count, prm.above_width_m, prm.above_gap_m))
        {
            zone = Zone::ABOVE;
        }
        else
        {
            double best_dist = std::numeric_limits<double>::infinity();
            if(group_matches(g, prm.below_count, prm.below_width_m, prm.below_gap_m))
            {
                best_dist = std::abs(std::log(avg_w / prm.below_width_m));
                zone = Zone::BELOW;
            }
            if((int)g.size() == prm.far_below_count && width_matches(avg_w, prm.far_below_width_m))
            {
                double d = std::abs(std::log(avg_w / prm.far_below_width_m));
                if(d < best_dist)
                {
                    zone = Zone::FAR_BELOW;
                }
            }
        }

        PanelHit hit;
        Eigen::Vector2d sum_c = Eigen::Vector2d::Zero();
        double sum_i = 0.0;
        double max_rms = 0.0;
        double max_straight_ratio = 0.0;
        double sum_width = 0.0;
        for(size_t idx : g)
        {
            hit.points.insert(hit.points.end(), valid[idx].pts.begin(), valid[idx].pts.end());
            sum_c += valid[idx].centroid;
            sum_i += valid[idx].avg_intensity;
            max_rms = std::max(max_rms, valid[idx].rms);
            max_straight_ratio = std::max(max_straight_ratio, valid[idx].straight_ratio);
            sum_width += valid[idx].width_m;
        }
        sum_c /= (double)g.size();
        hit.num_pts = (int)hit.points.size();
        hit.piece_count = (int)g.size();
        hit.range_m = sum_c.norm();
        hit.bearing_deg = std::atan2(sum_c.y(), sum_c.x()) * R2D;
        hit.width_m = 0.0; // 합쳐진 플레이트 — 조각 하나의 폭은 의미 없음
        hit.avg_intensity = sum_i / (double)g.size();
        hit.rms_m = max_rms;                       // 조각 중 최악값 — 묶음 전체의 직선성 진단
        hit.straight_ratio = max_straight_ratio;
        hit.avg_piece_width_m = sum_width / (double)g.size();
        if(g.size() > 1)
        {
            double sum_gap = 0.0;
            for(size_t i = 1; i < g.size(); ++i)
            {
                sum_gap += (valid[g[i]].centroid - valid[g[i-1]].centroid).norm();
            }
            hit.avg_piece_gap_m = sum_gap / (double)(g.size() - 1);
        }
        hit.zone = zone;
        hits.push_back(hit);
    }

    return hits;
}

QString zone_guidance(Zone z)
{
    switch(z)
    {
    case Zone::CENTER:     return "[OK] center — level";
    case Zone::ABOVE:      return "[ABOVE] tilt DOWN";
    case Zone::BELOW:      return "[BELOW] tilt UP";
    case Zone::FAR_ABOVE:  return "[FAR ABOVE] tilt DOWN — a lot";
    case Zone::FAR_BELOW:  return "[FAR BELOW] tilt UP — a lot";
    case Zone::REFERENCE:  return "[REF] reference patch";
    default:                return "[?] width mismatch — ignored";
    }
}

}
