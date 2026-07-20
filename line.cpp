#include "line.h"

namespace line2d
{
    double deg2rad(double d){ return d*M_PI/180.0; }
    bool isFinitePoint(const Eigen::Vector2d& p){ return std::isfinite(p.x()) && std::isfinite(p.y()); }

    double pointLineDistance(const Eigen::Vector2d& p, const Eigen::Vector2d& a, const Eigen::Vector2d& b)
    {
        const Eigen::Vector2d ab = b - a;
        const double abn = ab.norm();
        if (abn < 1e-12) return (p - a).norm();
        const Eigen::Vector2d ap = p - a;
        const double cross = std::abs(ab.x()*ap.y() - ab.y()*ap.x());
        return cross / abn;
    }

    // ------------------------------ 1) Range Jump Segmentation ------------------------------
    std::vector<std::vector<Eigen::Vector2d>> range_Segmentation(const std::vector<Eigen::Vector2d>& pts, const Params& prm)
    {
        std::vector<std::vector<Eigen::Vector2d>> segs;
        if(pts.empty()) return segs;

        std::vector<Eigen::Vector2d> cur;
        cur.reserve(pts.size());

        auto flush = [&](){
            if ((int)cur.size() >= prm.seg_min_pts) segs.push_back(cur);
            cur.clear();
        };

        for(size_t i=0; i < pts.size(); ++i)
        {
            const auto& p = pts[i];
            // 유한하지 않으면 jump
            if( !isFinitePoint(p) ) { flush(); continue; }

            // cur이 비어있으면 push_back
            if (cur.empty())
            {
                cur.push_back(p);
                continue;
            }

            // 이전 pts와 비교.
            const Eigen::Vector2d& prev = cur.back();
            const double di = (p - prev).norm();
            const double ri = prev.norm();
            const double dyn_th = prm.jump_k * (ri * prm.delta_theta_rad) + prm.jump_b;

            if(di > dyn_th)
            {
                flush();
                cur.push_back(p);
            }
            else cur.push_back(p);
        }
        flush();

        std::cout << " range_Segmentation segs : " << segs.size() << std::endl;
        return segs;
    }

    // ------------------------------ 2) Split-and-Merge (Split Recursion) ------------------------------
    void splitRecursive(const std::vector<Eigen::Vector2d>& seg, int s, int e, const Params& prm, std::vector<std::pair<int,int>>& pieces)
    {
        const int n = e - s + 1;
        if (n < prm.piece_min_pts) return;

        const Eigen::Vector2d& A = seg[s];
        const Eigen::Vector2d& B = seg[e];

        double max_d = -1.0;
        int max_i = -1;

        for(int i = s+1; i <= e-1; ++i)
        {
            const double d = pointLineDistance(seg[i], A, B);
            if (d > max_d)
            {
                max_d = d;
                max_i = i;
            }
        }

        if(max_d > prm.split_th && max_i > s && max_i < e)
        {
            splitRecursive(seg, s, max_i, prm, pieces);
            splitRecursive(seg, max_i, e, prm, pieces);
        }
        else pieces.emplace_back(s, e);
    }


    std::vector<std::vector<Eigen::Vector2d>> splitAndMergeSplit(const std::vector<Eigen::Vector2d>& seg, const Params& prm)
    {
        std::vector<std::pair<int,int>> pieces_idx;
        if((int)seg.size() < prm.piece_min_pts) return {};

        splitRecursive(seg, 0, (int)seg.size()-1, prm, pieces_idx);

        std::vector<std::vector<Eigen::Vector2d>> pieces;
        pieces.reserve(pieces_idx.size());
        for (auto [s,e] : pieces_idx)
        {
            if (e - s + 1 < prm.piece_min_pts) continue;
            pieces.emplace_back(seg.begin()+s, seg.begin()+e+1);
        }
        return pieces;
    }

    // ------------------------------ 3) PCA Fit + Quality ------------------------------
    LineModel fitLinePCA(const std::vector<Eigen::Vector2d>& pts)
    {
        LineModel lm;
        lm.num_pts = (int)pts.size();
        if (pts.size() < 2) return lm;

        Eigen::Vector2d mu = Eigen::Vector2d::Zero();
        for (const auto& p : pts) mu += p;
        mu /= (double)pts.size();

        Eigen::Matrix2d Cov = Eigen::Matrix2d::Zero();
        for (const auto& p : pts)
        {
            Eigen::Vector2d d = p - mu;
            Cov += d * d.transpose();
        }
        Cov /= (double)pts.size();

        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(Cov);
        const double l0 = es.eigenvalues()(0);
        const double l1 = es.eigenvalues()(1);

        Eigen::Vector2d v0 = es.eigenvectors().col(0).normalized();
        Eigen::Vector2d v1 = es.eigenvectors().col(1).normalized();

        lm.mu = mu;
        lm.dir = v1;
        lm.n = v0;
        lm.c = -v0.dot(mu);
        lm.straight_ratio = (l1 > 1e-12) ? (l0 / l1) : 1.0;

        double sse = 0.0;
        for (const auto& p : pts)
        {
            const double d = std::abs(lm.n.dot(p) + lm.c);
            sse += d*d;
        }
        lm.rms = std::sqrt(sse / (double)pts.size());
        lm.pts = pts;

        // projection
        double tmin =  std::numeric_limits<double>::infinity();
        double tmax = -std::numeric_limits<double>::infinity();
        for (const auto& p : pts)
        {
            const double t = lm.dir.dot(p - mu);
            tmin = std::min(tmin, t);
            tmax = std::max(tmax, t);
        }
        lm.p0 = mu + tmin * lm.dir;
        lm.p1 = mu + tmax * lm.dir;
        lm.length = (lm.p1 - lm.p0).norm();
        return lm;
    }

    // ------------------------------ 4) Merge Neighbor Pieces ------------------------------
    double lineAngleRad(const LineModel& lm)
    {
        return std::atan2(lm.dir.y(), lm.dir.x());
    }

    double angleDiffRad(double a, double b)
    {
        double d = std::fmod(a - b, 2.0*M_PI);
        if (d >  M_PI) d -= 2.0*M_PI;
        if (d < -M_PI) d += 2.0*M_PI;
        return std::abs(d);
    }

    std::vector<std::vector<Eigen::Vector2d>> mergePieces(const std::vector<std::vector<Eigen::Vector2d>>& pieces, const Params& prm)
    {
        if (pieces.empty()) return {};
        std::vector<std::vector<Eigen::Vector2d>> out;
        out.reserve(pieces.size());

        const double theta_th = deg2rad(prm.merge_theta_th_deg);

        std::vector<Eigen::Vector2d> cur = pieces[0];
        LineModel curLine = fitLinePCA(cur);

        auto endGap = [](const std::vector<Eigen::Vector2d>& a, const std::vector<Eigen::Vector2d>& b)
        {
            return (a.back() - b.front()).norm();
        };

        for (size_t i=1; i<pieces.size(); ++i)
        {
            const auto& nxt = pieces[i];
            if (nxt.empty()) continue;

            LineModel nxtLine = fitLinePCA(nxt);
            const double ang = angleDiffRad(lineAngleRad(curLine), lineAngleRad(nxtLine));
            const double gap = endGap(cur, nxt);

            if(ang < theta_th && gap < prm.merge_gap_th)
            {
                cur.insert(cur.end(), nxt.begin(), nxt.end());
                curLine = fitLinePCA(cur);
            }
            else
            {
                out.push_back(cur);
                cur = nxt;
                curLine = nxtLine;
            }
        }
        out.push_back(cur);
        return out;
    }

    // ------------------------------ 5) Whole Pipeline ------------------------------
    std::vector<LineModel> extractLines2D(const std::vector<Eigen::Vector2d>& ordered_scan_pts, const Params& prm)
    {
        std::vector<LineModel> lines;

        auto segs = range_Segmentation(ordered_scan_pts, prm);

        for (const auto& seg : segs)
        {
            auto pieces = splitAndMergeSplit(seg, prm);
            if (pieces.empty()) continue;

            auto merged = mergePieces(pieces, prm);

            for (const auto& piece : merged)
            {
                if ((int)piece.size() < prm.piece_min_pts) continue;

                LineModel lm = fitLinePCA(piece);

                if (lm.length < prm.min_length) continue;
                if (lm.rms > prm.max_rms) continue;
                if (lm.straight_ratio > prm.straight_ratio_max) continue;

                lines.push_back(lm);
            }
        }
        return lines;
    }
} // namespace line2d
