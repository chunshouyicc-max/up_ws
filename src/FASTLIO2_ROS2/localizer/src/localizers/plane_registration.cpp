#include <unordered_set>
#include "icp_localizer.h"

// Estimate each map normal once, only when that neighborhood is observed.
// A zero normal marks an edge, a line or a patch with insufficient samples.
const ICPLocalizer::Plane &ICPLocalizer::plane(int index)
{
    auto &patch = m_planes.at(index);
    if (patch.checked) return patch;
    patch.checked = true;
    constexpr int k = 8;
    pcl::Indices neighbors(k);
    std::vector<float> squared(k);
    if (m_tree.nearestKSearch((*m_refine_tgt)[index], k, neighbors, squared) != k ||
        *std::max_element(squared.begin(), squared.end()) > .25f)
        return patch;

    M3D scatter = M3D::Zero();
    int count = 0;
    for (const auto j : neighbors)
    {
        const V3D p = (*m_refine_tgt)[j].getVector3fMap().cast<double>();
        const V3D delta = p - patch.center;
        patch.center += delta / double(++count);
        scatter += delta * (p - patch.center).transpose();
    }
    Eigen::SelfAdjointEigenSolver<M3D> eig(scatter / double(k));
    if (eig.info() == Eigen::Success && eig.eigenvalues()[1] > .0004 &&
        eig.eigenvalues()[0] < .10 * eig.eigenvalues()[1])
        patch.normal = eig.eigenvectors().col(0);
    return patch;
}

bool ICPLocalizer::alignPlanes(M4F &guess)
{
    using M6 = Eigen::Matrix<double,6,6>;
    using V6 = Eigen::Matrix<double,6,1>;
    auto reject = [&](const char *reason) { m_rejection = reason; return false; };
    const size_t size = m_refine_inp->size();
    if (size < 30 || m_planes.empty() || !guess.allFinite())
        return reject("empty input or invalid prior");

    M3D r = guess.block<3,3>(0,0).cast<double>();
    V3D t = guess.block<3,1>(0,3).cast<double>();
    pcl::Indices indices(1);
    std::vector<float> squared(1);
    const int steps = m_config.refine_max_iteration;
    if (steps < 5) return reject("need a fine registration pass");
    for (int iter = 0; iter <= steps; ++iter)
    {
        const bool coarse = iter < 4;
        const double scale = coarse ? .06 : .03;
        M6 h = M6::Zero();
        V6 b = V6::Zero();
        size_t support = 0, planes = 0, side_support = 0;
        M3D agreement = M3D::Zero();
        double sum2 = 0.;
        for (const auto &sample : *m_refine_inp)
        {
            const V3D rotated = r * sample.getVector3fMap().cast<double>();
            const V3D world = rotated + t;
            if (!world.allFinite()) return reject("non-finite scan");
            PointType p;
            p.getVector3fMap() = world.cast<float>();
            if (m_tree.nearestKSearch(p, 1, indices, squared) != 1 || squared[0] > .25f)
                continue;
            if (squared[0] <= .04f) ++support;
            const auto &patch = plane(indices[0]);
            const auto &n = patch.normal;
            if (n.isZero()) continue;
            const double error = n.dot(world - patch.center);
            if (!coarse)
            {
                // Count *before* residual trimming. For any displacement u,
                // u' agreement u is the difference in projected normal support
                // between precise matches and contradictory map surfaces.
                const bool tight = std::abs(error) <= .03;
                agreement.noalias() += (tight ? 1. : -1.) * n * n.transpose();
                if (tight && n.z()*n.z() < .5) ++side_support;
            }
            if (std::abs(error) > (coarse ? .25 : .10)) continue;
            // Left rotation about the current body origin. Translation is in map.
            V6 j;
            j << rotated.cross(n), n;
            const double weight = 1. / (1. + error * error / (scale * scale));
            h.noalias() += weight * j * j.transpose();
            b.noalias() += weight * error * j;
            ++planes;
            sum2 += error * error;
        }
        if (planes < 30) return reject("insufficient planar correspondences");
        const double a = h.topLeftCorner<3,3>().trace(), c = h.bottomRightCorner<3,3>().trace();
        if (!(a > 0. && c > 0.) || !h.allFinite()) return reject("invalid geometric information");
        V6 d;
        d.head<3>().setConstant(1. / std::sqrt(a));
        d.tail<3>().setConstant(1. / std::sqrt(c));
        const M6 normalized = d.asDiagonal() * h * d.asDiagonal();
        Eigen::SelfAdjointEigenSolver<M6> eig(normalized, Eigen::EigenvaluesOnly);
        if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff() < .001)
            return reject("unobservable pose direction");

        const V6 delta = -h.ldlt().solve(b);
        const double angle = delta.head<3>().norm();
        if (!delta.allFinite() || angle > .18 || delta.tail<3>().norm() > .25)
            return reject("unstable local step");
        if (!coarse && (delta.norm() < .0001 || iter == steps))
        {
            // Validate against *all* scan points, not just the trimmed set.
            if (2*support < size || 4*planes < size)
                return reject("insufficient spatial overlap");
            // Gravity-aligned map. A high floor overlap cannot validate yaw.
            if (side_support < 30 || agreement.llt().info() != Eigen::Success)
                return reject("directional support inconsistent");
            if (sum2 / double(planes) > .0025 || delta.tail<3>().norm() > .01 || angle > .005)
                return reject("residual or final step too large");
            guess.block<3,3>(0,0) = r.cast<float>();
            guess.block<3,1>(0,3) = t.cast<float>();
            return true;
        }
        if (angle > 1.e-10)
            r = Eigen::AngleAxisd(angle, delta.head<3>() / angle).toRotationMatrix() * r;
        t += delta.tail<3>();
    }
    return reject("iteration limit");
}

// Recovery is restricted to explicit, stationary map acquisition. An accepted
// direct match and all ordinary tracking updates take the original fast path.
bool ICPLocalizer::acquire(M4F &guess)
{
    if (!m_config.require_support || !guess.allFinite()) return false;
    const M4F prior = guess;
    if (alignPlanes(guess)) return true; // caller still gates against prior
    if (m_refine_inp->size() < 30 || m_planes.empty()) return false;

    // Search in the gravity-aligned map, rotating about the sensor, not the
    // map origin. Do not chain corrections or average distinct local minima.
    const auto close = [](const M4F &a, const M4F &b, float limit, float radians) {
        const M3F relative = a.topLeftCorner<3,3>().transpose() * b.topLeftCorner<3,3>();
        return (a.block<3,1>(0,3) - b.block<3,1>(0,3)).norm() < limit &&
               Eigen::AngleAxisf(relative).angle() < radians;
    };
    M4F first = prior;
    int votes = 0;
    for (float degrees : {-6.f, 6.f, -9.f, 9.f})
    {
        M4F candidate = prior;
        candidate.topLeftCorner<3,3>() =
            Eigen::AngleAxisf(degrees * .01745329252f, V3F::UnitZ()) * prior.topLeftCorner<3,3>();
        if (!alignPlanes(candidate) || !candidate.allFinite() ||
            !close(prior, candidate, .20f, .174533f)) continue;
        if (votes && !close(first, candidate, .015f, .00872665f))
        {
            m_rejection = "conflicting local pose hypotheses";
            return false;
        }
        first = candidate;
        ++votes;
    }
    if (votes < 2)
    {
        m_rejection = "insufficient consistent local pose hypotheses";
        return false;
    }
    guess = first;
    return true;
}

// Rank coarse poses with an occupancy grid before solving. Rotate around the
// measured base origin so a lever arm does not consume the placement budget.
bool ICPLocalizer::acquireWide(M4F &guess, const M4F &body_from_base, const CloudType &scan)
{
    if (!m_config.require_support || m_planes.empty() || scan.size() < 30 || !guess.allFinite())
        return false;
    const M4F prior = guess * body_from_base;
    const M4F base_body = body_from_base.inverse();
    constexpr float rad = .01745329252f;
    auto key = [](const V3F &v) {
        const auto i = (v/.20f).array().floor().cast<int>().eval();
        return 100000000LL*i[0] + 10000LL*i[1] + i[2];
    };
    std::unordered_set<long long> occupied;
    for (const auto &p : *m_refine_tgt)
    {
        const V3F v = p.getVector3fMap();
        if (v.allFinite() && v.cwiseAbs().maxCoeff() < 900.f) occupied.insert(key(v));
    }
    std::vector<std::pair<int,M4F>> ranks;
    const size_t stride = std::max<size_t>(1, scan.size()/220);
    for (int yaw=-24; yaw<=24; yaw+=4)
    {
        M4F base = prior;
        base.topLeftCorner<3,3>() = Eigen::AngleAxisf(yaw*rad,V3F::UnitZ()) * prior.topLeftCorner<3,3>();
        const M4F body = base * base_body;
        std::vector<V3F> points;
        for (size_t i=0; i<scan.size(); i+=stride)
        {
            const V3F v = body.topLeftCorner<3,3>() * scan[i].getVector3fMap() + body.block<3,1>(0,3);
            if (!v.allFinite() || v.cwiseAbs().maxCoeff() > 900.f) return false;
            points.push_back(v);
        }
        for (int x=-3; x<=3; ++x)
            for (int y=-3; y<=3; ++y)
            {
                if (x*x+y*y > 11) continue;
                const V3F shift(.10f*x,.10f*y,0);
                int hits=0;
                for (const auto &p : points) hits+=occupied.count(key(p+shift));
                M4F candidate = base;
                candidate.block<3,1>(0,3) += shift;
                ranks.emplace_back(hits,candidate);
            }
    }
    std::stable_sort(ranks.begin(),ranks.end(),[](const auto &a,const auto &b){return a.first>b.first;});
    auto close = [](const M4F &a,const M4F &b,float metres,float radians) {
        const M3F d = a.topLeftCorner<3,3>().transpose()*b.topLeftCorner<3,3>();
        return (a.block<3,1>(0,3)-b.block<3,1>(0,3)).norm()<metres &&
               Eigen::AngleAxisf(d).angle()<radians;
    };
    std::vector<M4F> seeds, solutions;
    for (const auto &entry : ranks)
    {
        if (std::any_of(seeds.begin(),seeds.end(),[&](const M4F &s){
            return close(entry.second,s,.125f,3*rad);
        })) continue;
        seeds.push_back(entry.second);
        if (seeds.size()==3) break;
    }
    for (const auto &seed : seeds)
    {
        M4F body = seed * base_body;
        if (!alignPlanes(body) || !body.allFinite() || !close(prior,body*body_from_base,.33f,22*rad))
            continue;
        for (const auto &other : solutions)
            if (!close(body,other,.015f,.5f*rad))
            {
                m_rejection="ambiguous wide acquisition";
                return false;
            }
        solutions.push_back(body);
    }
    if (solutions.size()<2)
    {
        m_rejection="insufficient consistent wide solutions";
        return false;
    }
    guess=solutions.front();
    return true;
}
