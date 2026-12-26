#include "Through.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <set>
#include <utility>

#include "../exactboolean/Work.h"
#include "horizon/math/Vec2.h"

namespace hz::model::exact {

using math::Vec3;

namespace {

/// The degree of a fit. Its error falls with the sixth power of a span's length.
constexpr int kDegree = 5;
/// The most spans along either parameter.
constexpr std::size_t kMostSpans = 256;
/// Where in a span a fit is looked at, as parts of it.
constexpr std::array<double, 3> kLooks = {0.23, 0.5, 0.77};
/// How many lines along each parameter are looked at first, to tell where spans are to be.
constexpr int kLines = 5;

using Values = std::array<double, kDegree + 1>;

/// A B-spline basis over spans, and the places it is fitted at.
class Basis {
public:
    explicit Basis(const Course& course, const std::set<double>& cuts) {
        m_knots.assign(kDegree + 1, course.from);
        for (const double cut : cuts) {
            const auto bend = std::find_if(course.bends.begin(), course.bends.end(),
                                           [cut](const Bend& each) { return each.at == cut; });
            const int smooth = bend == course.bends.end() ? kDegree - 1 : bend->smooth;
            m_knots.insert(m_knots.end(),
                           static_cast<std::size_t>(std::clamp(kDegree - smooth, 1, kDegree - 1)),
                           cut);
        }
        m_knots.insert(m_knots.end(), kDegree + 1, course.to);
        const std::size_t count = m_knots.size() - kDegree - 1;
        m_sites.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            double sum = 0.0;
            for (std::size_t k = 1; k <= kDegree; ++k) sum += m_knots[i + k];
            m_sites.push_back(sum / kDegree);
        }
        m_sites.front() = course.from;
        m_sites.back() = course.to;
        const auto n = static_cast<Eigen::Index>(count);
        Eigen::MatrixXd all = Eigen::MatrixXd::Zero(n, n);
        for (std::size_t i = 0; i < count; ++i) {
            const auto [first, value] = at(m_sites[i]);
            for (std::size_t k = 0; k <= kDegree; ++k) {
                all(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(first + k)) = value[k];
            }
        }
        m_solver.compute(all);
    }

    const std::vector<double>& knots() const { return m_knots; }
    const std::vector<double>& sites() const { return m_sites; }

    /// The control points of the B-spline that has the rows of @p values at sites().
    Eigen::MatrixXd through(const Eigen::MatrixXd& values) const { return m_solver.solve(values); }

    /// The basis functions that are not 0 at @p t: the first one's number, and their values.
    std::pair<std::size_t, Values> at(double t) const {
        std::size_t span = kDegree;
        const std::size_t last = m_knots.size() - kDegree - 2;
        while (span < last && t >= m_knots[span + 1]) ++span;
        Values value{};
        value[0] = 1.0;
        for (std::size_t p = 1; p <= kDegree; ++p) {
            double saved = 0.0;
            for (std::size_t k = 0; k < p; ++k) {
                const double right = m_knots[span + k + 1];
                const double left = m_knots[span + k + 1 - p];
                const double part = value[k] / (right - left);
                value[k] = saved + (right - t) * part;
                saved = (t - left) * part;
            }
            value[p] = saved;
        }
        return {span - kDegree, value};
    }

private:
    std::vector<double> m_knots;
    std::vector<double> m_sites;
    Eigen::PartialPivLU<Eigen::MatrixXd> m_solver;
};

std::set<double> cutsOf(const Course& course) {
    std::set<double> cuts;
    for (const Bend& bend : course.bends) {
        if (bend.at > course.from && bend.at < course.to) cuts.insert(bend.at);
    }
    return cuts;
}

/// The ends of the spans between @p cuts.
std::vector<double> endsOf(const Course& course, const std::set<double>& cuts) {
    std::vector<double> ends = {course.from};
    ends.insert(ends.end(), cuts.begin(), cuts.end());
    ends.push_back(course.to);
    return ends;
}

/// The control points through @p at at the places of @p basis.
std::vector<Vec3> pointsOf(const Basis& basis, const std::function<Vec3(double)>& at) {
    const std::vector<double>& sites = basis.sites();
    Eigen::MatrixXd values(static_cast<Eigen::Index>(sites.size()), 3);
    for (std::size_t i = 0; i < sites.size(); ++i) {
        const Vec3 p = at(sites[i]);
        values.row(static_cast<Eigen::Index>(i)) << p.x, p.y, p.z;
    }
    const Vec3 first(values(0, 0), values(0, 1), values(0, 2));
    const auto n = values.rows();
    const Vec3 last(values(n - 1, 0), values(n - 1, 1), values(n - 1, 2));
    const Eigen::MatrixXd net = basis.through(values);
    std::vector<Vec3> points;
    points.reserve(sites.size());
    for (Eigen::Index i = 0; i < n; ++i) points.emplace_back(net(i, 0), net(i, 1), net(i, 2));
    points.front() = first;
    points.back() = last;
    return points;
}

Vec3 valueOf(const Basis& basis, const std::vector<Vec3>& points, double t) {
    const auto [first, value] = basis.at(t);
    Vec3 sum;
    for (std::size_t k = 0; k <= kDegree; ++k) sum = sum + points[first + k] * value[k];
    return sum;
}

/// Halves the spans of @p cuts in which the fit of @p at stands off it by more than @p close, until
/// none does. False where so many are not enough.
bool cutFor(const std::function<Vec3(double)>& at, const Course& course, double close,
            std::set<double>& cuts) {
    while (true) {
        stopIfCancelled();
        const Basis basis(course, cuts);
        const std::vector<Vec3> points = pointsOf(basis, at);
        const std::vector<double> ends = endsOf(course, cuts);
        std::vector<double> more;
        for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
            const double length = ends[i + 1] - ends[i];
            const bool isOff = std::any_of(kLooks.begin(), kLooks.end(), [&](double part) {
                const double t = ends[i] + part * length;
                return !(valueOf(basis, points, t).distanceTo(at(t)) <= close);
            });
            if (isOff) more.push_back(ends[i] + 0.5 * length);
        }
        if (more.empty()) return true;
        if (cuts.size() + more.size() + 1 > kMostSpans) return false;
        cuts.insert(more.begin(), more.end());
    }
}

/// Lines across @p course at which what runs the other way is looked at.
std::vector<double> linesOf(const Course& course) {
    std::vector<double> lines;
    lines.reserve(kLines);
    for (int i = 0; i < kLines; ++i) {
        lines.push_back(course.from + (course.to - course.from) * i / (kLines - 1));
    }
    return lines;
}

}  // namespace

Course courseOfKnots(const std::vector<double>& knots, int degree, int less) {
    const auto p = static_cast<std::size_t>(degree);
    Course course;
    course.from = knots[p];
    course.to = knots[knots.size() - p - 1];
    for (std::size_t i = p + 1; i + p + 1 < knots.size();) {
        std::size_t next = i;
        while (next < knots.size() && knots[next] == knots[i]) ++next;
        if (knots[i] > course.from && knots[i] < course.to) {
            const int smooth = degree - static_cast<int>(next - i) - less;
            course.bends.push_back({knots[i], std::max(smooth, 1)});
        }
        i = next;
    }
    return course;
}

std::shared_ptr<const geo::NurbsCurve> curveThrough(const std::function<Vec3(double)>& at,
                                                    const Course& course, double close) {
    std::set<double> cuts = cutsOf(course);
    if (!cutFor(at, course, close, cuts)) return nullptr;
    const Basis basis(course, cuts);
    std::vector<Vec3> points = pointsOf(basis, at);
    std::vector<double> weights(points.size(), 1.0);
    return std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights), basis.knots(),
                                             kDegree);
}

std::shared_ptr<const geo::NurbsSurface> surfaceThrough(
    const std::function<geo::SurfacePoint(double, double)>& at, const Course& alongU,
    const Course& alongV, double close, double angle) {
    std::set<double> cutsU = cutsOf(alongU);
    std::set<double> cutsV = cutsOf(alongV);
    // By a few lines first, each as near as the whole is to be.
    for (const double v : linesOf(alongV)) {
        if (!cutFor([&](double u) { return at(u, v).point; }, alongU, 0.5 * close, cutsU)) {
            return nullptr;
        }
    }
    for (const double u : linesOf(alongU)) {
        if (!cutFor([&](double v) { return at(u, v).point; }, alongV, 0.5 * close, cutsV)) {
            return nullptr;
        }
    }
    while (true) {
        stopIfCancelled();
        const Basis basisU(alongU, cutsU);
        const Basis basisV(alongV, cutsV);
        const std::vector<double>& u = basisU.sites();
        const std::vector<double>& v = basisV.sites();
        std::array<Eigen::MatrixXd, 3> net;
        for (auto& each : net) {
            each.resize(static_cast<Eigen::Index>(u.size()), static_cast<Eigen::Index>(v.size()));
        }
        for (std::size_t i = 0; i < u.size(); ++i) {
            for (std::size_t j = 0; j < v.size(); ++j) {
                const Vec3 p = at(u[i], v[j]).point;
                const auto row = static_cast<Eigen::Index>(i);
                const auto column = static_cast<Eigen::Index>(j);
                net[0](row, column) = p.x;
                net[1](row, column) = p.y;
                net[2](row, column) = p.z;
            }
        }
        for (auto& each : net) {
            each = basisU.through(each);
            each = basisV.through(each.transpose()).transpose();
        }
        std::vector<std::vector<Vec3>> points(u.size(), std::vector<Vec3>(v.size()));
        for (std::size_t i = 0; i < u.size(); ++i) {
            for (std::size_t j = 0; j < v.size(); ++j) {
                const auto row = static_cast<Eigen::Index>(i);
                const auto column = static_cast<Eigen::Index>(j);
                points[i][j] = Vec3(net[0](row, column), net[1](row, column), net[2](row, column));
            }
        }
        std::vector<std::vector<double>> weights(u.size(), std::vector<double>(v.size(), 1.0));
        auto surface =
            std::make_shared<geo::NurbsSurface>(std::move(points), std::move(weights),
                                                basisU.knots(), basisV.knots(), kDegree, kDegree);
        const std::vector<double> endsU = endsOf(alongU, cutsU);
        const std::vector<double> endsV = endsOf(alongV, cutsV);
        std::set<double> moreU;
        std::set<double> moreV;
        for (std::size_t i = 0; i + 1 < endsU.size(); ++i) {
            for (std::size_t j = 0; j + 1 < endsV.size(); ++j) {
                bool isOff = false;
                for (std::size_t look = 0; look < kLooks.size() && !isOff; ++look) {
                    const double s = endsU[i] + kLooks[look] * (endsU[i + 1] - endsU[i]);
                    const double t =
                        endsV[j] + kLooks[(look + 1) % kLooks.size()] * (endsV[j + 1] - endsV[j]);
                    const geo::SurfacePoint is = surface->evaluateWithDerivatives(s, t);
                    const geo::SurfacePoint was = at(s, t);
                    const Vec3 across = was.du.cross(was.dv);
                    const double length = across.length();
                    const Vec3 found = is.du.cross(is.dv);
                    isOff = !(is.point.distanceTo(was.point) <= close) ||
                            (length > 0.0 &&
                             !(found.cross(across).length() <= angle * length * found.length()));
                }
                if (!isOff) continue;
                moreU.insert(0.5 * (endsU[i] + endsU[i + 1]));
                moreV.insert(0.5 * (endsV[j] + endsV[j + 1]));
            }
        }
        if (moreU.empty()) return surface;
        if (cutsU.size() + moreU.size() + 1 > kMostSpans ||
            cutsV.size() + moreV.size() + 1 > kMostSpans) {
            return nullptr;
        }
        cutsU.insert(moreU.begin(), moreU.end());
        cutsV.insert(moreV.begin(), moreV.end());
    }
}

}  // namespace hz::model::exact
