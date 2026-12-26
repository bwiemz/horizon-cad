#include "Through.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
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

/// Puts the knot @p u once more into @p knots, and into @p points, whose rows are the control
/// points of what is over them, so that this stays as it is.
void putKnot(double u, std::vector<double>& knots, Eigen::MatrixXd& points) {
    const auto after = std::upper_bound(knots.begin(), knots.end(), u);
    const auto k = static_cast<Eigen::Index>(after - knots.begin()) - 1;
    const auto already =
        static_cast<Eigen::Index>(after - std::lower_bound(knots.begin(), after, u));
    Eigen::MatrixXd more(points.rows() + 1, points.cols());
    for (Eigen::Index i = 0; i < more.rows(); ++i) {
        if (i <= k - kDegree) {
            more.row(i) = points.row(i);
        } else if (i > k - already) {
            more.row(i) = points.row(i - 1);
        } else {
            const double low = knots[static_cast<std::size_t>(i)];
            const double part = (u - low) / (knots[static_cast<std::size_t>(i + kDegree)] - low);
            more.row(i) = points.row(i) * part + points.row(i - 1) * (1.0 - part);
        }
    }
    points = std::move(more);
    knots.insert(after, u);
}

/// A B-spline basis over spans, and the places it is fitted at.
class Basis {
public:
    explicit Basis(const Course& course, const std::set<double>& cuts) {
        std::vector<double> between;  // the knots between the ends
        for (const double cut : cuts) {
            const auto bend = std::find_if(course.bends.begin(), course.bends.end(),
                                           [cut](const Bend& each) { return each.at == cut; });
            const int smooth = bend == course.bends.end() ? kSmoothest : bend->smooth;
            between.insert(between.end(), timesFor(std::max(smooth, 1)), cut);
        }
        m_knots.assign(kDegree + 1, course.from);
        m_knots.insert(m_knots.end(), between.begin(), between.end());
        m_knots.insert(m_knots.end(), kDegree + 1, course.to);
        if (course.closes) {
            layRound(course, between, timesFor(*course.closes));
        } else {
            m_sites.reserve(m_knots.size() - kDegree - 1);
            for (std::size_t i = 0; i + kDegree + 1 < m_knots.size(); ++i) {
                m_sites.push_back(middleOf(m_knots, i));
            }
            m_sites.front() = course.from;
            m_sites.back() = course.to;
        }
        const auto points = static_cast<Eigen::Index>(m_knots.size() - kDegree - 1);
        const auto places = static_cast<Eigen::Index>(m_sites.size());
        Eigen::MatrixXd all = Eigen::MatrixXd::Zero(places, points);
        for (Eigen::Index i = 0; i < places; ++i) {
            const auto [first, value] = at(m_sites[static_cast<std::size_t>(i)]);
            for (std::size_t k = 0; k <= kDegree; ++k) {
                all(i, static_cast<Eigen::Index>(first + k)) = value[k];
            }
        }
        if (m_round.size() > 0) all = all * m_round;
        m_solver.compute(all);
    }

    const std::vector<double>& knots() const { return m_knots; }
    /// As many as there are points to be found, which where it goes round are fewer than it has.
    const std::vector<double>& sites() const { return m_sites; }

    /// The control points of the B-spline that has the rows of @p values at sites().
    Eigen::MatrixXd through(const Eigen::MatrixXd& values) const {
        if (m_round.size() == 0) return m_solver.solve(values);
        Eigen::MatrixXd points = m_round * m_solver.solve(values);
        points.row(points.rows() - 1) = points.row(0);
        return points;
    }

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
    /// Where it goes round: its control points, of the fewer that go round with it.
    Eigen::MatrixXd m_round;
    Eigen::PartialPivLU<Eigen::MatrixXd> m_solver;

    /// How many times a knot is there at which there are @p smooth derivatives.
    static std::size_t timesFor(int smooth) {
        return static_cast<std::size_t>(std::clamp(kDegree - smooth, 1, kDegree));
    }

    /// The middle of the knots that the function @p i of @p knots has within it.
    static double middleOf(const std::vector<double>& knots, std::size_t i) {
        double sum = 0.0;
        for (std::size_t k = 1; k <= kDegree; ++k) sum += knots[i + k];
        return sum / kDegree;
    }

    /// The places, and m_round, where the knots go round, those @p between and the ends' own, which
    /// is there @p times.
    void layRound(const Course& course, const std::vector<double>& between, std::size_t times) {
        std::vector<double> once(times, course.from);
        once.insert(once.end(), between.begin(), between.end());
        const auto count = static_cast<std::ptrdiff_t>(once.size());
        const double all = course.to - course.from;
        const auto knotAt = [&](std::ptrdiff_t i) {
            const std::ptrdiff_t turn = i >= 0 ? i / count : -((count - 1 - i) / count);
            return once[static_cast<std::size_t>(i - turn * count)] +
                   static_cast<double>(turn) * all;
        };
        // The functions that are not 0 somewhere between the ends, and their knots.
        const auto first = static_cast<std::ptrdiff_t>(times) - kDegree - 1;
        std::vector<double> knots;
        for (std::ptrdiff_t i = first; i <= count + kDegree; ++i) knots.push_back(knotAt(i));
        Eigen::MatrixXd points = Eigen::MatrixXd::Zero(count - first, count);
        for (std::ptrdiff_t i = first; i < count; ++i) {
            points(i - first, (i % count + count) % count) = 1.0;
        }
        for (std::ptrdiff_t i = 0; i < count; ++i) {
            const double middle =
                middleOf(knots, static_cast<std::size_t>(std::max(i, first) - first));
            const double round = std::floor((middle - course.from) / all) * all;
            m_sites.push_back(std::clamp(middle - round, course.from, course.to));
        }
        for (std::size_t i = times; i < kDegree; ++i) putKnot(course.from, knots, points);
        // The last of the period's knots may be rounded: its own are to be the end's.
        for (double& knot : knots) {
            if (std::abs(knot - course.to) <= 1e-14 * std::max(std::abs(course.to), all)) {
                knot = course.to;
            }
        }
        for (std::size_t i = times; i < kDegree; ++i) putKnot(course.to, knots, points);
        const auto start = std::lower_bound(knots.begin(), knots.end(), course.from);
        const Eigen::Index skipped = static_cast<Eigen::Index>(start - knots.begin()) - 1;
        m_round =
            points.middleRows(skipped, static_cast<Eigen::Index>(m_knots.size()) - kDegree - 1);
    }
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
    const Eigen::MatrixXd net = basis.through(values);
    std::vector<Vec3> points;
    points.reserve(static_cast<std::size_t>(net.rows()));
    for (Eigen::Index i = 0; i < net.rows(); ++i) {
        points.emplace_back(net(i, 0), net(i, 1), net(i, 2));
    }
    if (points.size() == sites.size()) {  // it has ends
        const Eigen::Index n = values.rows() - 1;
        points.front() = Vec3(values(0, 0), values(0, 1), values(0, 2));
        points.back() = Vec3(values(n, 0), values(n, 1), values(n, 2));
    }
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

namespace {

/// How many derivatives what is moved off @p surface along its normals has at its seam along u, or
/// v; nothing where it does not close that way, or has a crease there.
std::optional<int> smoothAtSeam(const geo::NurbsSurface& surface, bool alongU) {
    if (!(alongU ? surface.closedU() : surface.closedV())) return std::nullopt;
    const geo::Interval on = alongU ? surface.uRange() : surface.vRange();
    const geo::Interval across = alongU ? surface.vRange() : surface.uRange();
    const auto at = [&](double t, double other) {
        return alongU ? surface.derivatives(t, other) : surface.derivatives(other, t);
    };
    int smooth = kSmoothest;
    for (int i = 0; i <= 2 * kLines; ++i) {
        const double other = across.min + (across.max - across.min) * i / (2 * kLines);
        const geo::SurfaceDerivatives start = at(on.min, other);
        const geo::SurfaceDerivatives end = at(on.max, other);
        const Vec3 one = start.du.cross(start.dv);
        const Vec3 two = end.du.cross(end.dv);
        const double size = one.length() * two.length();
        if (!(size > 0.0)) continue;  // a pole
        constexpr double kSame = 1e-9;
        if (!(one.cross(two).length() <= kSame * size) || !(one.dot(two) > 0.0)) {
            return std::nullopt;
        }
        const auto isSame = [](const Vec3& a, const Vec3& b, double least) {
            return a.distanceTo(b) <= kSame * std::max({a.length(), b.length(), least});
        };
        const Vec3& by = alongU ? start.du : start.dv;
        // Its normal has one derivative less than it has, and more than two are not looked for.
        const bool isBent = !isSame(by, alongU ? end.du : end.dv, 0.0) ||
                            !isSame(alongU ? start.duu : start.dvv, alongU ? end.duu : end.dvv,
                                    by.length() / (on.max - on.min)) ||
                            !isSame(start.duv, end.duv, 0.0);
        smooth = std::min(smooth, isBent ? 0 : 1);
    }
    return smooth;
}

}  // namespace

Course courseOff(const geo::NurbsSurface& surface, bool alongU, const geo::Interval& part) {
    Course all = courseOfKnots(alongU ? surface.knotsU() : surface.knotsV(),
                               alongU ? surface.degreeU() : surface.degreeV(), 1);
    all.closes = smoothAtSeam(surface, alongU);
    if (alongU ? surface.closedU() : surface.closedV()) return all;
    const int smooth = 1;  // on what goes on past the end the third derivative is another
    if (part.min < all.from) all.bends.insert(all.bends.begin(), {all.from, smooth});
    if (part.max > all.to) all.bends.push_back({all.to, smooth});
    all.from = part.min;
    all.to = part.max;
    all.bends.erase(
        std::remove_if(all.bends.begin(), all.bends.end(),
                       [&](const Bend& each) { return !(each.at > all.from && each.at < all.to); }),
        all.bends.end());
    return all;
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
        const auto rows = static_cast<std::size_t>(net[0].rows());
        const auto columns = static_cast<std::size_t>(net[0].cols());
        std::vector<std::vector<Vec3>> points(rows, std::vector<Vec3>(columns));
        for (std::size_t i = 0; i < rows; ++i) {
            for (std::size_t j = 0; j < columns; ++j) {
                const auto row = static_cast<Eigen::Index>(i);
                const auto column = static_cast<Eigen::Index>(j);
                points[i][j] = Vec3(net[0](row, column), net[1](row, column), net[2](row, column));
            }
        }
        std::vector<std::vector<double>> weights(rows, std::vector<double>(columns, 1.0));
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
