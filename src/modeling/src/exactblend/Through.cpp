#include "Through.h"

#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numeric>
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
/// Bends nearer to one another than this part of a course, or to an end of it, are at one place: a
/// parameter that was come to in two ways, and rounded. A span between two such has no length.
constexpr double kOnePlace = 1e-8;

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

/// The solution of as many equations as there are unknowns, each of a few of them near one another
/// and, where what is fitted goes round, of some at the other end too: by elimination, each of them
/// from the equation that has the most of it, and only where an equation is not 0.
class Elimination {
public:
    void compute(const Eigen::MatrixXd& equations) {
        m_rows = equations;
        const Eigen::Index count = m_rows.rows();
        m_order.resize(at(count));
        std::iota(m_order.begin(), m_order.end(), Eigen::Index{0});
        m_from.assign(at(count), 0);
        m_to.assign(at(count), 0);
        for (Eigen::Index i = 0; i < count; ++i) {
            Eigen::Index& from = m_from[at(i)];
            Eigen::Index& to = m_to[at(i)];
            to = m_rows.cols();
            while (from < to && m_rows(i, from) == 0.0) ++from;
            while (to > from && m_rows(i, to - 1) == 0.0) --to;
        }
        for (Eigen::Index k = 0; k < count; ++k) {
            Eigen::Index most = k;
            for (Eigen::Index i = k + 1; i < count; ++i) {
                if (m_from[at(i)] > k) continue;
                if (std::abs(m_rows(i, k)) > std::abs(m_rows(most, k))) most = i;
            }
            if (most != k) {
                m_rows.row(most).swap(m_rows.row(k));
                std::swap(m_order[at(most)], m_order[at(k)]);
                std::swap(m_from[at(most)], m_from[at(k)]);
                std::swap(m_to[at(most)], m_to[at(k)]);
            }
            const Eigen::Index beyond = m_to[at(k)] - k - 1;
            for (Eigen::Index i = k + 1; i < count; ++i) {
                if (m_from[at(i)] > k) continue;
                double& part = m_rows(i, k);
                if (part == 0.0) continue;
                part /= m_rows(k, k);
                if (beyond <= 0) continue;
                m_rows.row(i).segment(k + 1, beyond) -= part * m_rows.row(k).segment(k + 1, beyond);
                m_to[at(i)] = std::max(m_to[at(i)], m_to[at(k)]);
            }
        }
    }

    /// The unknowns, for each column of @p values.
    Eigen::MatrixXd solve(const Eigen::MatrixXd& values) const {
        const Eigen::Index count = m_rows.rows();
        Rows found(count, values.cols());
        for (Eigen::Index i = 0; i < count; ++i) {
            found.row(i) = values.row(m_order[at(i)]);
            for (Eigen::Index k = m_from[at(i)]; k < i; ++k) {
                if (m_rows(i, k) != 0.0) found.row(i) -= m_rows(i, k) * found.row(k);
            }
        }
        for (Eigen::Index i = count - 1; i >= 0; --i) {
            for (Eigen::Index k = i + 1; k < m_to[at(i)]; ++k) {
                if (m_rows(i, k) != 0.0) found.row(i) -= m_rows(i, k) * found.row(k);
            }
            found.row(i) /= m_rows(i, i);
        }
        return found;
    }

private:
    using Rows = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;

    Rows m_rows;  ///< what is left of each equation, and before it the parts of others taken out
    std::vector<Eigen::Index> m_order;  ///< which equation each row was
    std::vector<Eigen::Index> m_from;   ///< the first of each row that is not 0, or before that
    std::vector<Eigen::Index> m_to;     ///< past the last

    static std::size_t at(Eigen::Index i) { return static_cast<std::size_t>(i); }
};

/// A B-spline basis over spans, and the places it is fitted at.
class Basis {
public:
    explicit Basis(const Course& course, const std::set<double>& cuts) {
        std::vector<double> between;  // the knots between the ends
        for (const double cut : cuts) {
            const auto bend = std::find_if(course.bends.begin(), course.bends.end(),
                                           [cut](const Bend& each) { return each.at == cut; });
            const int smooth = bend == course.bends.end() ? kSmoothest : bend->smooth;
            between.insert(between.end(), timesFor(smooth), cut);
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
        solve();
    }

    /// That of @p like, whose degree is no more than a fit's.
    explicit Basis(const Spline& like) : m_degree(static_cast<std::size_t>(like.degree)) {
        m_knots = like.knots;
        m_weights = like.weights;
        for (std::size_t i = 0; i + m_degree + 1 < m_knots.size(); ++i) {
            double sum = 0.0;
            for (std::size_t k = 1; k <= m_degree; ++k) sum += m_knots[i + k];
            m_sites.push_back(sum / static_cast<double>(m_degree));
        }
        m_sites.front() = m_knots.front();
        m_sites.back() = m_knots.back();
        solve();
    }

    std::size_t degree() const { return m_degree; }
    /// The weight of each of its control points: 1 where it has none.
    double weight(std::size_t i) const { return m_weights.empty() ? 1.0 : m_weights[i]; }
    /// How much what is at @p t is multiplied by to be a polynomial there.
    double weightAt(double t) const {
        if (m_weights.empty()) return 1.0;
        const auto [first, value] = at(t);
        double sum = 0.0;
        for (std::size_t k = 0; k <= m_degree; ++k) sum += m_weights[first + k] * value[k];
        return sum;
    }

    const std::vector<double>& knots() const { return m_knots; }
    /// As many as there are points to be found, which where it goes round are fewer than it has.
    const std::vector<double>& sites() const { return m_sites; }

    /// The control points of the B-spline that has the rows of @p values at sites().
    Eigen::MatrixXd through(const Eigen::MatrixXd& values) const {
        if (!m_weights.empty()) {
            Eigen::MatrixXd points = values;
            for (Eigen::Index i = 0; i < points.rows(); ++i) {
                points.row(i) *= weightAt(m_sites[static_cast<std::size_t>(i)]);
            }
            points = m_solver.solve(points);
            for (Eigen::Index i = 0; i < points.rows(); ++i) {
                points.row(i) /= m_weights[static_cast<std::size_t>(i)];
            }
            return points;
        }
        if (m_round.size() == 0) return m_solver.solve(values);
        Eigen::MatrixXd points = m_round * m_solver.solve(values);
        points.row(points.rows() - 1) = points.row(0);
        return points;
    }

    /// The basis functions that are not 0 at @p t: the first one's number, and their values.
    std::pair<std::size_t, Values> at(double t) const {
        std::size_t span = m_degree;
        const std::size_t last = m_knots.size() - m_degree - 2;
        while (span < last && t >= m_knots[span + 1]) ++span;
        Values value{};
        value[0] = 1.0;
        for (std::size_t p = 1; p <= m_degree; ++p) {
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
        return {span - m_degree, value};
    }

private:
    std::size_t m_degree = kDegree;
    std::vector<double> m_knots;
    std::vector<double> m_weights;  ///< none where they are all 1
    std::vector<double> m_sites;
    /// Where it goes round: its control points, of the fewer that go round with it.
    Eigen::MatrixXd m_round;
    Elimination m_solver;

    void solve() {
        const auto points = static_cast<Eigen::Index>(m_knots.size() - m_degree - 1);
        const auto places = static_cast<Eigen::Index>(m_sites.size());
        Eigen::MatrixXd all = Eigen::MatrixXd::Zero(places, points);
        for (Eigen::Index i = 0; i < places; ++i) {
            const auto [first, value] = at(m_sites[static_cast<std::size_t>(i)]);
            for (std::size_t k = 0; k <= m_degree; ++k) {
                all(i, static_cast<Eigen::Index>(first + k)) = value[k];
            }
        }
        if (m_round.size() > 0) all = all * m_round;
        m_solver.compute(all);
    }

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

/// How near two parameters between @p from and @p to are at one place.
double onePlace(double from, double to) {
    return kOnePlace * std::abs(to - from);
}

/// @p course with one bend where it has several at one place, and none at its ends.
Course tidied(Course course) {
    const double near = onePlace(course.from, course.to);
    std::vector<Bend> bends;
    for (const Bend& bend : course.bends) {
        if (!(bend.at > course.from + near && bend.at < course.to - near)) continue;
        if (bends.empty() || bend.at - bends.back().at > near) {
            bends.push_back(bend);
        } else {
            bends.back().smooth = std::min(bends.back().smooth, bend.smooth);
        }
    }
    course.bends = std::move(bends);
    return course;
}

std::set<double> cutsOf(const Course& course) {
    std::set<double> cuts;
    for (const Bend& bend : course.bends) cuts.insert(bend.at);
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
    double weight = 0.0;
    for (std::size_t k = 0; k <= basis.degree(); ++k) {
        const double by = value[k] * basis.weight(first + k);
        sum = sum + points[first + k] * by;
        weight += by;
    }
    return sum / weight;
}

/// The ends of the spans of @p basis.
std::vector<double> endsOf(const Basis& basis) {
    std::vector<double> ends = basis.knots();
    ends.erase(std::unique(ends.begin(), ends.end()), ends.end());
    return ends;
}

/// Whether the one of @p basis through @p at stands off it by no more than @p close.
bool isLike(const std::function<Vec3(double)>& at, const Basis& basis, double close) {
    const std::vector<Vec3> points = pointsOf(basis, at);
    const std::vector<double> ends = endsOf(basis);
    for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
        for (const double part : kLooks) {
            const double t = ends[i] + part * (ends[i + 1] - ends[i]);
            if (!(valueOf(basis, points, t).distanceTo(at(t)) <= close)) return false;
        }
    }
    return true;
}

/// Where to cut the spans between @p ends that are @p off: each in its middle, and so those beside
/// it that are much longer, for how far off those are spreads into it.
std::set<double> halvesOf(const std::vector<double>& ends, const std::set<std::size_t>& off) {
    constexpr double kMuchLonger = 1.5;
    std::set<double> all;
    const auto lengthOf = [&](std::size_t i) { return ends[i + 1] - ends[i]; };
    const auto halve = [&](std::size_t i) { all.insert(ends[i] + 0.5 * lengthOf(i)); };
    for (const std::size_t i : off) {
        halve(i);
        const double most = kMuchLonger * lengthOf(i);
        if (i > 0 && lengthOf(i - 1) > most) halve(i - 1);
        if (i + 2 < ends.size() && lengthOf(i + 1) > most) halve(i + 1);
    }
    return all;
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
        std::set<std::size_t> off;
        for (std::size_t i = 0; i + 1 < ends.size(); ++i) {
            const double length = ends[i + 1] - ends[i];
            const bool isOff = std::any_of(kLooks.begin(), kLooks.end(), [&](double part) {
                const double t = ends[i] + part * length;
                return !(valueOf(basis, points, t).distanceTo(at(t)) <= close);
            });
            if (isOff) off.insert(i);
        }
        if (off.empty()) return true;
        const std::set<double> more = halvesOf(ends, off);
        if (cuts.size() + more.size() + 1 > kMostSpans) return false;
        cuts.insert(more.begin(), more.end());
    }
}

/// The surface of @p basisU and @p basisV through @p at.
std::shared_ptr<const geo::NurbsSurface> surfaceOf(
    const std::function<geo::SurfacePoint(double, double)>& at, const Basis& basisU,
    const Basis& basisV) {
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
    std::vector<std::vector<double>> weights(rows, std::vector<double>(columns, 1.0));
    for (std::size_t i = 0; i < rows; ++i) {
        for (std::size_t j = 0; j < columns; ++j) {
            const auto row = static_cast<Eigen::Index>(i);
            const auto column = static_cast<Eigen::Index>(j);
            points[i][j] = Vec3(net[0](row, column), net[1](row, column), net[2](row, column));
            weights[i][j] = basisU.weight(i) * basisV.weight(j);
        }
    }
    return std::make_shared<geo::NurbsSurface>(
        std::move(points), std::move(weights), basisU.knots(), basisV.knots(),
        static_cast<int>(basisU.degree()), static_cast<int>(basisV.degree()));
}

/// How much each way, along u and along v, has to do with how far a surface is off.
class Fault {
public:
    void add(std::size_t way, double much) {
        m_isAny = true;
        m_much[way] = std::max(m_much[way], much);
    }
    /// Whether it is off, and that @p way has as much to do with it as the other, or nearly.
    bool isOf(std::size_t way) const {
        constexpr double kNearly = 0.5;
        return m_isAny && !(m_much[way] < kNearly * m_much[1 - way]);
    }

private:
    bool m_isAny = false;
    std::array<double, 2> m_much = {0.0, 0.0};
};

/// By how much @p off, of a course along @p along, leans it out of what @p across stands on.
double leans(const Vec3& off, const Vec3& along, const Vec3& across) {
    const double size = along.length() * across.length();
    return size > 0.0 ? std::abs(off.dot(across)) / size : 0.0;
}

/// The one of @p sites, which are in order, that is nearest @p to.
double nearestIn(const std::vector<double>& sites, double to) {
    const auto after = std::lower_bound(sites.begin(), sites.end(), to);
    if (after == sites.begin()) return sites.front();
    if (after == sites.end()) return sites.back();
    return to - *(after - 1) < *after - to ? *(after - 1) : *after;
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

/// How many derivatives what is moved off @p surface along its normals has, one or none, where it
/// goes along u, or v, from @p end on to @p start, which are one place of it; nothing where it has
/// a crease there. What is less apart than @p same of it is the same.
std::optional<int> smoothFrom(const geo::NurbsSurface& surface, bool alongU, double end,
                              double start, double same) {
    const geo::Interval on = alongU ? surface.uRange() : surface.vRange();
    const geo::Interval across = alongU ? surface.vRange() : surface.uRange();
    const auto at = [&](double t, double other) {
        return alongU ? surface.derivatives(t, other) : surface.derivatives(other, t);
    };
    int smooth = 1;
    for (int i = 0; i <= 2 * kLines; ++i) {
        const double other = across.min + (across.max - across.min) * i / (2 * kLines);
        const geo::SurfaceDerivatives after = at(start, other);
        const geo::SurfaceDerivatives before = at(end, other);
        const Vec3 one = after.du.cross(after.dv);
        const Vec3 two = before.du.cross(before.dv);
        const double size = one.length() * two.length();
        if (!(size > 0.0)) continue;  // a pole
        if (!(one.cross(two).length() <= same * size) || !(one.dot(two) > 0.0)) {
            return std::nullopt;
        }
        const auto isSame = [same](const Vec3& a, const Vec3& b, double least) {
            return a.distanceTo(b) <= same * std::max({a.length(), b.length(), least});
        };
        const Vec3& by = alongU ? after.du : after.dv;
        // Its normal has one derivative less than it has, and more than two are not looked for.
        const bool isBent =
            !isSame(by, alongU ? before.du : before.dv, 0.0) ||
            !isSame(alongU ? after.duu : after.dvv, alongU ? before.duu : before.dvv,
                    by.length() / (on.max - on.min)) ||
            !isSame(after.duv, before.duv, 0.0);
        if (isBent) smooth = 0;
    }
    return smooth;
}

/// The same at its seam along u, or v; nothing where it does not close that way.
std::optional<int> smoothAtSeam(const geo::NurbsSurface& surface, bool alongU) {
    if (!(alongU ? surface.closedU() : surface.closedV())) return std::nullopt;
    const geo::Interval on = alongU ? surface.uRange() : surface.vRange();
    return smoothFrom(surface, alongU, on.max, on.min, 1e-9);
}

/// What @p surface is along u, or v, taken from @p from to @p to, which may be past its ends, where
/// its weights are the same all across but for a factor. None where that has no such form.
std::optional<Spline> likeOf(const geo::NurbsSurface& surface, bool alongU, double from,
                             double to) {
    const int degree = alongU ? surface.degreeU() : surface.degreeV();
    if (degree < 1 || degree > kDegree) return std::nullopt;
    const std::vector<std::vector<double>>& all = surface.weights();
    Spline own{degree, alongU ? surface.knotsU() : surface.knotsV(), {}};
    if (alongU) {
        for (const auto& row : all) own.weights.push_back(row.front());
    } else {
        own.weights = all.front();
    }
    for (std::size_t i = 0; i < all.size(); ++i) {
        for (std::size_t j = 0; j < all[i].size(); ++j) {
            const double both = all[i].front() * all.front()[j];
            if (!(std::abs(all[i][j] * all.front().front() - both) <= 1e-12 * both)) {
                return std::nullopt;
            }
        }
    }
    const auto p = static_cast<std::size_t>(degree);
    Spline like{degree, std::vector<double>(p + 1, from), {}};
    const double start = own.knots[p];
    const double end = own.knots[own.knots.size() - p - 1];
    const double near = onePlace(from, to);
    for (const double knot : own.knots) {
        if (knot > std::max(from + near, start) && knot < std::min(to - near, end)) {
            like.knots.push_back(knot);
        }
    }
    like.knots.insert(like.knots.end(), p + 1, to);
    // As often as that, it would come apart there.
    for (std::size_t i = p + 1; i + 2 * p + 2 < like.knots.size(); ++i) {
        if (like.knots[i] == like.knots[i + p]) return std::nullopt;
    }
    if (!(from < to)) return std::nullopt;
    const bool isPlain = std::all_of(own.weights.begin(), own.weights.end(),
                                     [&](double weight) { return weight == own.weights.front(); });
    if (isPlain) return like;
    const Basis was(own);
    const Basis is(like);
    Eigen::MatrixXd weights(static_cast<Eigen::Index>(is.sites().size()), 1);
    for (std::size_t i = 0; i < is.sites().size(); ++i) {
        weights(static_cast<Eigen::Index>(i), 0) = was.weightAt(is.sites()[i]);
    }
    weights = is.through(weights);
    for (Eigen::Index i = 0; i < weights.rows(); ++i) {
        if (!(weights(i, 0) > 1e-3 * own.weights.front())) return std::nullopt;
        like.weights.push_back(weights(i, 0));
    }
    return like;
}

}  // namespace

Course courseOff(const geo::NurbsSurface& surface, bool alongU, const geo::Interval& part) {
    Course all = courseOfKnots(alongU ? surface.knotsU() : surface.knotsV(),
                               alongU ? surface.degreeU() : surface.degreeV(), 1);
    all.closes = smoothAtSeam(surface, alongU);
    // Where its knots do not say that it is smooth, it is looked at.
    for (Bend& bend : all.bends) {
        if (bend.smooth > 1) continue;
        const double by = 1e-9 * (all.to - all.from);
        bend.smooth = smoothFrom(surface, alongU, bend.at - by, bend.at + by, 1e-6).value_or(1);
    }
    if (alongU ? surface.closedU() : surface.closedV()) {
        all.like = likeOf(surface, alongU, all.from, all.to);
        return all;
    }
    all.from = part.min;
    all.to = part.max;
    all.bends.erase(
        std::remove_if(all.bends.begin(), all.bends.end(),
                       [&](const Bend& each) { return !(each.at > all.from && each.at < all.to); }),
        all.bends.end());
    all.like = likeOf(surface, alongU, all.from, all.to);
    return all;
}

std::shared_ptr<const geo::NurbsCurve> curveThrough(const std::function<Vec3(double)>& at,
                                                    const Course& along, double close) {
    const Course course = tidied(along);
    std::set<double> cuts = cutsOf(course);
    if (!cutFor(at, course, close, cuts)) return nullptr;
    const Basis basis(course, cuts);
    std::vector<Vec3> points = pointsOf(basis, at);
    std::vector<double> weights(points.size(), 1.0);
    return std::make_shared<geo::NurbsCurve>(std::move(points), std::move(weights), basis.knots(),
                                             kDegree);
}

std::shared_ptr<const geo::NurbsSurface> surfaceThrough(
    const std::function<geo::SurfacePoint(double, double)>& at, const Course& overU,
    const Course& overV, double close, double angle) {
    const Course alongU = tidied(overU);
    const Course alongV = tidied(overV);
    std::set<double> cutsU = cutsOf(alongU);
    std::set<double> cutsV = cutsOf(alongV);
    // By a few lines first, each as near as the whole is to be.
    const std::vector<double> linesU = linesOf(alongV);
    const std::vector<double> linesV = linesOf(alongU);
    const auto onU = [&](double v) { return [&at, v](double u) { return at(u, v).point; }; };
    const auto onV = [&](double u) { return [&at, u](double v) { return at(u, v).point; }; };
    const auto likeOf = [&](const Course& course, const auto& lines, const auto& on) {
        std::optional<Basis> like;
        if (!course.like) return like;
        like.emplace(*course.like);
        if (!std::all_of(lines.begin(), lines.end(),
                         [&](double line) { return isLike(on(line), *like, 0.5 * close); })) {
            like.reset();
        }
        return like;
    };
    std::optional<Basis> likeU = likeOf(alongU, linesU, onU);
    std::optional<Basis> likeV = likeOf(alongV, linesV, onV);
    const auto cutLines = [&](const Course& course, const auto& lines, const auto& on,
                              std::set<double>& cuts) {
        return std::all_of(lines.begin(), lines.end(), [&](double line) {
            return cutFor(on(line), course, 0.5 * close, cuts);
        });
    };
    if (!likeU && !cutLines(alongU, linesU, onU, cutsU)) return nullptr;
    if (!likeV && !cutLines(alongV, linesV, onV, cutsV)) return nullptr;
    while (true) {
        stopIfCancelled();
        const Basis basisU = likeU ? *likeU : Basis(alongU, cutsU);
        const Basis basisV = likeV ? *likeV : Basis(alongV, cutsV);
        std::shared_ptr<const geo::NurbsSurface> surface = surfaceOf(at, basisU, basisV);
        const std::vector<double> endsU = endsOf(basisU);
        const std::vector<double> endsV = endsOf(basisV);
        std::set<std::size_t> offU;
        std::set<std::size_t> offV;
        for (std::size_t i = 0; i + 1 < endsU.size(); ++i) {
            for (std::size_t j = 0; j + 1 < endsV.size(); ++j) {
                Fault away;
                Fault turned;
                for (std::size_t look = 0; look < kLooks.size(); ++look) {
                    const double s = endsU[i] + kLooks[look] * (endsU[i + 1] - endsU[i]);
                    const double t =
                        endsV[j] + kLooks[(look + 1) % kLooks.size()] * (endsV[j + 1] - endsV[j]);
                    const geo::SurfacePoint is = surface->evaluateWithDerivatives(s, t);
                    const geo::SurfacePoint was = at(s, t);
                    const Vec3 across = was.du.cross(was.dv);
                    const double length = across.length();
                    const Vec3 found = is.du.cross(is.dv);
                    const bool isAway = !(is.point.distanceTo(was.point) <= close);
                    const bool isTurned = length > 0.0 && !(found.cross(across).length() <=
                                                            angle * length * found.length());
                    if (!isAway && !isTurned) continue;
                    // It goes through each place on the lines it was made by, and is off along one
                    // of those by what the other way has nothing to do with.
                    const double siteU = nearestIn(basisU.sites(), s);
                    const double siteV = nearestIn(basisV.sites(), t);
                    const geo::SurfacePoint isU = surface->evaluateWithDerivatives(s, siteV);
                    const geo::SurfacePoint wasU = at(s, siteV);
                    const geo::SurfacePoint isV = surface->evaluateWithDerivatives(siteU, t);
                    const geo::SurfacePoint wasV = at(siteU, t);
                    if (isAway) {
                        away.add(0, isU.point.distanceTo(wasU.point));
                        away.add(1, isV.point.distanceTo(wasV.point));
                    }
                    if (!isTurned) continue;
                    const double leansU = leans(is.du - was.du, was.du, across);
                    const double leansV = leans(is.dv - was.dv, was.dv, across);
                    const double ownU = leans(isU.du - wasU.du, was.du, across);
                    const double ownV = leans(isV.dv - wasV.dv, was.dv, across);
                    turned.add(0, std::max(ownU, leansV - ownV));
                    turned.add(1, std::max(ownV, leansU - ownU));
                }
                if (away.isOf(0) || turned.isOf(0)) offU.insert(i);
                if (away.isOf(1) || turned.isOf(1)) offV.insert(j);
            }
        }
        if (offU.empty() && offV.empty()) return surface;
        const auto cutFiner = [&](const std::set<std::size_t>& off, std::optional<Basis>& like,
                                  const Course& course, const auto& lines, const auto& on,
                                  const std::vector<double>& ends, std::set<double>& cuts) {
            if (off.empty()) return true;
            if (like) {  // it is like that along the lines looked at, and not between them
                like.reset();
                return cutLines(course, lines, on, cuts);
            }
            const std::set<double> more = halvesOf(ends, off);
            if (cuts.size() + more.size() + 1 > kMostSpans) return false;
            cuts.insert(more.begin(), more.end());
            return true;
        };
        if (!cutFiner(offU, likeU, alongU, linesU, onU, endsU, cutsU) ||
            !cutFiner(offV, likeV, alongV, linesV, onV, endsV, cutsV)) {
            return nullptr;
        }
    }
}

}  // namespace hz::model::exact
