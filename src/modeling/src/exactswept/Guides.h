#pragma once

// The guides of a loft: curves that its sides are to follow from the first section to the last.

#include <memory>
#include <string>
#include <vector>

#include "Path.h"
#include "Sections.h"
#include "horizon/drafting/DraftEntity.h"
#include "horizon/drafting/SketchPlane.h"
#include "horizon/math/Vec3.h"

namespace hz::model::exact {

/// A chain of curves on a plane as a guide is followed along it. A place on it is which curve it is
/// on and how far along that: from 0 to how many there are.
class Guide {
public:
    Guide(Path path, const draft::SketchPlane& plane, std::string name);

    /// What it is called where something is said of it: "guide 1".
    const std::string& name() const { return m_name; }
    double places() const { return static_cast<double>(m_path.curves.size()); }

    math::Vec3 at(double place) const;
    /// Which way it goes there, of length 1; at the end of one curve, the way that the next goes.
    math::Vec3 way(double place) const;
    /// The same just before @p place.
    math::Vec3 wayTo(double place) const;
    /// How it goes on there as the place does: which way, and how far.
    math::Vec3 rate(double place) const;
    /// How long it is from its start to @p place.
    double lengthTo(double place) const;

    /// The places between @p from and @p to where one curve meets the next.
    std::vector<double> jointsBetween(double from, double to) const;
    /// The places between them where it is one curve still, but one that is as smooth as a cubic
    /// spline is at its knots and no more.
    std::vector<double> knotsBetween(double from, double to) const;

    /// Where it meets the plane through @p on square to @p normal, or comes within @p near of it
    /// and turns back.
    std::vector<double> placesOn(const math::Vec3& on, const math::Vec3& normal, double near) const;

    /// The places where it comes to @p point, to within @p near: of each stretch that does, the one
    /// nearest to it.
    std::vector<double> placesAt(const math::Vec3& point, double near) const;

    /// The same run the other way.
    Guide back() const;

private:
    Path m_path;
    draft::SketchPlane m_plane;
    std::string m_name;
    /// Of each curve, the parts that it is cut into to measure it, and how long it is up to each.
    struct Lengths {
        std::vector<double> at, upTo;
    };
    std::vector<Lengths> m_lengths;
    std::vector<double> m_starts;  ///< how long it is up to each curve, and all in all

    std::size_t curveAt(double place) const;
    /// Places along it, from its start to its end, between which it turns little.
    std::vector<double> sampled() const;
};

/// A guide as it runs from the first of some sections to the last.
struct Followed {
    Guide guide;
    /// Where it touches each of them: on itself, going up, and round the section.
    std::vector<double> at, places;
};

/// What @p given, a guide's curves on @p plane, draw: a guide for each chain of them, which are
/// called @p name, and where there are more than one "<name> (curve <k>)".
std::vector<Guide> guidesOf(const std::vector<std::shared_ptr<draft::DraftEntity>>& given,
                            const draft::SketchPlane& plane, const std::string& name);

/// @p guide as it goes through @p sections, whose outlines it is to touch to within @p near, each
/// once on the way from the first to the last. Where one of them is a point, that is twice for a
/// guide that comes to it from one side and goes on to another. Refuses one that does not go
/// through them, with where it misses.
std::vector<Followed> followedThrough(const Guide& guide, const std::vector<LoftOutline>& sections,
                                      double near);

/// Refuses guides of which two touch a section at one place, to within @p near, but where that is a
/// point; or that go round one section in another order than round the next.
void keepGuidesApart(const std::vector<Followed>& guides, const std::vector<LoftOutline>& sections,
                     double near);

/// How far it turns there from one curve of it to the next, in radians, up to half round.
double turnAt(const Guide& guide, double joint);

}  // namespace hz::model::exact
