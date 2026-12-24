#pragma once

// Internal to the geometry library: surfaces that touch along a curve (exact kernel, stage 4).
//
// Where only one of the eigenvalues of the separation's Hessian is held over a pair of pieces
// (Singular.h), the separation has one extremum across that eigenvector everywhere on it: a valley.
// Along the valley's spine that extremum says all there is to say:
// - on the side the surfaces curve apart to, past the tolerance: they do not meet;
// - on the other, past the tolerance: a branch passes on each side of the spine;
// - within the tolerance: they touch, by the touching rule, and the stretch is followed to where
//   that ends. If the surfaces pass through one another past an end of it, what is there is a
//   crossing whose two branches turn into one, or cross (a turn sharper than the tolerance is a
//   point both end at). If the separation is one bowl along the spine too, ending inside both
//   boxes, they touch at its point. Otherwise they touch along it, and where they pass through one
//   another past an end of it two branches leave that end. Where the curvature across it passes
//   zero the surfaces change sides, as two tubes do that share a circle: a branch runs through that
//   place, and the touching ends and starts there.

#include <vector>

#include "March.h"
#include "Side.h"
#include "Singular.h"
#include "Subdivide.h"

namespace hz::geo::intersect::detail {

class Valleys {
public:
    Valleys(const Side& a, const Side& b, Tracer& tracer, std::vector<Known>& known, Found& found)
        : a_(a), b_(b), tracer_(tracer), known_(known), found_(found) {}

    /// Adds what a pair of pieces of @p size holds whose separation has the valley @p v. False
    /// where it cannot be said and the pair is to be split.
    bool settle(const Critical& v, double size);

private:
    void follow(const Ridge& r);
    void branchesBeside(const Ridge& r);
    /// Adds the end of a curve the surfaces touch along that two branches leave.
    void branchesLeave(const Spine::Left& end, std::vector<Trace>& pieces);
    /// Adds the points a spine's two branches meet at between the places @p x and @p y.
    void branchesMeet(const Ridge& x, const Ridge& y);
    /// The same where the separation turns once between them at most.
    void branchesMeetBetween(const Ridge& x, const Ridge& y);
    /// Adds the place between @p from and @p to on a piece of a touching where the surfaces change
    /// sides, and the cut it makes.
    void changesSides(const Trace& t, double from, double to, std::vector<Tracer::Cut>& cuts);
    /// A place of the spine between @p x and @p y where the separation turns; false where it does
    /// not from the one to the other.
    bool turning(const Ridge& x, const Ridge& y, Ridge& out) const;
    /// From a place @p r of the spine where rounding hides two branches, @p step tolerances the one
    /// way or the other: the last place where it does, @p in, and one past it. False where the
    /// spine ends before that; @p in is then the last place looked at.
    bool hiddenTo(const Ridge& r, double step, Ridge& in, Ridge& past) const;
    /// Of a spine two branches run along, so near one another at its place @p r that rounding hides
    /// them: the point where they cross, if they do. False if not; @p end is then true where that
    /// is for there being none past it on one side: they turn into one there.
    bool branchesTogether(const Ridge& r, bool* end = nullptr);
    void addPoint(const Critical& c, double radius);
    bool inBoxes(const Ridge& r) const;
    /// Whether the spine from @p front to @p back, @p length long and level all along, is the
    /// middle of a bowl: past the boxes the surfaces part from one another both ways, and soon. Its
    /// places there are then the bowl's too, and nowhere else is anything found beside them. @p
    /// bottom: the least separation, where given.
    bool middleOfBowl(const Ridge& front, const Ridge& back, double length,
                      double* bottom = nullptr);
    /// How far the place is outside the boxes, less than nothing inside them.
    double outside(const Ridge& r) const;

    const Side& a_;
    const Side& b_;
    Tracer& tracer_;
    std::vector<Known>& known_;
    Found& found_;
    std::vector<Trace> followed_;  ///< every spine's pieces, whatever they came to
};

}  // namespace hz::geo::intersect::detail
