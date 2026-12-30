#pragma once

namespace hz::model {

/// How finely round things are drawn: into how many chords a full turn is cut.
struct ChordResolution {
    /// The usual count of a full turn: chords of a circle of radius 5 sag by 0.025.
    static constexpr int kUsual = 32;

    int segmentsPerTurn = kUsual;  ///< chords per full turn of any arc
    /// When positive, each arc's count is instead derived from its own radius so that no chord
    /// sags more than this (forTolerance()).
    double chordTolerance = 0.0;

    /// Chords round a full turn that hold the sag of a circle of @p radius within @p tolerance: a
    /// chord subtends 2 pi/n, so its sag is r (1 - cos(pi/n)), and this inverts that. From 3 to
    /// 4096; the usual count where either is not positive.
    static int forTolerance(double radius, double tolerance);

    /// Chords across an arc of @p radius sweeping @p sweep radians (>= 1): the per-turn count
    /// (segmentsPerTurn, or the radius's own under chordTolerance; at least 3) in proportion to
    /// the sweep, rounded up.
    int stepsFor(double radius, double sweep) const;
};

}  // namespace hz::model
