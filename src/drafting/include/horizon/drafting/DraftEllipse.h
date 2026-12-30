#pragma once

#include "DraftEntity.h"
#include "horizon/math/Constants.h"

namespace hz::draft {

/// An ellipse defined by center, semi-major radius, semi-minor radius, and rotation; or a part of
/// one, from one place on it counter-clockwise to another. A place is given by its parameter t (the
/// eccentric angle, as DXF gives it): center + semiMajor cos t along the major axis + semiMinor
/// sin t along the minor one.
class DraftEllipse : public DraftEntity {
public:
    /// Construct an ellipse.
    /// @param center      Center point
    /// @param semiMajor   Half-length of the major axis
    /// @param semiMinor   Half-length of the minor axis
    /// @param rotation    Rotation of the major axis from the X-axis (radians)
    DraftEllipse(const math::Vec2& center, double semiMajor, double semiMinor,
                 double rotation = 0.0);

    math::BoundingBox boundingBox() const override;
    bool hitTest(const math::Vec2& point, double tolerance) const override;
    std::vector<math::Vec2> snapPoints() const override;
    std::vector<SnapPoint> typedSnapPoints() const override;
    void translate(const math::Vec2& delta) override;
    std::shared_ptr<DraftEntity> clone() const override;
    void mirror(const math::Vec2& axisP1, const math::Vec2& axisP2) override;
    void rotate(const math::Vec2& center, double angle) override;
    void scale(const math::Vec2& center, double factor) override;

    /// The distance from @p point to the nearest point of what is drawn of the ellipse.
    double distanceTo(const math::Vec2& point) const;

    /// Generate points on the ellipse curve for rendering / intersection: @p segments steps to a
    /// whole turn, a part in as many of them as it is of one.
    std::vector<math::Vec2> evaluate(int segments = 64) const;

    /// Draw only the part from parameter @p start on, counter-clockwise through @p sweep (> 0)
    /// radians of it; a turn or more is the whole ellipse.
    void setPart(double start, double sweep);
    bool isWhole() const { return m_sweep >= math::kTwoPi; }
    /// The parameter where the part starts, in [0, 2 pi); 0 for a whole ellipse.
    double start() const { return m_start; }
    /// How far it goes from there; 2 pi for a whole one.
    double sweep() const { return m_sweep; }
    math::Vec2 pointAt(double t) const;
    math::Vec2 startPoint() const { return pointAt(m_start); }
    math::Vec2 endPoint() const { return pointAt(m_start + m_sweep); }
    /// Whether the place at parameter @p t is drawn.
    bool contains(double t) const;

    // Accessors
    const math::Vec2& center() const { return m_center; }
    double semiMajor() const { return m_semiMajor; }
    double semiMinor() const { return m_semiMinor; }
    double rotation() const { return m_rotation; }

    void setCenter(const math::Vec2& center) { m_center = center; }
    void setSemiMajor(double v) { m_semiMajor = v; }
    void setSemiMinor(double v) { m_semiMinor = v; }
    void setRotation(double v) { m_rotation = v; }

private:
    math::Vec2 m_center;
    double m_semiMajor;
    double m_semiMinor;
    double m_rotation;  // radians
    double m_start = 0.0;
    double m_sweep = math::kTwoPi;
};

}  // namespace hz::draft
