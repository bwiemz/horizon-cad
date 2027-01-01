#pragma once

// Random lofts and sweeps with a cut, a fillet or a chamfer, and a shell after one another, each
// step looked at. No GoogleTest.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ExactBlendOracle.h"
#include "ExactBooleanCases.h"
#include "ExactGuideRandom.h"
#include "ExactPointRandom.h"
#include "ExactShapes.h"
#include "ExactShellOracle.h"
#include "ExactSweepRandom.h"
#include "ExactSweptRandom.h"
#include "horizon/modeling/ExactBoolean.h"
#include "horizon/modeling/ExactCheck.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactReface.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/modeling/MassProperties.h"
#include "horizon/topology/ExactTolerance.h"
#include "horizon/topology/Solid.h"

namespace hz::swept_cases {

/// What came of one: how each step ended, and what was wrong with one; empty where nothing was.
struct AfterSwept {
    std::map<std::string, std::string> steps;  ///< "" where it was made, else why it was not
    std::string wrong;
};

/// What is drawn: a loft between sections or a sweep, a loft along guides, or one that starts or
/// ends at a point.
enum class SweptKind { Plain, AlongGuides, ToAPoint };

/// What is made of one random loft or sweep.
class SweptFuzz {
public:
    using Solid = std::unique_ptr<topo::Solid>;

    explicit SweptFuzz(unsigned seed, SweptKind of = SweptKind::Plain)
        : m_seed(seed), m_of(of), m_rng(seed) {}

    AfterSwept run() {
        const Solid part = after({&SweptFuzz::cut, &SweptFuzz::blend});
        if (part != nullptr) {
            const bool isBoth = m_rng() % 2 == 0;
            shell(*part, m_extent * std::pow(10.0, among(-3.0, -1.2)), isBoth);
        }
        return std::move(m_after);
    }

    /// The same as drawn, or after the cut and the blend where it @p isWorked, with walls of
    /// @p share of its extent, open at both ends.
    AfterSwept thin(double share, bool isWorked) {
        const Solid part = isWorked ? after({&SweptFuzz::cut, &SweptFuzz::blend}) : after({});
        if (part != nullptr) shell(*part, m_extent * share, true);
        return std::move(m_after);
    }

private:
    using Step = Solid (SweptFuzz::*)(Solid);

    /// The part after @p steps; none where one of them went wrong.
    Solid after(std::initializer_list<Step> steps) {
        Solid part = drawn();
        if (part == nullptr) return nullptr;
        m_extent = topo::exactExtent(*part);
        for (const Step step : steps) {
            part = (this->*step)(std::move(part));
            if (!m_after.wrong.empty() || part == nullptr) return nullptr;
        }
        return part;
    }

    unsigned m_seed;
    SweptKind m_of;
    std::mt19937 m_rng;
    double m_extent = 0.0;
    AfterSwept m_after;

    double among(double lo, double hi) { return boolean_cases::real(m_rng, lo, hi); }

    Solid drawn() {
        std::string why;
        Solid part;
        const unsigned kind = m_seed % 3;
        if (m_of == SweptKind::AlongGuides) {
            const GuidedCase one = randomGuided(m_rng, among(0.0, 0.8));
            part = model::exact::loft(one.sections, one.guides, one.between, "b", &why);
        } else if (m_of == SweptKind::ToAPoint) {
            const PointedLoft one = randomPointed(m_rng, among(0.0, 0.8));
            part = model::exact::loft(one.sections, one.ends, {}, one.between, "b", &why);
        } else if (kind == 0) {
            const LoftCase one = randomLoft(m_rng, among(0.0, 1.0)).drawn;
            part = model::exact::loft(one.sections, one.between, "b", &why);
        } else {
            const SweepCase one = randomSweep(m_seed, 0.25, kind == 1 ? 0.0 : 0.5);
            part = model::exact::sweep(one.profile(), one.plane, one.path(), "b", &why);
        }
        m_after.steps["drawn"] = why;
        return part;
    }

    void isWrong(const std::string& step, const std::string& what) {
        if (m_after.wrong.empty() && !what.empty()) m_after.wrong = step + ": " + what;
    }

    /// What all of @p bodies hold, each of which is looked at.
    double volumeOf(const std::string& step, const std::vector<Solid>& bodies) {
        double all = 0.0;
        for (const Solid& body : bodies) {
            for (const auto& issue : model::checkExact(*body, topo::exactTolerance(*body))) {
                isWrong(step, issue.detail);
            }
            const auto mass = model::MassPropertiesCalculator::compute(*body);
            if (!mass.valid) isWrong(step, mass.problem);
            all += mass.volume;
        }
        return all;
    }

    /// The largest of @p bodies.
    static Solid largestOf(std::vector<Solid> bodies) {
        Solid* most = nullptr;
        double held = -1.0;
        for (Solid& body : bodies) {
            const auto mass = model::MassPropertiesCalculator::compute(*body);
            if (mass.volume <= held) continue;
            held = mass.volume;
            most = &body;
        }
        return most == nullptr ? nullptr : std::move(*most);
    }

    /// A box or a rod about a place of an edge, taken out: that and what is in both are all of it.
    Solid cut(Solid part) {
        const auto& edges = part->edges();
        const topo::Edge& edge = edges[m_rng() % edges.size()];
        const double t = edge.curveStart + (edge.curveEnd - edge.curveStart) * among(0.0, 1.0);
        geo::Frame frame = boolean_cases::randomFrame(m_rng, 0.0);
        if (m_rng() % 3 == 0) frame = geo::Frame();
        frame.origin = edge.exactCurve->evaluate(t);
        // One after another: which of a call's arguments is drawn first is the compiler's to say.
        Vec3 half;
        for (double* size : {&half.z, &half.y, &half.x}) *size = 0.5 * m_extent * among(0.05, 0.4);
        geo::Frame foot = frame;
        foot.origin = boolean_cases::pointOf(frame, half * -1.0);
        Solid tool = m_rng() % 2 == 0
                         ? model::exact::makeBox(foot, 2.0 * half.x, 2.0 * half.y, 2.0 * half.z)
                         : model::exact::makeCylinder(foot, half.x, 2.0 * half.z);
        tool = boolean_cases::renamed(std::move(tool), "t");
        std::map<model::BooleanType, double> held;
        std::vector<Solid> left;
        for (const auto type : {model::BooleanType::Intersect, model::BooleanType::Subtract}) {
            auto made = model::exact::combine(*part, *tool, type);
            if (made.outcome == model::exact::BooleanOutcome::Refused) {
                m_after.steps["cut"] = made.reason;
                return part;
            }
            held[type] = volumeOf("cut", made.bodies);
            left = std::move(made.bodies);
        }
        m_after.steps["cut"] = "";
        std::vector<Solid> whole;
        whole.push_back(std::move(part));
        const double all = volumeOf("drawn", whole);
        const double off = std::abs(held[model::BooleanType::Intersect] +
                                    held[model::BooleanType::Subtract] - all);
        if (off > 1e-7 * m_extent * m_extent * m_extent) {
            isWrong("cut", "the two parts hold " + std::to_string(off) + " more or less than all");
        }
        return largestOf(std::move(left));
    }

    Solid blend(Solid part) {
        std::optional<blend_cases::Asked> asked =
            blend_cases::randomBlend(*part, static_cast<unsigned>(m_rng()));
        if (!asked) return part;
        auto made = asked->of(*part);
        if (const double most = blend_cases::fittingOf(made.reason); most > 0.0) {
            const double largest =
                asked->round ? std::max(asked->onLeft, asked->onRight) : asked->onLeft;
            *asked = blend_cases::scaled(*asked, 0.99 * most / largest);
            made = asked->of(*part);
        }
        const std::string step = asked->round ? "round" : "bevel";
        m_after.steps[step] = made.reason;
        if (made.outcome != model::exact::BooleanOutcome::Made) return part;
        volumeOf(step, made.bodies);
        isWrong(step, blend_cases::wrongWith(*part, *asked, made, m_rng, 6));
        return largestOf(std::move(made.bodies));
    }

    void shell(const topo::Solid& part, double thickness, bool isBoth) {
        blend_cases::AskedShell asked{thickness, {}};
        for (const topo::Face& face : part.faces()) {
            const std::string tag = face.topoId.tag();
            if (tag.find(isBoth ? "/cap_" : "/cap_top") != std::string::npos) {
                asked.open.push_back(face.topoId);
            }
        }
        const auto made = asked.of(part);
        m_after.steps["shell"] = made.reason;
        if (made.outcome != model::exact::BooleanOutcome::Made) return;
        volumeOf("shell", made.bodies);
        const blend_cases::Walls walls(part, asked);
        isWrong("shell", walls.wrongWith(made, m_rng, 10));
        isWrong("shell", walls.wrongBySides(made, m_rng, 30));
    }
};

}  // namespace hz::swept_cases
