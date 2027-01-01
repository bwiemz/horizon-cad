#pragma once

// The solids of all the catalogue's lofts and sweeps, for what is made of them after. No
// GoogleTest.

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "ExactGuideCases.h"
#include "ExactPointCases.h"
#include "ExactSweepCases.h"
#include "ExactSweptCases.h"
#include "horizon/modeling/ExactLoft.h"
#include "horizon/modeling/ExactSweep.h"
#include "horizon/topology/Solid.h"

namespace hz::swept_cases {

/// One of the catalogue, made only when it is wanted.
struct SweptPart {
    std::string name;
    std::function<std::unique_ptr<topo::Solid>(std::string&)> made;
};

/// Those that lines and arcs alone make.
inline std::vector<SweptPart> plainParts(double size) {
    std::vector<SweptPart> all;
    for (const std::vector<SweepCase>& some : {directSweeps(size), bentSweeps(size)}) {
        for (const SweepCase& one : some) {
            all.push_back({one.name, [one](std::string& why) {
                               return model::exact::sweep(one.profile(), one.plane, one.path(), "b",
                                                          &why);
                           }});
        }
    }
    return all;
}

/// And all of them.
inline std::vector<SweptPart> allParts(double size) {
    std::vector<SweptPart> all = plainParts(size);
    for (const SweepCase& one : splineSweeps(size)) {
        all.push_back({one.name, [one](std::string& why) {
                           return model::exact::sweep(one.profile(), one.plane, one.path(), "b",
                                                      &why);
                       }});
    }
    for (const std::vector<LoftCase>& some : {straightLofts(size), smoothLofts(size)}) {
        for (const LoftCase& one : some) {
            all.push_back({one.name, [one](std::string& why) {
                               return model::exact::loft(one.sections, one.between, "b", &why);
                           }});
        }
    }
    for (const GuidedCase& one : guidedLofts(size)) {
        all.push_back({one.name, [one](std::string& why) {
                           return model::exact::loft(one.sections, one.guides, one.between, "b",
                                                     &why);
                       }});
    }
    for (const PointedCase& one : pointedLofts(size)) {
        all.push_back({one.name, [one](std::string& why) {
                           return model::exact::loft(one.sections, one.ends, one.guides,
                                                     one.between, "b", &why);
                       }});
    }
    return all;
}

}  // namespace hz::swept_cases
