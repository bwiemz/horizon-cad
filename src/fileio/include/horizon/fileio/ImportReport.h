#pragma once

#include <string>
#include <vector>

namespace hz::io {

/// What reading a file left out or changed, in the user's terms — shown
/// before a save could drop the missing items for good.
struct ImportReport {
    /// Items not brought in, each with why: "entity 7 (spline): …".
    std::vector<std::string> skipped;
    /// Items brought in, but not exactly as they were.
    std::vector<std::string> approximated;
    /// Changes made on the way in that lose nothing, such as a drawing in
    /// inches scaled into millimetres. empty() and summary() leave these out.
    std::vector<std::string> converted;
    /// Items read and kept, but not shown: a sheet's dimension whose edge the
    /// part no longer has (DrawingDocumentSpec::notDrawn). The document and
    /// its file keep them, so saving over the file loses nothing: said, but
    /// no reason to keep the document from being saved over it.
    std::vector<std::string> notDrawn;
    /// What a component's part left out when it was read for an assembly (its migration's lines,
    /// its first exact build's failure; DocumentManager::componentsLeftOut), each after the
    /// component's name. The part's, not the assembly's: the assembly and its file lose nothing
    /// by them, so they are said, but are no reason to keep it from being saved over its file.
    std::vector<std::string> ofComponents;
    /// Items read and kept, but not in effect: an old assembly's mate that finds nothing in its
    /// parts as they are built now (AssemblyDocument::unresolvedMates). Kept, and written as they
    /// were read, so saving over the file loses nothing (Ruling 52): said, as notDrawn is.
    std::vector<std::string> notApplied;

    bool empty() const {
        return skipped.empty() && approximated.empty() && notDrawn.empty() &&
               ofComponents.empty() && notApplied.empty();
    }

    /// "2 items were left out, and 1 was approximated."
    std::string summary() const {
        const auto count = [](size_t n, const char* one, const char* many) {
            return std::to_string(n) + " " + (n == 1 ? one : many);
        };
        std::string text;
        if (!skipped.empty()) {
            text = count(skipped.size(), "item was", "items were") + " left out";
        }
        if (!approximated.empty()) {
            if (!text.empty()) text += ", and ";
            text += count(approximated.size(), "item was", "items were") + " approximated";
        }
        if (!notDrawn.empty()) {
            if (!text.empty()) text += ", and ";
            text += count(notDrawn.size(), "item is", "items are") + " not drawn";
        }
        if (!notApplied.empty()) {
            if (!text.empty()) text += ", and ";
            text += count(notApplied.size(), "item is", "items are") + " not applied";
        }
        if (!ofComponents.empty()) {
            if (!text.empty()) text += ", and ";
            text += count(ofComponents.size(), "item of a component's part was",
                          "items of components' parts were") +
                    " left out";
        }
        return text.empty() ? text : text + ".";
    }
};

}  // namespace hz::io
