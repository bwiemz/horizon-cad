#pragma once

// The external STEP corpus (step/README.md) as the tests' parameters.

#include <gtest/gtest.h>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <ostream>
#include <string>
#include <vector>

#include "StepAcceptance.h"

namespace hz::interop {

/// The corpus's folder (a function, not a static path: constructing one
/// can throw, and nothing would catch it before main).
inline std::filesystem::path corpusDir() {
    return {HZ_STEP_CORPUS_DIR};
}

inline const std::vector<CorpusEntry>& corpus() {
    static const std::vector<CorpusEntry> entries = readManifest(corpusDir() / "manifest.json");
    return entries;
}

inline std::string testName(const ::testing::TestParamInfo<CorpusEntry>& info) {
    std::string name = std::filesystem::path(info.param.file).stem().string();
    std::replace_if(
        name.begin(), name.end(),
        [](char c) { return std::isalnum(static_cast<unsigned char>(c)) == 0; }, '_');
    return name;
}

/// A test's name for gtest's messages: its file's.
inline void PrintTo(const CorpusEntry& entry, std::ostream* out) {
    *out << entry.file;
}

}  // namespace hz::interop
