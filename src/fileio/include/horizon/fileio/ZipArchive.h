#pragma once

#include <string>
#include <utility>
#include <vector>

namespace hz::io {

/// A ZIP archive's bytes, as a 3MF package is one: each file deflated, named
/// as given (forward slashes, no leading one), in the order given. Every
/// entry is dated 1980-01-01, so the same files always make the same bytes.
/// Empty, with why in @p error, when an archive would need ZIP64 (a file or
/// the archive past 4 GB, or 65535 files or more) or zlib fails.
std::string zipArchive(const std::vector<std::pair<std::string, std::string>>& files,
                       std::string* error = nullptr);

}  // namespace hz::io
