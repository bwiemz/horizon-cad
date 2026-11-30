#include "horizon/fileio/ZipArchive.h"

#include <zlib.h>

#include <cstdint>
#include <limits>

namespace hz::io {

namespace {

constexpr std::uint32_t kLocalHeader = 0x04034b50;
constexpr std::uint32_t kCentralHeader = 0x02014b50;
constexpr std::uint32_t kEndOfCentral = 0x06054b50;
constexpr std::uint16_t kVersion = 20;  // 2.0: deflate
constexpr std::uint16_t kDeflated = 8;
constexpr std::uint16_t kDosDate = 0x21;  // 1980-01-01
constexpr std::uint16_t kDosTime = 0;     // 00:00:00
constexpr std::uint64_t kMax32 = std::numeric_limits<std::uint32_t>::max();

/// Little-endian, as ZIP's fields are.
void put32(std::string& out, std::uint32_t v) {
    for (unsigned shift = 0; shift < 32U; shift += 8U) {
        out.push_back(static_cast<char>((v >> shift) & 0xFFU));
    }
}

void put16(std::string& out, std::uint16_t v) {
    const std::uint32_t wide = v;
    out.push_back(static_cast<char>(wide & 0xFFU));
    out.push_back(static_cast<char>((wide >> 8U) & 0xFFU));
}

/// Write @p v at @p at, over what is there.
void set32(std::string& out, std::size_t at, std::uint32_t v) {
    for (unsigned shift = 0; shift < 32U; shift += 8U) {
        out[at++] = static_cast<char>((v >> shift) & 0xFFU);
    }
}

/// @p data appended to @p out as raw deflate (no zlib header), as ZIP's
/// method 8 holds it; how many bytes that took in @p packed. The room is made
/// before zlib holds anything, so running out of memory leaks nothing.
bool appendDeflated(const std::string& data, std::string& out, std::uint64_t& packed,
                    std::string* error) {
    const std::size_t at = out.size();
    // compressBound covers zlib's header and trailer, which raw deflate has not.
    const uLong bound = compressBound(static_cast<uLong>(data.size()));
    if (bound < data.size() || at + bound >= kMax32) {
        if (error) *error = "the archive is too large for ZIP without ZIP64";
        return false;
    }
    out.resize(at + bound);
    z_stream stream{};
    if (deflateInit2(&stream, Z_DEFAULT_COMPRESSION, Z_DEFLATED, -MAX_WBITS, 8,
                     Z_DEFAULT_STRATEGY) != Z_OK) {
        out.resize(at);
        if (error) *error = "zlib could not start compressing";
        return false;
    }
    // zlib's interface takes non-const input it does not change.
    stream.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(data.data()));
    stream.avail_in = static_cast<uInt>(data.size());
    stream.next_out = reinterpret_cast<Bytef*>(out.data() + at);
    stream.avail_out = static_cast<uInt>(bound);
    const int status = deflate(&stream, Z_FINISH);
    packed = stream.total_out;
    deflateEnd(&stream);
    out.resize(at + (status == Z_STREAM_END ? packed : 0));
    if (status != Z_STREAM_END) {
        if (error) *error = "zlib could not compress a file of the archive";
        return false;
    }
    return true;
}

}  // namespace

std::string zipArchive(const std::vector<std::pair<std::string, std::string>>& files,
                       std::string* error) {
    if (files.size() >= 0xFFFF) {
        if (error) *error = "too many files for a ZIP archive without ZIP64";
        return {};
    }
    std::string archive;
    std::string central;
    for (const auto& [name, data] : files) {
        // zlib's sizes are 32-bit on some platforms; past 4 GB
        // needs ZIP64 anyway.
        if (data.size() >= kMax32 || name.size() >= 0xFFFF) {
            if (error) *error = "\"" + name + "\" is too large for a ZIP archive without ZIP64";
            return {};
        }
        const auto crc = static_cast<std::uint32_t>(
            crc32(0L, reinterpret_cast<const Bytef*>(data.data()), static_cast<uInt>(data.size())));
        const std::uint64_t offset = archive.size();
        const auto size = static_cast<std::uint32_t>(data.size());
        const auto nameSize = static_cast<std::uint16_t>(name.size());

        put32(archive, kLocalHeader);
        put16(archive, kVersion);
        put16(archive, 0);  // flags
        put16(archive, kDeflated);
        put16(archive, kDosTime);
        put16(archive, kDosDate);
        put32(archive, crc);
        const std::size_t packedAt = archive.size();
        put32(archive, 0);  // the deflated size, once known
        put32(archive, size);
        put16(archive, nameSize);
        put16(archive, 0);  // extra field
        archive += name;
        std::uint64_t packedSize = 0;
        if (!appendDeflated(data, archive, packedSize, error)) return {};
        set32(archive, packedAt, static_cast<std::uint32_t>(packedSize));

        put32(central, kCentralHeader);
        put16(central, kVersion);  // made by
        put16(central, kVersion);  // needed
        put16(central, 0);
        put16(central, kDeflated);
        put16(central, kDosTime);
        put16(central, kDosDate);
        put32(central, crc);
        put32(central, static_cast<std::uint32_t>(packedSize));
        put32(central, size);
        put16(central, nameSize);
        put16(central, 0);  // extra field
        put16(central, 0);  // comment
        put16(central, 0);  // disk
        put16(central, 0);  // internal attributes
        put32(central, 0);  // external attributes
        put32(central, static_cast<std::uint32_t>(offset));
        central += name;
    }
    const std::uint64_t centralAt = archive.size();
    if (centralAt + central.size() + 22 >= kMax32) {
        if (error) *error = "the archive is too large for ZIP without ZIP64";
        return {};
    }
    archive += central;
    put32(archive, kEndOfCentral);
    put16(archive, 0);  // this disk
    put16(archive, 0);  // the central directory's disk
    put16(archive, static_cast<std::uint16_t>(files.size()));
    put16(archive, static_cast<std::uint16_t>(files.size()));
    put32(archive, static_cast<std::uint32_t>(central.size()));
    put32(archive, static_cast<std::uint32_t>(centralAt));
    put16(archive, 0);  // comment
    return archive;
}

}  // namespace hz::io
