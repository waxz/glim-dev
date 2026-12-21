#pragma once
// LID1: a lidar-inertial recording (docs/lio_design.md), written by lio/tools/lid.py (from ROS 1 / ROS 2 bags),
// read by loader3d and lio. Memory-mapped, read only.
//
//   "LID1"  u32 version  u32 meta_len  meta (JSON, UTF-8), zero-padded to a multiple of 8 bytes from the file start
//   records, by stamp:  RecHead (16 bytes: u8 kind, u8 sensor, u16 reserved, u32 size, f64 stamp), then `size` bytes:
//                       the topic payload (lio_msgs.hpp: LidarHead + Point[n], ImuMsg, OdomMsg), zero-padded to a
//                       multiple of 8 (every record starts 8-byte aligned)
//   index:  "IDX1"  u64 n  u64 offsets[n] (of the lidar records)
//   tail:   u64 index_offset  "LIDE"
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "lio_msgs.hpp"

namespace lid {

struct RecHead {
  uint8_t kind, sensor;
  uint16_t reserved;
  uint32_t size;
  double stamp;
};
static_assert(sizeof(RecHead) == 16, "RecHead is 16 bytes");

struct Record {
  const RecHead* head;
  const uint8_t* data;
};

class File {
 public:
  ~File() { close(); }
  bool open(const std::string& path, std::string* err = nullptr) {
    auto fail = [&](const char* m) {
      if (err) *err = m;
      close();
      return false;
    };
    fd_ = ::open(path.c_str(), O_RDONLY);
    if (fd_ < 0) return fail("cannot open");
    struct stat st{};
    if (fstat(fd_, &st) != 0 || st.st_size < 32) return fail("too small");
    size_ = (size_t)st.st_size;
    void* p = mmap(nullptr, size_, PROT_READ, MAP_PRIVATE, fd_, 0);
    if (p == MAP_FAILED) return fail("mmap failed");
    base_ = (const uint8_t*)p;
    if (std::memcmp(base_, "LID1", 4) != 0) return fail("not a LID1 file");
    std::memcpy(&version_, base_ + 4, 4);
    uint32_t ml;
    std::memcpy(&ml, base_ + 8, 4);
    if (12 + (size_t)ml > size_) return fail("bad meta length");
    meta_.assign((const char*)base_ + 12, ml);
    first_ = (12 + (size_t)ml + 7) & ~(size_t)7;
    if (std::memcmp(base_ + size_ - 4, "LIDE", 4) != 0) return fail("no tail (truncated?)");
    uint64_t io;
    std::memcpy(&io, base_ + size_ - 12, 8);
    if (io + 12 > size_ || std::memcmp(base_ + io, "IDX1", 4) != 0) return fail("bad index");
    end_ = (size_t)io;
    uint64_t n;
    std::memcpy(&n, base_ + io + 4, 8);
    lidar_off_.resize(n);
    std::memcpy(lidar_off_.data(), base_ + io + 12, 8 * n);
    return true;
  }
  void close() {
    if (base_) munmap((void*)base_, size_);
    if (fd_ >= 0) ::close(fd_);
    base_ = nullptr, fd_ = -1;
  }
  const std::string& meta() const { return meta_; }
  uint32_t version() const { return version_; }
  const std::vector<uint64_t>& lidar_offsets() const { return lidar_off_; }
  // records in file order: start at begin(), next() until it returns false
  size_t begin() const { return first_; }
  bool next(size_t& off, Record& r) const {
    if (off + sizeof(RecHead) > end_) return false;
    r.head = (const RecHead*)(base_ + off);
    r.data = base_ + off + sizeof(RecHead);
    if (off + sizeof(RecHead) + r.head->size > end_) return false;
    off += sizeof(RecHead) + ((r.head->size + 7u) & ~7u);
    return true;
  }

 private:
  int fd_ = -1;
  const uint8_t* base_ = nullptr;
  size_t size_ = 0, first_ = 0, end_ = 0;
  uint32_t version_ = 0;
  std::string meta_;
  std::vector<uint64_t> lidar_off_;
};

}  // namespace lid
