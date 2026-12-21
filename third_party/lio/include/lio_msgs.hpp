#pragma once
// lio sensor topics over fastmq (docs/lio_design.md): what loader3d (a recording), the live bag player or a driver
// publishes, and what lio and the web UI read. The LID1 recording file stores each record as exactly the payload
// published on its topic, so replay is a copy.
//
//   PREFIX.meta   inline Blob<65536>, capacity 4: the recording's metadata (JSON, UTF-8), once, first
//   PREFIX.lidar  arena <16 frames, 64 MB>: LidarHead, then Point[n]; frame type DATA / END, width n, height sensor
//   PREFIX.imu    inline Blob<256>, capacity 1024: ImuMsg
//   PREFIX.odom   inline Blob<256>, capacity 1024: OdomMsg (wheel odometry)
//   PREFIX.ctl    inline Blob<64>, capacity 16: control to the publisher (CtlMsg: pause, resume, speed, stop)
//
// A front end (lio_ref, later lio) reads those and publishes, under its own prefix OUT (default PREFIX_ref):
//   OUT.odom      inline Blob<256>, capacity 1024: OdomMsg, the body (IMU) pose at each scan end
//   OUT.scan      arena: LidarHead + Point[n], the registered downsampled scan in the world frame
//   OUT.diag      inline Blob<1024>, capacity 256: LioDiag, one per processed scan (docs/lio_design.md section 4)
// These are never blocking for the front end: a message the reader has not made room for is dropped and counted.
//
// Queue semantics (one subscriber, back-pressure): the publisher waits while the subscriber has not taken a message.
// Every topic ends with one END message. Numbers are little-endian. Messages carry a version; readers check it.
#include <cstddef>
#include <cstdint>
#include <string>

namespace lio_msgs {

constexpr uint32_t kVersion = 1;
enum Type : uint32_t { DATA = 1, END = 4, CTL = 10 };
enum Kind : uint8_t { LIDAR = 1, IMU = 2, ODOM = 3 };

constexpr size_t kMetaBytes = 65536, kMetaCap = 4;
constexpr size_t kSmallBytes = 256, kSmallCap = 1024;
constexpr size_t kCtlBytes = 64, kCtlCap = 16;
constexpr size_t kArenaCap = 16, kArenaBytes = 64u * 1024u * 1024u;
constexpr size_t kDiagBytes = 1024, kDiagCap = 256;

// a lidar point in the sensor frame; t: seconds after the sweep start (the frame's stamp)
struct Point {
  float x, y, z, t;
  uint16_t intensity, ring;
};
static_assert(sizeof(Point) == 20, "Point is 20 bytes");

struct LidarHead {
  uint32_t version, seq;  // seq: frame number in the recording
  uint32_t n, sensor;     // points; sensor id (meta "lidars" index)
  double stamp;           // sweep start (s, sensor clock)
  double t_end;           // the latest point time in the sweep (s after stamp)
};
static_assert(sizeof(LidarHead) == 32, "LidarHead is 32 bytes");

struct ImuMsg {
  double stamp;
  double gyro[3];  // rad/s, IMU frame
  double acc[3];   // m/s^2, IMU frame
  uint32_t seq, sensor;
};
static_assert(sizeof(ImuMsg) == 64, "ImuMsg is 64 bytes");

struct OdomMsg {
  double stamp;
  double p[3], q[4];  // pose of the odometry's child frame in its odometry frame (q: x y z w)
  double v[3], w[3];  // twist in the child frame
  uint32_t seq, sensor;
};
static_assert(sizeof(OdomMsg) == 120, "OdomMsg is 120 bytes");

// per-scan diagnostics of a front end (version kDiagVersion; readers check it)
constexpr uint32_t kDiagVersion = 1;
enum DiagFlag : uint32_t {
  DEGENERATE = 1,   // the weakest translation direction has < 2 % of the strongest's information (a corridor, a plane)
  FEW_MATCHES = 2,  // < 50 effective (planar) correspondences
  IMU_GAP = 4,      // an IMU gap > 50 ms in the sweep
  DIVERGING = 8,    // |v| > 30 m/s, |b_a| > 2 m/s^2, |b_g| > 1 rad/s or |g| off 9.81 by > 1 m/s^2
  SLOW = 16,        // processing took longer than the time since the previous scan
  NO_POINTS = 32,   // no point survived the filters (scan skipped)
};
struct LioDiag {
  uint32_t version, seq;
  double stamp;          // scan end (s, sensor clock)
  float ms[5];           // processing: IMU + undistortion, downsampling, iterated update, map insertion, total
  uint32_t points_in;    // after the input filters (blind, every n-th)
  uint32_t points_down;  // after the voxel filter
  uint32_t effective;    // planar correspondences in the last iteration
  uint32_t map_points;   // ikd-Tree valid points
  uint32_t imu_samples;  // in the sweep
  float imu_gap_max;     // s
  float res_mean;        // mean |point-to-plane residual| of the effective points (m)
  float info_t[3];       // eigenvalues of the translation information sum(n n^T) over the correspondences, ascending
  float info_r[3];       // eigenvalues of the rotation information sum((p x R^T n)(...)^T), ascending
  double p[3], v[3], rpy[3], bg[3], ba[3];  // state after the update (rpy: rad)
  float grav_norm;       // |g| estimated
  float sigma_p[3], sigma_r[3];             // sqrt of the covariance's diagonal: position (m), rotation (rad)
  uint32_t flags;        // DiagFlag
  float period_s;        // time since the previous scan's end
  uint32_t reserved;     // 0 (explicit padding: no implicit bytes in the record)
};
static_assert(sizeof(LioDiag) == 248, "LioDiag is 248 bytes");

enum Ctl : uint32_t { PAUSE = 1, RESUME = 2, SPEED = 3, STOP = 4 };
struct CtlMsg {
  uint32_t cmd, pad;
  double value;  // SPEED: the new speed (0: as fast as the subscriber takes it)
};

inline std::string topic(const std::string& prefix, const char* name) { return prefix + "." + name; }

}  // namespace lio_msgs
