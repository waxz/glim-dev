// loader3d: replays a LID1 recording (lid_file.hpp) as live sensors over fastmq topics (lio_msgs.hpp).
//
//     loader3d <file.lid> [--prefix lio] [--speed 1] [--start S] [--no-unlink]
//
// The metadata goes out first on PREFIX.meta, then every record in file order (by stamp) on its topic, each at
// wall = start + (stamp - first stamp) / speed (--speed 0: as fast as the subscribers take them), then one END per
// topic. Queue topics: when a subscriber has not taken a message the loader waits (back-pressure), so nothing is
// dropped. PREFIX.ctl (from the web UI) pauses, resumes, changes the speed or stops the replay; a pause or a new speed
// restarts the clock at the current stamp. --start S skips the records of the first S seconds. Prints a JSON summary.
#include <fastmq/fastmq.hpp>
#include <fastmq/fastmq_blob.hpp>
#include <sys/mman.h>
#include <time.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>

#include "lid_file.hpp"
#include "lio_msgs.hpp"

namespace lm = lio_msgs;
using MetaBlob = fastmq::Blob<lm::kMetaBytes>;
using SmallBlob = fastmq::Blob<lm::kSmallBytes>;
using CtlBlob = fastmq::Blob<lm::kCtlBytes>;

static uint64_t mono_ns() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s file.lid [--prefix lio] [--speed 1] [--start S] [--no-unlink]\n", argv[0]);
    return 2;
  }
  std::string prefix = "lio";
  double speed = 1.0, start = 0.0;
  bool unlink = true;
  for (int a = 2; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--prefix" && a + 1 < argc) prefix = argv[++a];
    else if (s == "--speed" && a + 1 < argc) speed = std::atof(argv[++a]);
    else if (s == "--start" && a + 1 < argc) start = std::atof(argv[++a]);
    else if (s == "--no-unlink") unlink = false;
    else { std::fprintf(stderr, "unknown option %s\n", s.c_str()); return 2; }
  }
  lid::File f;
  std::string err;
  if (!f.open(argv[1], &err)) { std::fprintf(stderr, "%s: %s\n", argv[1], err.c_str()); return 1; }
  if (f.version() != lm::kVersion) { std::fprintf(stderr, "LID1 version %u, expected %u\n", f.version(), lm::kVersion); return 1; }
  if (f.meta().size() > lm::kMetaBytes) { std::fprintf(stderr, "metadata too large (%zu bytes)\n", f.meta().size()); return 1; }

  const std::string t_meta = lm::topic(prefix, "meta"), t_lidar = lm::topic(prefix, "lidar"), t_imu = lm::topic(prefix, "imu"),
                    t_odom = lm::topic(prefix, "odom"), t_ctl = lm::topic(prefix, "ctl");
  if (unlink)
    for (const std::string& t : {t_meta, t_lidar, t_imu, t_odom}) shm_unlink(t.c_str());  // a fresh run (the
                                                                                         // control topic is the UI's)
  fastmq::InlinePublisher<MetaBlob, lm::kMetaCap> meta(t_meta);
  fastmq::ArenaPublisher<lm::kArenaCap, lm::kArenaBytes> lidar(t_lidar);
  fastmq::InlinePublisher<SmallBlob, lm::kSmallCap> imu(t_imu), odom(t_odom);
  // the control topic: its publisher (the web UI) may come later or never; attach when it is there
  fastmq::NodeOptions co;
  co.connect_timeout = std::chrono::milliseconds(5);
  std::unique_ptr<fastmq::InlineSubscriber<CtlBlob, lm::kCtlCap>> ctl;
  auto ctl_try = std::chrono::steady_clock::now();
  auto attach_ctl = [&]() {
    if (ctl || std::chrono::steady_clock::now() < ctl_try) return;
    ctl_try = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    try {
      ctl = std::make_unique<fastmq::InlineSubscriber<CtlBlob, lm::kCtlCap>>(t_ctl, co);
    } catch (const std::exception&) {  // no publisher yet
    }
  };

  long waits = 0;
  auto send_small = [&](fastmq::InlinePublisher<SmallBlob, lm::kSmallCap>& pub, uint32_t type, const uint8_t* p, uint32_t n) {
    static SmallBlob b;
    b.size = n, b.type = type, b.timestamp_ns = mono_ns();
    if (n) std::memcpy(b.data, p, n);
    while (!pub.publish(b, std::chrono::milliseconds(50))) ++waits;
  };
  auto send_lidar = [&](uint32_t type, const uint8_t* p, uint32_t n, uint32_t npts, uint32_t sensor) {
    fastmq::ArenaPublisher<lm::kArenaCap, lm::kArenaBytes>::ClaimedFrame fr{};
    while (!lidar.try_claim(n ? n : 8, fr)) {  // no room: the subscriber has not taken the frames
      ++waits;
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
    if (n) std::memcpy(fr.payload_ptr, p, n);
    lidar.publish(fr, type, npts, sensor, mono_ns());
  };

  {  // META
    auto* b = new MetaBlob;
    b->size = (uint32_t)f.meta().size(), b->type = lm::DATA, b->timestamp_ns = mono_ns();
    std::memcpy(b->data, f.meta().data(), f.meta().size());
    while (!meta.publish(*b, std::chrono::milliseconds(50))) ++waits;
    delete b;
  }

  size_t off = f.begin();
  lid::Record r;
  double t_first = -1, t0 = 0;
  auto wall0 = std::chrono::steady_clock::now();
  bool paused = false, stop = false, clock_set = false;
  long n_rec[4] = {0, 0, 0, 0};
  const auto w_start = std::chrono::steady_clock::now();
  double last_stamp = 0;
  while (!stop && f.next(off, r)) {
    if (t_first < 0) t_first = r.head->stamp;
    if (r.head->stamp < t_first + start) continue;
    // control
    while (true) {
      attach_ctl();
      CtlBlob cb;
      while (ctl && ctl->try_receive(cb)) {
        if (cb.size < sizeof(lm::CtlMsg)) continue;
        lm::CtlMsg c;
        std::memcpy(&c, cb.data, sizeof c);
        if (c.cmd == lm::PAUSE) paused = true;
        else if (c.cmd == lm::RESUME) paused = false, clock_set = false;
        else if (c.cmd == lm::SPEED) speed = c.value, clock_set = false;
        else if (c.cmd == lm::STOP) stop = true;
      }
      if (!paused || stop) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (stop) break;
    if (speed > 0) {
      if (!clock_set) wall0 = std::chrono::steady_clock::now(), t0 = r.head->stamp, clock_set = true;
      std::this_thread::sleep_until(wall0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                std::chrono::duration<double>((r.head->stamp - t0) / speed)));
    }
    if (r.head->kind == lm::LIDAR) {
      lm::LidarHead h;
      std::memcpy(&h, r.data, sizeof h);
      send_lidar(lm::DATA, r.data, r.head->size, h.n, h.sensor);
    } else if (r.head->kind == lm::IMU) {
      send_small(imu, lm::DATA, r.data, r.head->size);
    } else if (r.head->kind == lm::ODOM) {
      send_small(odom, lm::DATA, r.data, r.head->size);
    }
    if (r.head->kind < 4) ++n_rec[r.head->kind];
    last_stamp = r.head->stamp;
  }
  send_lidar(lm::END, nullptr, 0, 0, 0);
  send_small(imu, lm::END, nullptr, 0);
  send_small(odom, lm::END, nullptr, 0);
  const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - w_start).count();
  const double span = t_first < 0 ? 0 : last_stamp - t_first - start;
  std::printf("{\"lidar\": %ld, \"imu\": %ld, \"odom\": %ld, \"wall_s\": %.3f, \"data_s\": %.3f, \"speed_achieved\": %.2f, "
              "\"waits\": %ld, \"stopped\": %s}\n",
              n_rec[lm::LIDAR], n_rec[lm::IMU], n_rec[lm::ODOM], el, span, el > 0 ? span / el : 0.0, waits,
              stop ? "true" : "false");
  std::fflush(stdout);
  std::this_thread::sleep_for(std::chrono::seconds(1));  // the subscribers take the END messages
  return 0;
}
