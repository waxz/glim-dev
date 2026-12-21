// glim_fastmq: GLIM (github.com/koide3/glim) without ROS, on the lio topics (third_party/lio/include/lio_msgs.hpp).
//
//   glim_fastmq --config CONFIG_DIR [--prefix lio] [--out DIR] [--extrinsic meta|config]
//
// What glim_ros's GlimROS does, with fastmq in place of the ROS subscribers: the same modules (loaded by name from
// the configuration), the same order (preprocess -> odometry -> sub mapping -> global mapping), the same throttling as
// glim_rosbag (wait while the odometry has more than 5 frames queued; the loader feels it as back-pressure), the same
// end of sequence (join each module in turn) and GLIM's own output (global_mapping->save: odom_imu.txt, the odometry;
// traj_imu.txt, after the global optimisation; both TUM, the IMU body).
//
//   inputs     PREFIX.meta (the extrinsic), PREFIX.lidar (LidarHead + Point[n]: x y z, t after the sweep start,
//              intensity, ring), PREFIX.imu (ImuMsg)
//   extrinsic  meta: T_lidar_imu = (the recording's T_imu_lidar)^-1, written into OUT/config/config_sensors.json, a copy
//              of CONFIG_DIR, so the run keeps the configuration it used; config: CONFIG_DIR's value as it is
//   outputs    OUT/config/, OUT/dump/ (GLIM's save), a JSON summary on stdout
#include <dlfcn.h>
#include <sys/mman.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <fastmq/fastmq.hpp>
#include <fastmq/fastmq_blob.hpp>
#include <nlohmann/json.hpp>
#include <spdlog/spdlog.h>

#ifdef GLIM_REF_CUDA
#include <gtsam_points/cuda/nonlinear_factor_set_gpu_create.hpp>
#include <gtsam_points/optimizers/linearization_hook.hpp>
#endif
#include <glim/mapping/async_global_mapping.hpp>
#include <glim/mapping/async_sub_mapping.hpp>
#include <glim/odometry/async_odometry_estimation.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/util/config.hpp>
#include <glim/util/raw_points.hpp>
#include <glim/util/time_keeper.hpp>

#include "lio_msgs.hpp"

namespace lm = lio_msgs;
namespace fs = std::filesystem;
using json = nlohmann::json;

namespace {

json read_json(const fs::path& p) {
  std::ifstream f(p);
  return json::parse(f, nullptr, true, true);  // GLIM's files have comments
}

glim::RawPoints::Ptr convert_frame(const uint8_t* data, size_t size) {
  lm::LidarHead h;
  std::memcpy(&h, data, sizeof h);
  if (sizeof h + (size_t)h.n * sizeof(lm::Point) > size) return nullptr;
  const lm::Point* p = reinterpret_cast<const lm::Point*>(data + sizeof h);
  auto r = std::make_shared<glim::RawPoints>();
  r->stamp = h.stamp;
  r->points.reserve(h.n), r->times.reserve(h.n), r->intensities.reserve(h.n), r->rings.reserve(h.n);
  for (uint32_t i = 0; i < h.n; ++i) {
    r->points.emplace_back(p[i].x, p[i].y, p[i].z, 1.0);
    r->times.push_back(p[i].t);
    r->intensities.push_back(p[i].intensity);
    r->rings.push_back(p[i].ring);
  }
  return r;
}

}  // namespace

int main(int argc, char** argv) {
  std::string config, prefix = "lio", out_dir = ".", extrinsic = "meta";
  for (int a = 1; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--config" && a + 1 < argc) config = argv[++a];
    else if (s == "--prefix" && a + 1 < argc) prefix = argv[++a];
    else if (s == "--out" && a + 1 < argc) out_dir = argv[++a];
    else if (s == "--extrinsic" && a + 1 < argc) extrinsic = argv[++a];
    else { std::fprintf(stderr, "usage: %s --config CONFIG_DIR [--prefix lio] [--out DIR] [--extrinsic meta|config]\n", argv[0]); return 2; }
  }
  if (config.empty() || !fs::exists(fs::path(config) / "config.json")) {
    std::fprintf(stderr, "--config: a GLIM configuration directory (with config.json)\n");
    return 2;
  }
  spdlog::set_level(spdlog::level::info);

  // ---- the topics
  using MetaBlob = fastmq::Blob<lm::kMetaBytes>;
  using SmallBlob = fastmq::Blob<lm::kSmallBytes>;
  fastmq::NodeOptions so;
  so.connect_timeout = std::chrono::milliseconds(30000);
  std::fprintf(stderr, "waiting for %s.* ...\n", prefix.c_str());
  fastmq::InlineSubscriber<MetaBlob, lm::kMetaCap> meta_sub(lm::topic(prefix, "meta"), so);
  fastmq::ArenaSubscriber<lm::kArenaCap, lm::kArenaBytes> lidar_sub(lm::topic(prefix, "lidar"), so);
  fastmq::InlineSubscriber<SmallBlob, lm::kSmallCap> imu_sub(lm::topic(prefix, "imu"), so);
  std::fprintf(stderr, "subscribed to %s.{meta,lidar,imu}\n", prefix.c_str());
  std::fflush(stderr);

  // ---- the configuration: a copy in OUT/config, with the recording's extrinsic
  const fs::path out = fs::absolute(out_dir), cfg = out / "config";
  fs::create_directories(out);
  fs::remove_all(cfg);
  fs::copy(config, cfg, fs::copy_options::recursive);
  {
    auto* mb = new MetaBlob;
    std::vector<double> T;
    if (meta_sub.receive(*mb, std::chrono::milliseconds(30000)) && mb->size > 0) {
      try {
        const json m = json::parse(std::string((const char*)mb->data, mb->size));
        if (m.contains("extrinsics") && m["extrinsics"].contains("T_imu_lidar") && m["extrinsics"]["T_imu_lidar"].is_array())
          T = m["extrinsics"]["T_imu_lidar"].get<std::vector<double>>();
      } catch (const std::exception& e) {
        std::fprintf(stderr, "metadata not parsed: %s\n", e.what());
      }
    } else {
      std::fprintf(stderr, "no metadata on %s.meta\n", prefix.c_str());
    }
    delete mb;
    if (extrinsic == "meta") {
      if (T.size() != 16) {
        std::fprintf(stderr, "--extrinsic meta: the recording has no T_imu_lidar (use --extrinsic config)\n");
        return 1;
      }
      Eigen::Matrix4d M;
      for (int i = 0; i < 16; ++i) M(i / 4, i % 4) = T[i];
      Eigen::Isometry3d T_imu_lidar(M);
      const Eigen::Isometry3d T_lidar_imu = T_imu_lidar.inverse();
      const Eigen::Quaterniond q(T_lidar_imu.linear());
      const Eigen::Vector3d t = T_lidar_imu.translation();
      json s = read_json(cfg / "config_sensors.json");
      s["sensors"]["T_lidar_imu"] = {t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()};
      std::ofstream(cfg / "config_sensors.json") << s.dump(2) << "\n";
      std::fprintf(stderr, "T_lidar_imu from the recording: t = (%.6f, %.6f, %.6f), q = (%.6f, %.6f, %.6f, %.6f)\n", t.x(),
                   t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
    }
  }

  // ---- GLIM, as GlimROS sets it up
  glim::GlobalConfig::instance(cfg.string());
  // the modules are opened by name (dlopen(so_name)): open them here by path first, so the names resolve
  for (const char* m : {"libodometry_estimation_cpu.so", "libodometry_estimation_ct.so", "libodometry_estimation_gpu.so",
                        "libsub_mapping.so", "libsub_mapping_passthrough.so", "libglobal_mapping.so",
                        "libglobal_mapping_pose_graph.so"}) {
    const fs::path p = fs::path(GLIM_MODULE_DIR) / m;
    if (fs::exists(p) && !dlopen(p.c_str(), RTLD_LAZY | RTLD_GLOBAL)) std::fprintf(stderr, "dlopen %s: %s\n", p.c_str(), dlerror());
  }
#ifdef GLIM_REF_CUDA
  gtsam_points::LinearizationHook::register_hook([]() { return gtsam_points::create_nonlinear_factor_set_gpu(); });
#endif
  auto module_name = [](const char* cfg_name, const char* key, const char* dflt) {
    return glim::Config(glim::GlobalConfig::get_config_path(cfg_name)).param<std::string>(key, "so_name", dflt);
  };
  const std::string odom_so = module_name("config_odometry", "odometry_estimation", "libodometry_estimation_cpu.so");
  const std::string sub_so = module_name("config_sub_mapping", "sub_mapping", "libsub_mapping.so");
  const std::string glob_so = module_name("config_global_mapping", "global_mapping", "libglobal_mapping.so");
  spdlog::info("modules: {}, {}, {}", odom_so, sub_so, glob_so);

  auto time_keeper = std::make_unique<glim::TimeKeeper>();
  auto preprocessor = std::make_unique<glim::CloudPreprocessor>();
  auto odom = glim::OdometryEstimationBase::load_module(odom_so);
  if (!odom) { spdlog::critical("failed to load {}", odom_so); return 1; }
  auto odometry = std::make_unique<glim::AsyncOdometryEstimation>(odom, odom->requires_imu());
  std::unique_ptr<glim::AsyncSubMapping> sub_mapping;
  std::unique_ptr<glim::AsyncGlobalMapping> global_mapping;
  if (!sub_so.empty()) {
    auto s = glim::SubMappingBase::load_module(sub_so);
    if (!s) { spdlog::critical("failed to load {}", sub_so); return 1; }
    sub_mapping = std::make_unique<glim::AsyncSubMapping>(s);
  }
  if (sub_mapping && !glob_so.empty()) {
    auto g = glim::GlobalMappingBase::load_module(glob_so);
    if (!g) { spdlog::critical("failed to load {}", glob_so); return 1; }
    global_mapping = std::make_unique<glim::AsyncGlobalMapping>(g);
  }

  auto pass_results = [&]() {  // GlimROS::timer_callback
    std::vector<glim::EstimationFrame::ConstPtr> est, marg;
    odometry->get_results(est, marg);
    if (!sub_mapping) return;
    for (const auto& f : marg) sub_mapping->insert_frame(f);
    for (const auto& s : sub_mapping->get_results())
      if (global_mapping) global_mapping->insert_submap(s);
  };

  // ---- input
  bool end_lidar = false, end_imu = false;
  long n_lidar = 0, n_imu = 0, n_lidar_bad = 0, n_imu_bad = 0;
  double last_lidar = -1, last_imu = -1;
  auto* ib = new SmallBlob;
  const auto w0 = std::chrono::steady_clock::now();
  while (!(end_lidar && end_imu)) {
    bool got = false;
    // IMU first, up to the next frame's end, so the odometry never waits on it
    while (!end_imu && (end_lidar || last_imu <= last_lidar + 0.2) && imu_sub.try_receive(*ib)) {
      got = true;
      if (ib->type == lm::END) { end_imu = true; break; }
      lm::ImuMsg m;
      std::memcpy(&m, ib->data, sizeof m);
      const Eigen::Vector3d acc(m.acc[0], m.acc[1], m.acc[2]), gyro(m.gyro[0], m.gyro[1], m.gyro[2]);
      if (!time_keeper->validate_imu_stamp(m.stamp)) { ++n_imu_bad; continue; }
      odometry->insert_imu(m.stamp, acc, gyro);
      if (sub_mapping) sub_mapping->insert_imu(m.stamp, acc, gyro);
      if (global_mapping) global_mapping->insert_imu(m.stamp, acc, gyro);
      last_imu = m.stamp, ++n_imu;
    }
    // glim_rosbag's throttle: no new frame while the odometry has more than 5 queued
    if (!end_lidar && odometry->workload() <= 5) {
      lidar_sub.receive_zero_copy(
          [&](const fastmq::FrameDescriptor& d, const uint8_t* p) {
            got = true;
            if (d.payload_type == lm::END) { end_lidar = true; return; }
            auto raw = convert_frame(p, d.byte_length);
            if (!raw || !time_keeper->process(raw)) { ++n_lidar_bad; return; }
            last_lidar = raw->stamp;
            odometry->insert_frame(preprocessor->preprocess(raw));
            ++n_lidar;
          },
          std::chrono::milliseconds(0));
    }
    pass_results();
    if (!got) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  delete ib;
  const double input_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();

  // ---- end of sequence: GlimROS::wait
  spdlog::info("waiting for odometry estimation");
  odometry->join();
  pass_results();
  if (sub_mapping) {
    spdlog::info("waiting for local mapping");
    sub_mapping->join();
    for (const auto& s : sub_mapping->get_results())
      if (global_mapping) global_mapping->insert_submap(s);
    if (global_mapping) {
      spdlog::info("waiting for global mapping");
      global_mapping->join();
    }
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
  const fs::path dump = out / "dump";
  if (global_mapping) {
    fs::create_directories(dump);
    global_mapping->save(dump.string());
  }
  std::printf("{\"lidar_frames\": %ld, \"imu\": %ld, \"lidar_rejected\": %ld, \"imu_rejected\": %ld, \"input_s\": %.2f, "
              "\"wall_s\": %.2f, \"modules\": [\"%s\", \"%s\", \"%s\"], \"cuda\": %s, \"out\": \"%s\"}\n",
              n_lidar, n_imu, n_lidar_bad, n_imu_bad, input_s, wall, odom_so.c_str(), sub_so.c_str(), glob_so.c_str(),
#ifdef GLIM_REF_CUDA
              "true",
#else
              "false",
#endif
              out.c_str());
  std::fflush(stdout);
  // the modules' threads and CUDA contexts: leave without running their destructors (GLIM's ROS node does the same
  // through rclcpp shutdown); everything is saved
  std::_Exit(0);
}
