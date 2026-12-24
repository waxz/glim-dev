// glim_fastmq: GLIM (github.com/koide3/glim) without ROS, on the lio topics (third_party/lio/include/lio_msgs.hpp).
//
//   glim_fastmq --config CONFIG_DIR [--prefix lio] [--out DIR] [--extrinsic meta|config] [--odometry-only] [--imu-offset S] [--pub OUT]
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
//   outputs    OUT/config/, OUT/dump/ (GLIM's save), OUT/odom_marg.txt (TUM: each frame's IMU pose as it leaves the
//              odometry's fixed-lag smoother, i.e. final; the odometry alone), a JSON summary on stdout (with the
//              process's CPU time)
//   --odometry-only  no sub mapping, no global mapping: the odometry's cost alone
//   --imu-offset S   added to every IMU stamp (glim_ros's imu_time_offset): an IMU clock S seconds off the lidar's
//   --pub OUT        publish as lio_ref does (lio_msgs.hpp), never blocking (a message nobody took is dropped, counted):
//                    OUT.odom the IMU pose and velocity of each estimated frame, OUT.scan its deskewed points in the
//                    world frame, OUT.diag a LioDiag from what GLIM knows (points, state, biases, pose sigmas; the
//                    fields it has no equivalent for are 0); then OUT/traj.tum, the odometry's final poses
//   --odom-poses TUM  experiment: the mapping gets these IMU poses instead of the odometry's (one per frame, at the frame's
//                    stamp, in a gravity-aligned world; frames without one are dropped); velocities by differences
#include <dlfcn.h>
#include <sys/mman.h>
#include <sys/resource.h>

#include <algorithm>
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
  bool odom_only = false;
  std::string pub_prefix, odom_poses;
  double imu_offset = 0.0;
  for (int a = 1; a < argc; ++a) {
    const std::string s = argv[a];
    if (s == "--config" && a + 1 < argc) config = argv[++a];
    else if (s == "--prefix" && a + 1 < argc) prefix = argv[++a];
    else if (s == "--out" && a + 1 < argc) out_dir = argv[++a];
    else if (s == "--extrinsic" && a + 1 < argc) extrinsic = argv[++a];
    else if (s == "--odometry-only") odom_only = true;
    else if (s == "--odom-poses" && a + 1 < argc) odom_poses = argv[++a];
    else if (s == "--pub" && a + 1 < argc) pub_prefix = argv[++a];
    else if (s == "--imu-offset" && a + 1 < argc) imu_offset = std::atof(argv[++a]);
    else { std::fprintf(stderr, "usage: %s --config CONFIG_DIR [--prefix lio] [--out DIR] [--extrinsic meta|config] "
                         "[--odometry-only] [--imu-offset S] [--pub OUT] [--odom-poses TUM]\n", argv[0]); return 2; }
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
  using DiagBlob = fastmq::Blob<lm::kDiagBytes>;
  std::unique_ptr<fastmq::InlinePublisher<SmallBlob, lm::kSmallCap>> odom_pub;
  std::unique_ptr<fastmq::InlinePublisher<DiagBlob, lm::kDiagCap>> diag_pub;
  std::unique_ptr<fastmq::ArenaPublisher<lm::kArenaCap, lm::kArenaBytes>> scan_pub;
  if (!pub_prefix.empty()) {
    for (const char* t : {"odom", "scan", "diag"}) shm_unlink(lm::topic(pub_prefix, t).c_str());
    odom_pub = std::make_unique<fastmq::InlinePublisher<SmallBlob, lm::kSmallCap>>(lm::topic(pub_prefix, "odom"));
    diag_pub = std::make_unique<fastmq::InlinePublisher<DiagBlob, lm::kDiagCap>>(lm::topic(pub_prefix, "diag"));
    scan_pub = std::make_unique<fastmq::ArenaPublisher<lm::kArenaCap, lm::kArenaBytes>>(lm::topic(pub_prefix, "scan"));
    std::fprintf(stderr, "publishing on %s.{odom,scan,diag}\n", pub_prefix.c_str());  // readers attach after this line
  }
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
  const std::string sub_so = odom_only ? "" : module_name("config_sub_mapping", "sub_mapping", "libsub_mapping.so");
  const std::string glob_so = odom_only ? "" : module_name("config_global_mapping", "global_mapping", "libglobal_mapping.so");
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

  std::vector<std::pair<double, Eigen::Isometry3d>> odom_marg;  // the odometry's final poses
  long n_pub = 0, n_odom_drop = 0, n_scan_drop = 0, n_diag_drop = 0;
  double last_pub_stamp = -1;
  auto publish = [&](const glim::EstimationFrame::ConstPtr& f) {  // --pub: one estimated frame
    const Eigen::Isometry3d& T = f->T_world_imu;
    const Eigen::Quaterniond q(T.linear());
    SmallBlob ob;
    lm::OdomMsg om{};
    om.stamp = f->stamp;
    for (int k = 0; k < 3; ++k) om.p[k] = T.translation()(k), om.v[k] = f->v_world_imu(k);
    om.q[0] = q.x(), om.q[1] = q.y(), om.q[2] = q.z(), om.q[3] = q.w();
    om.seq = (uint32_t)n_pub;
    ob.size = sizeof om, ob.type = lm::DATA, ob.timestamp_ns = 0;
    std::memcpy(ob.data, &om, sizeof om);
    if (!odom_pub->publish(ob, std::chrono::milliseconds(0))) ++n_odom_drop;
    // the deskewed cloud when it has host points (a GPU frame may keep them on the device only), else the
    // preprocessed one (host, lidar frame)
    const bool deskewed = f->frame && f->frame->points && f->frame->size() > 0;
    const size_t np = deskewed ? f->frame->size() : (f->raw_frame ? f->raw_frame->points.size() : 0);
    const size_t stride = std::max<size_t>(1, np / 30000), n = np / stride;
    const size_t bytes = sizeof(lm::LidarHead) + n * sizeof(lm::Point);
    fastmq::ArenaPublisher<lm::kArenaCap, lm::kArenaBytes>::ClaimedFrame fr{};
    if (n > 0 && scan_pub->try_claim(bytes, fr)) {
      lm::LidarHead h{lm::kVersion, (uint32_t)n_pub, (uint32_t)n, 0, f->stamp, 0.0};
      std::memcpy(fr.payload_ptr, &h, sizeof h);
      auto* pts = reinterpret_cast<lm::Point*>(fr.payload_ptr + sizeof h);
      const Eigen::Isometry3d Ts = deskewed ? f->T_world_sensor() : Eigen::Isometry3d(T * f->T_lidar_imu.inverse());
      for (size_t i = 0; i < n; ++i) {
        const Eigen::Vector4d& pt = deskewed ? f->frame->points[i * stride] : f->raw_frame->points[i * stride];
        const Eigen::Vector3d w = Ts * pt.head<3>();
        pts[i] = {(float)w.x(), (float)w.y(), (float)w.z(), 0.f, 0, 0};
      }
      scan_pub->publish(fr, lm::DATA, (uint32_t)n, 0, 0);
    } else if (n > 0) {
      ++n_scan_drop;
    }
    lm::LioDiag d{};
    d.version = lm::kDiagVersion, d.seq = (uint32_t)n_pub, d.stamp = f->stamp;
    d.points_in = f->raw_frame ? (uint32_t)f->raw_frame->size() : 0;
    d.points_down = (uint32_t)np;
    const Eigen::Matrix3d R = T.linear();
    const double rpy[3] = {std::atan2(R(2, 1), R(2, 2)), -std::asin(std::max(-1.0, std::min(1.0, R(2, 0)))), std::atan2(R(1, 0), R(0, 0))};
    for (int k = 0; k < 3; ++k) {
      d.p[k] = T.translation()(k), d.v[k] = f->v_world_imu(k), d.rpy[k] = rpy[k];
      d.ba[k] = f->imu_bias(k), d.bg[k] = f->imu_bias(3 + k);  // GTSAM's bias: accelerometer, then gyro
      d.sigma_r[k] = (float)std::sqrt(std::max(0.0, f->pose_cov(k, k)));         // Pose3: rotation first
      d.sigma_p[k] = (float)std::sqrt(std::max(0.0, f->pose_cov(3 + k, 3 + k)));
    }
    d.flags = np == 0 ? (uint32_t)lm::NO_POINTS : 0u;
    d.period_s = last_pub_stamp < 0 ? 0.f : (float)(f->stamp - last_pub_stamp);
    last_pub_stamp = f->stamp;
    DiagBlob db;
    db.size = sizeof d, db.type = lm::DATA, db.timestamp_ns = 0;
    std::memcpy(db.data, &d, sizeof d);
    if (!diag_pub->publish(db, std::chrono::milliseconds(0))) ++n_diag_drop;
    ++n_pub;
  };
  std::vector<std::pair<double, Eigen::Isometry3d>> ext;  // --odom-poses
  long n_ext = 0, n_ext_missing = 0;
  if (!odom_poses.empty()) {
    std::ifstream f(odom_poses);
    double t, x, y, z, qx, qy, qz, qw;
    while (f >> t >> x >> y >> z >> qx >> qy >> qz >> qw) {
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.translation() << x, y, z;
      T.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
      ext.emplace_back(t, T);
    }
    if (ext.size() < 3) { std::fprintf(stderr, "--odom-poses: no poses in %s\n", odom_poses.c_str()); return 1; }
  }
  auto replace_pose = [&](const glim::EstimationFrame::ConstPtr& f) -> glim::EstimationFrame::ConstPtr {
    if (ext.empty() || !f) return f;
    auto it = std::lower_bound(ext.begin(), ext.end(), f->stamp - 1e-3, [](const auto& e, double t) { return e.first < t; });
    if (it == ext.end() || std::abs(it->first - f->stamp) > 1e-3) { ++n_ext_missing; return nullptr; }
    const auto a = it == ext.begin() ? it : it - 1, b = it + 1 == ext.end() ? it : it + 1;
    auto c = f->clone();
    c->T_world_imu = it->second;
    c->T_world_lidar = it->second * f->T_lidar_imu.inverse();
    c->v_world_imu = (b->second.translation() - a->second.translation()) / (b->first - a->first);
    ++n_ext;
    return c;
  };
  auto pass_results = [&]() {  // GlimROS::timer_callback
    std::vector<glim::EstimationFrame::ConstPtr> est, marg;
    odometry->get_results(est, marg);
    if (odom_pub)
      for (const auto& f : est)
        if (f) publish(f);  // the results may hold empty entries
    for (const auto& f : marg)
      if (f) odom_marg.emplace_back(f->stamp, f->T_world_imu);
    if (!sub_mapping) return;
    for (const auto& f : marg) {
      const auto g = replace_pose(f);
      if (g || ext.empty()) sub_mapping->insert_frame(g);
    }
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
      m.stamp += imu_offset;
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
  for (const char* name : {"odom_marg.txt", "traj.tum"}) {
    if (std::string(name) == "traj.tum" && !odom_pub) continue;
    std::ofstream f(out / name);
    f.precision(9);
    for (const auto& [t, T] : odom_marg) {
      const Eigen::Quaterniond q(T.linear());
      const Eigen::Vector3d p = T.translation();
      f << std::fixed << t << " " << p.x() << " " << p.y() << " " << p.z() << " " << q.x() << " " << q.y() << " " << q.z()
        << " " << q.w() << "\n";
    }
  }
  if (!ext.empty()) std::fprintf(stderr, "--odom-poses: %ld frames replaced, %ld without a pose dropped\n", n_ext, n_ext_missing);
  rusage ru{};
  getrusage(RUSAGE_SELF, &ru);
  const double cpu_s = ru.ru_utime.tv_sec + ru.ru_stime.tv_sec + 1e-6 * (ru.ru_utime.tv_usec + ru.ru_stime.tv_usec);
  const fs::path dump = out / "dump";
  if (global_mapping) {
    fs::create_directories(dump);
    global_mapping->save(dump.string());
  }
  std::printf("{\"lidar_frames\": %ld, \"imu\": %ld, \"lidar_rejected\": %ld, \"imu_rejected\": %ld, \"input_s\": %.2f, "
              "\"wall_s\": %.2f, \"cpu_s\": %.2f, \"odom_poses\": %zu, \"scans_processed\": %ld, \"odom_dropped\": %ld, "
              "\"scan_dropped\": %ld, \"diag_dropped\": %ld, \"modules\": [\"%s\", \"%s\", \"%s\"], \"cuda\": %s, \"out\": \"%s\"}\n",
              n_lidar, n_imu, n_lidar_bad, n_imu_bad, input_s, wall, cpu_s, odom_marg.size(), n_pub, n_odom_drop, n_scan_drop,
              n_diag_drop, odom_so.c_str(), sub_so.c_str(), glob_so.c_str(),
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
