# third_party/lio (MIT)

Copied from the lio pipeline of slam-dev (waxz, MIT, [LICENSE](LICENSE)): the 3-D lidar-inertial topics and tools
fast_lio_fastmq reads from and is evaluated with. Kept verbatim; changes belong upstream.

| file | what |
|---|---|
| `include/lio_msgs.hpp` | the fastmq topics (`PREFIX.meta`, `.lidar`, `.imu`, `.odom`, `.ctl`; a front end's `.odom`, `.scan`, `.diag`) and their message structs, `LioDiag` |
| `include/lid_file.hpp` | the LID1 recording format (memory-mapped reader) |
| `src/loader3d.cc` | replays a recording on the topics: stamp-paced or as fast as taken (back-pressure), pause / resume / speed / stop |
| `tools/lid.py` | bag (ROS 1, ROS 2, .mcap) to LID1 converter with checks, live bag player, reader, `parse_diag` |
| `tools/ate.py` | ATE (Umeyama SE(3)) and RPE against ground truth, a body transform for the lever arm, interpolated association |
| `tools/eval_ref.py` | runs a front end on a recording at full speed and scores it; repeats for byte-identity |
