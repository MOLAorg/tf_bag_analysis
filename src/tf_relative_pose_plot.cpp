// tf_relative_pose_plot: plot the relative pose (XYZ + roll/pitch/yaw) between
// two TF frames over the duration of a rosbag2.
//
// Usage:
//   tf_relative_pose_plot <bag_path> <reference_frame_id> <target_frame_id>
//                          [--rate HZ] [--csv <output.csv>] [--no-plot]
//
// bag_path may be a directory containing a metadata.yaml (typical rosbag2
// layout) or a single .mcap/.db3 file.
//
// The tool replays all /tf and /tf_static (including namespaced) topics into
// a tf2 buffer sized to cover the whole bag, then samples
// lookupTransform(reference_frame_id, target_frame_id, t) at a fixed rate
// over the bag's TF time span. The result (pose of target_frame_id expressed
// in reference_frame_id) is plotted with gnuplot and/or written as CSV.

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <set>
#include <sstream>
#include <string>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.hpp>
#include <vector>

namespace
{

constexpr double kPi = 3.14159265358979323846;

// Returns true if the topic name refers to a "tf_static" feed (root
// "/tf_static" or namespaced "<ns>/tf_static").
bool is_static_tf_topic(const std::string& topic)
{
  static const std::string kSuffix = "tf_static";
  if (topic == "/" + kSuffix) return true;
  return topic.size() > kSuffix.size() + 1 &&
         topic.compare(topic.size() - kSuffix.size(), kSuffix.size(), kSuffix) == 0 &&
         topic[topic.size() - kSuffix.size() - 1] == '/';
}

struct Sample
{
  double time_s;
  double x, y, z;
  double roll_deg, pitch_deg, yaw_deg;
};

// Avoids printing "-0" for values that are zero up to floating-point noise
// (round-to-nearest makes (-0.0 + 0.0) == +0.0).
double clean_zero(double v) { return v + 0.0; }

void print_usage()
{
  std::cerr << "Usage: tf_relative_pose_plot <bag_path> <reference_frame_id> "
               "<target_frame_id> [--rate HZ] [--csv <output.csv>] [--no-plot]\n";
}

void write_csv(const std::string& path, const std::vector<Sample>& samples)
{
  std::ofstream ofs(path);
  if (!ofs)
  {
    std::cerr << "Cannot write CSV to '" << path << "'\n";
    return;
  }
  ofs << "time_s,x,y,z,roll_deg,pitch_deg,yaw_deg\n";
  for (const auto& s : samples)
  {
    ofs << s.time_s << ',' << s.x << ',' << s.y << ',' << s.z << ',' << s.roll_deg << ','
        << s.pitch_deg << ',' << s.yaw_deg << '\n';
  }
  std::cerr << "Wrote CSV: " << path << "\n";
}

void plot_with_gnuplot(
    const std::vector<Sample>& samples, const std::string& reference_frame,
    const std::string& target_frame, const std::string& bag_path)
{
  FILE* gp = popen("gnuplot -persist", "w");
  if (!gp)
  {
    std::cerr << "Failed to launch gnuplot. Install it (e.g. 'sudo apt install "
                 "gnuplot-qt') or pass --no-plot / --csv.\n";
    return;
  }

  std::ostringstream script;
  script << "set term qt size 1000,1200\n";
  script << "set termoption noenhanced\n";
  script << "set multiplot layout 6,1 title \"Relative pose: '" << target_frame << "' w.r.t. '"
         << reference_frame << "'  (" << bag_path << ")\" font \",12\"\n";
  script << "unset key\nset grid\nset lmargin 14\n";

  script << "$data << EOD\n";
  for (const auto& s : samples)
  {
    script << s.time_s << ' ' << s.x << ' ' << s.y << ' ' << s.z << ' ' << s.roll_deg << ' '
           << s.pitch_deg << ' ' << s.yaw_deg << '\n';
  }
  script << "EOD\n";

  script << "set ylabel 'x [m]'\nplot $data using 1:2 with lines lw 1.5 lc rgb '#1f77b4'\n";
  script << "set ylabel 'y [m]'\nplot $data using 1:3 with lines lw 1.5 lc rgb '#1f77b4'\n";
  script << "set ylabel 'z [m]'\nplot $data using 1:4 with lines lw 1.5 lc rgb '#1f77b4'\n";
  script << "set ylabel 'roll [deg]'\nplot $data using 1:5 with lines lw 1.5 lc rgb '#d62728'\n";
  script << "set ylabel 'pitch [deg]'\nplot $data using 1:6 with lines lw 1.5 lc rgb '#d62728'\n";
  script << "set xlabel 'time [s]'\nset ylabel 'yaw [deg]'\nplot $data using 1:7 with lines lw "
            "1.5 lc rgb '#d62728'\n";
  script << "unset multiplot\n";

  const std::string s = script.str();
  std::fwrite(s.data(), 1, s.size(), gp);
  pclose(gp);
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc < 4)
  {
    print_usage();
    return 1;
  }
  const std::string bag_path        = argv[1];
  const std::string reference_frame = argv[2];
  const std::string target_frame    = argv[3];

  double      rate_hz = 20.0;
  std::string csv_out;
  bool        no_plot = false;
  for (int i = 4; i < argc; ++i)
  {
    const std::string a = argv[i];
    if (a == "--rate" && i + 1 < argc)
      rate_hz = std::stod(argv[++i]);
    else if (a == "--csv" && i + 1 < argc)
      csv_out = argv[++i];
    else if (a == "--no-plot")
      no_plot = true;
    else
    {
      std::cerr << "Unknown argument: " << a << "\n";
      print_usage();
      return 1;
    }
  }
  if (rate_hz <= 0.0)
  {
    std::cerr << "--rate must be > 0\n";
    return 1;
  }

  // Pick storage_id based on extension (or let rosbag2 auto-detect via "").
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path;
  const auto ext      = std::filesystem::path(bag_path).extension().string();
  if (ext == ".mcap")
    storage_options.storage_id = "mcap";
  else if (ext == ".db3")
    storage_options.storage_id = "sqlite3";
  // else: leave empty - rosbag2 will read metadata.yaml from the dir.

  rosbag2_cpp::ConverterOptions converter_options;
  converter_options.input_serialization_format  = "cdr";
  converter_options.output_serialization_format = "cdr";

  rosbag2_cpp::Reader reader;
  try
  {
    reader.open(storage_options, converter_options);
  }
  catch (const std::exception& e)
  {
    std::cerr << "Failed to open bag '" << bag_path << "': " << e.what() << "\n";
    return 2;
  }

  // Find all TFMessage topics, classifying /tf vs /tf_static (root or namespaced).
  std::set<std::string> tf_topics, tf_static_topics;
  for (const auto& ti : reader.get_all_topics_and_types())
  {
    if (ti.type != "tf2_msgs/msg/TFMessage") continue;
    if (is_static_tf_topic(ti.name))
      tf_static_topics.insert(ti.name);
    else
      tf_topics.insert(ti.name);
  }
  if (tf_topics.empty() && tf_static_topics.empty())
  {
    std::cerr << "No tf2_msgs/msg/TFMessage topics found in bag.\n";
    return 3;
  }

  rclcpp::Serialization<tf2_msgs::msg::TFMessage> serde;

  // Pass 1: read all transforms into memory (static + dynamic, with their
  // header.stamp), and track the time span covered by dynamic transforms.
  std::vector<geometry_msgs::msg::TransformStamped> static_transforms;
  std::vector<geometry_msgs::msg::TransformStamped> dynamic_transforms;
  std::set<std::string>                             frames_seen;

  bool    have_span = false;
  int64_t t0_ns = 0, t1_ns = 0;

  while (reader.has_next())
  {
    auto       bag_msg    = reader.read_next();
    const bool is_static  = tf_static_topics.count(bag_msg->topic_name) > 0;
    const bool is_dynamic = tf_topics.count(bag_msg->topic_name) > 0;
    if (!is_static && !is_dynamic) continue;

    tf2_msgs::msg::TFMessage  tf_msg;
    rclcpp::SerializedMessage serialized(*bag_msg->serialized_data);
    try
    {
      serde.deserialize_message(&serialized, &tf_msg);
    }
    catch (const std::exception& e)
    {
      std::cerr << "Deserialize error on " << bag_msg->topic_name << ": " << e.what() << "\n";
      continue;
    }

    for (const auto& tr : tf_msg.transforms)
    {
      frames_seen.insert(tr.header.frame_id);
      frames_seen.insert(tr.child_frame_id);
      if (is_static)
      {
        static_transforms.push_back(tr);
        continue;
      }
      dynamic_transforms.push_back(tr);
      const int64_t stamp_ns =
          static_cast<int64_t>(tr.header.stamp.sec) * 1000000000LL + tr.header.stamp.nanosec;
      if (!have_span)
      {
        t0_ns = t1_ns = stamp_ns;
        have_span     = true;
      }
      t0_ns = std::min(t0_ns, stamp_ns);
      t1_ns = std::max(t1_ns, stamp_ns);
    }
  }

  if (!have_span)
  {
    std::cerr << "No dynamic /tf transforms found in bag (only tf_static); cannot build a "
                 "time series.\n";
    return 3;
  }

  // Sort dynamic transforms chronologically so they can be fed to the buffer in order.
  std::sort(
      dynamic_transforms.begin(), dynamic_transforms.end(),
      [](const geometry_msgs::msg::TransformStamped& a,
         const geometry_msgs::msg::TransformStamped& b)
      {
        const int64_t ta =
            static_cast<int64_t>(a.header.stamp.sec) * 1000000000LL + a.header.stamp.nanosec;
        const int64_t tb =
            static_cast<int64_t>(b.header.stamp.sec) * 1000000000LL + b.header.stamp.nanosec;
        return ta < tb;
      });

  // Size the tf2 buffer cache to cover the whole bag span.
  const double        span_sec   = static_cast<double>(t1_ns - t0_ns) * 1e-9;
  const tf2::Duration cache_time = tf2::durationFromSec(std::max(span_sec, 1.0) + 5.0);

  auto            clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  tf2_ros::Buffer buffer(clock, cache_time);

  for (const auto& tr : static_transforms) buffer.setTransform(tr, "bag", /*is_static=*/true);
  for (const auto& tr : dynamic_transforms) buffer.setTransform(tr, "bag", /*is_static=*/false);

  // Pass 2: sample the relative transform at a fixed rate over [t0, t1].
  const int64_t       dt_ns = static_cast<int64_t>(1e9 / rate_hz);
  std::vector<Sample> samples;
  uint64_t            n_ok = 0, n_failed = 0;

  for (int64_t t_ns = t0_ns; t_ns <= t1_ns; t_ns += dt_ns)
  {
    const tf2::TimePoint tp{tf2::Duration(t_ns)};
    try
    {
      const auto tr = buffer.lookupTransform(reference_frame, target_frame, tp);

      Sample s;
      s.time_s = static_cast<double>(t_ns - t0_ns) * 1e-9;
      s.x      = tr.transform.translation.x;
      s.y      = tr.transform.translation.y;
      s.z      = tr.transform.translation.z;

      const tf2::Quaternion q(
          tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z,
          tr.transform.rotation.w);
      double roll, pitch, yaw;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
      s.roll_deg  = clean_zero(roll * 180.0 / kPi);
      s.pitch_deg = clean_zero(pitch * 180.0 / kPi);
      s.yaw_deg   = clean_zero(yaw * 180.0 / kPi);

      samples.push_back(s);
      ++n_ok;
    }
    catch (const tf2::TransformException&)
    {
      ++n_failed;
    }
  }

  std::cerr << "Bag TF time span: " << span_sec << " s\n";
  std::cerr << "Samples: " << n_ok << " ok, " << n_failed << " failed (no valid transform)\n";

  if (samples.empty())
  {
    std::cerr << "No valid '" << reference_frame << "' -> '" << target_frame
              << "' transform found anywhere in the bag.\n";
    std::cerr << "Frames seen in bag (" << frames_seen.size() << "): ";
    bool first = true;
    for (const auto& f : frames_seen)
    {
      if (!first) std::cerr << ", ";
      std::cerr << "'" << f << "'";
      first = false;
    }
    std::cerr << "\n";
    return 4;
  }

  if (!csv_out.empty()) write_csv(csv_out, samples);

  if (!no_plot) plot_with_gnuplot(samples, reference_frame, target_frame, bag_path);

  return 0;
}
