// tf_bag_analysis: analyze TF content of a rosbag2 and emit a report.
//
// Usage:
//   tf_bag_analysis <bag_path> [--md <output.md>]
//
// bag_path may be a directory containing a metadata.yaml (typical rosbag2
// layout) or a single .mcap/.db3 file.

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <set>
#include <sstream>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <type_traits>
#include <vector>

namespace
{

// The bag message receive-timestamp field was renamed from "time_stamp" to
// "recv_timestamp" across rosbag2_storage versions. Detect which one is
// available at compile time so the same source works for all ROS 2 distros.
template <typename T, typename = void>
struct HasTimeStampField : std::false_type
{
};

template <typename T>
struct HasTimeStampField<T, std::void_t<decltype(std::declval<T>().time_stamp)>> : std::true_type
{
};

template <typename T>
int64_t bagMessageRecvTimestampNs(const T& m)
{
  if constexpr (HasTimeStampField<T>::value)
  {
    return m.time_stamp;
  }
  else
  {
    return m.recv_timestamp;
  }
}

struct TopicStats
{
  std::string topic;  // full topic name, e.g. "/tf" or "/ns/tf_static"
  std::string type;  // message type, e.g. "tf2_msgs/msg/TFMessage"
  std::string ns;  // parsed namespace ("" if root)
  std::string kind;  // "tf" or "tf_static"
  uint64_t    msg_count       = 0;
  uint64_t    transform_count = 0;
  int64_t     t_first_ns      = 0;
  int64_t     t_last_ns       = 0;

  // For each (parent,child) edge: transform count + first/last timestamp.
  struct EdgeStats
  {
    uint64_t count      = 0;
    int64_t  t_first_ns = 0;
    int64_t  t_last_ns  = 0;
  };
  std::map<std::pair<std::string, std::string>, EdgeStats> edges;
  std::set<std::string> frames;  // union of parent+child frame_ids
};

// Parse "<ns>/tf" or "<ns>/tf_static" (ns may be empty) from a topic name.
// Returns {namespace, kind} where kind is "tf", "tf_static" or "".
std::pair<std::string, std::string> parse_tf_topic(const std::string& topic)
{
  static const std::string kTf       = "tf";
  static const std::string kTfStatic = "tf_static";

  // Strip trailing '/tf' or '/tf_static'.
  auto ends_with = [&](const std::string& suffix)
  {
    return topic.size() >= suffix.size() &&
           topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) == 0;
  };

  std::string kind;
  std::string head;
  if (ends_with("/" + kTfStatic) || topic == "/" + kTfStatic)
  {
    kind = kTfStatic;
    head = topic.substr(0, topic.size() - (kTfStatic.size() + 1));
  }
  else if (ends_with("/" + kTf) || topic == "/" + kTf)
  {
    kind = kTf;
    head = topic.substr(0, topic.size() - (kTf.size() + 1));
  }
  else
  {
    return {"", ""};
  }
  // head is now the namespace (possibly empty "" meaning root).
  return {head, kind};
}

std::string fmt_time(int64_t ns)
{
  if (ns == 0) return "n/a";
  const double       s = static_cast<double>(ns) * 1e-9;
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << s;
  return oss.str();
}

std::string fmt_hz(uint64_t n, int64_t span_ns)
{
  if (n < 2 || span_ns <= 0) return "n/a";
  const double       hz = static_cast<double>(n - 1) / (static_cast<double>(span_ns) * 1e-9);
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2) << hz;
  return oss.str();
}

void render(
    std::ostream& os, const std::vector<TopicStats>& topics, int64_t bag_t0_ns, int64_t bag_t1_ns,
    bool markdown)
{
  const std::string h1     = markdown ? "# " : "=== ";
  const std::string h2     = markdown ? "## " : "--- ";
  const std::string bullet = markdown ? "- " : " * ";

  os << h1 << "TF bag analysis report\n\n";

  // Count topic kinds.
  size_t                root_tf = 0, root_tf_static = 0, ns_tf = 0, ns_tf_static = 0;
  std::set<std::string> namespaces;
  for (const auto& t : topics)
  {
    const bool root = t.ns.empty();
    if (t.kind == "tf")
    {
      if (root)
        ++root_tf;
      else
        ++ns_tf;
    }
    else if (t.kind == "tf_static")
    {
      if (root)
        ++root_tf_static;
      else
        ++ns_tf_static;
    }
    if (!root) namespaces.insert(t.ns);
  }

  os << h2 << "Topic summary\n\n";
  os << bullet << "Total TF topics: " << topics.size() << "\n";
  os << bullet << "Root /tf: " << root_tf << "\n";
  os << bullet << "Root /tf_static: " << root_tf_static << "\n";
  os << bullet << "Namespaced .../tf: " << ns_tf << "\n";
  os << bullet << "Namespaced .../tf_static: " << ns_tf_static << "\n";
  os << bullet << "Distinct namespaces: " << namespaces.size();
  if (!namespaces.empty())
  {
    os << " (";
    bool first = true;
    for (const auto& n : namespaces)
    {
      if (!first) os << ", ";
      os << n;
      first = false;
    }
    os << ")";
  }
  os << "\n\n";

  os << h2 << "Bag time range\n\n";
  os << bullet << "First message time (s): " << fmt_time(bag_t0_ns) << "\n";
  os << bullet << "Last message time (s):  " << fmt_time(bag_t1_ns) << "\n";
  os << bullet << "Duration (s): " << fmt_time(bag_t1_ns - bag_t0_ns) << "\n\n";

  // Per-topic details.
  os << h2 << "Per-topic statistics\n\n";
  if (markdown)
  {
    os << "| topic | namespace | kind | msgs | transforms | duration (s) | msg "
          "Hz | edges |\n";
    os << "|---|---|---|---:|---:|---:|---:|---:|\n";
  }
  for (const auto& t : topics)
  {
    const int64_t span = t.t_last_ns - t.t_first_ns;
    if (markdown)
    {
      os << "| `" << t.topic << "` | " << (t.ns.empty() ? "(root)" : t.ns) << " | " << t.kind
         << " | " << t.msg_count << " | " << t.transform_count << " | " << fmt_time(span) << " | "
         << fmt_hz(t.msg_count, span) << " | " << t.edges.size() << " |\n";
    }
    else
    {
      os << "Topic: " << t.topic << "\n"
         << "  namespace: " << (t.ns.empty() ? "(root)" : t.ns) << "\n"
         << "  kind:      " << t.kind << "\n"
         << "  messages:  " << t.msg_count << "\n"
         << "  transforms:" << t.transform_count << "\n"
         << "  t_first:   " << fmt_time(t.t_first_ns) << " s\n"
         << "  t_last:    " << fmt_time(t.t_last_ns) << " s\n"
         << "  duration:  " << fmt_time(span) << " s\n"
         << "  msg Hz:    " << fmt_hz(t.msg_count, span) << "\n"
         << "  edges:     " << t.edges.size() << "\n";
    }
  }
  os << "\n";

  // Per-topic frames & edges detail.
  os << h2 << "Frames and edges (per topic)\n\n";
  for (const auto& t : topics)
  {
    os << (markdown ? "### " : "-- ") << "`" << t.topic << "`\n\n";
    os << bullet << "Frames (" << t.frames.size() << "): ";
    bool first = true;
    for (const auto& f : t.frames)
    {
      if (!first) os << ", ";
      os << "`" << f << "`";
      first = false;
    }
    os << "\n\n";

    if (markdown)
    {
      os << "| parent | child | count | Hz | duration (s) |\n";
      os << "|---|---|---:|---:|---:|\n";
    }
    for (const auto& kv : t.edges)
    {
      const auto&   p     = kv.first.first;
      const auto&   c     = kv.first.second;
      const auto&   es    = kv.second;
      const int64_t espan = es.t_last_ns - es.t_first_ns;
      if (markdown)
      {
        os << "| `" << p << "` | `" << c << "` | " << es.count << " | " << fmt_hz(es.count, espan)
           << " | " << fmt_time(espan) << " |\n";
      }
      else
      {
        os << "  " << p << " -> " << c << "  count=" << es.count
           << "  Hz=" << fmt_hz(es.count, espan) << "  dur=" << fmt_time(espan) << "\n";
      }
    }
    os << "\n";
  }

  // Overall frame set.
  std::set<std::string>                        all_frames;
  std::map<std::string, std::set<std::string>> ns_frames;
  for (const auto& t : topics)
  {
    for (const auto& f : t.frames)
    {
      all_frames.insert(f);
      ns_frames[t.ns.empty() ? "(root)" : t.ns].insert(f);
    }
  }
  os << h2 << "All frames\n\n";
  os << bullet << "Total distinct frames: " << all_frames.size() << "\n\n";
  for (const auto& kv : ns_frames)
  {
    os << bullet << "Namespace `" << kv.first << "` (" << kv.second.size() << "): ";
    bool first = true;
    for (const auto& f : kv.second)
    {
      if (!first) os << ", ";
      os << "`" << f << "`";
      first = false;
    }
    os << "\n";
  }
  os << "\n";

  // Mermaid diagram of the union TF graph (per namespace).
  if (markdown)
  {
    os << h2 << "TF graph (Mermaid)\n\n";
    for (const auto& kv : ns_frames)
    {
      os << "### Namespace: " << kv.first << "\n\n";
      os << "```mermaid\ngraph LR\n";
      // Aggregate edges across all topics in this namespace.
      std::set<std::pair<std::string, std::string>> edges;
      for (const auto& t : topics)
      {
        const std::string this_ns = t.ns.empty() ? "(root)" : t.ns;
        if (this_ns != kv.first) continue;
        for (const auto& ekv : t.edges) edges.insert(ekv.first);
      }
      auto sanitize = [](const std::string& s)
      {
        std::string r;
        r.reserve(s.size());
        for (char c : s) r.push_back(std::isalnum(static_cast<unsigned char>(c)) ? c : '_');
        if (r.empty() || std::isdigit(static_cast<unsigned char>(r[0]))) r.insert(r.begin(), 'f');
        return r;
      };
      for (const auto& e : edges)
      {
        os << "  " << sanitize(e.first) << "[\"" << e.first << "\"] --> " << sanitize(e.second)
           << "[\"" << e.second << "\"]\n";
      }
      os << "```\n\n";
    }
  }
}

}  // namespace

int main(int argc, char** argv)
{
  if (argc < 2)
  {
    std::cerr << "Usage: tf_bag_analysis <bag_path> [--md <output.md>]\n";
    return 1;
  }
  const std::string bag_path = argv[1];
  std::string       md_out;
  for (int i = 2; i < argc; ++i)
  {
    const std::string a = argv[i];
    if (a == "--md" && i + 1 < argc)
    {
      md_out = argv[++i];
    }
  }

  // Pick storage_id based on extension (or let rosbag2 auto-detect via "").
  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path;
  const auto ext      = std::filesystem::path(bag_path).extension().string();
  if (ext == ".mcap")
    storage_options.storage_id = "mcap";
  else if (ext == ".db3")
    storage_options.storage_id = "sqlite3";
  // else: leave empty — rosbag2 will read metadata.yaml from the dir.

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

  // Map topic name -> TopicStats (only for TFMessage topics).
  std::map<std::string, TopicStats> topic_map;
  for (const auto& ti : reader.get_all_topics_and_types())
  {
    if (ti.type != "tf2_msgs/msg/TFMessage") continue;
    auto [ns, kind] = parse_tf_topic(ti.name);
    if (kind.empty())
    {
      // Non-standard name but TFMessage type: still include, kind="other".
      kind = "other";
    }
    TopicStats ts;
    ts.topic = ti.name;
    ts.type  = ti.type;
    ts.ns    = ns;
    ts.kind  = kind;
    topic_map.emplace(ti.name, std::move(ts));
  }
  if (topic_map.empty())
  {
    std::cerr << "No tf2_msgs/msg/TFMessage topics found in bag.\n";
    return 3;
  }

  rclcpp::Serialization<tf2_msgs::msg::TFMessage> serde;

  int64_t bag_t0 = 0, bag_t1 = 0;
  bool    bag_t_init = false;
  while (reader.has_next())
  {
    auto bag_msg = reader.read_next();
    auto it      = topic_map.find(bag_msg->topic_name);
    if (it == topic_map.end()) continue;
    auto& ts = it->second;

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

    const int64_t t = bagMessageRecvTimestampNs(*bag_msg);
    if (!bag_t_init)
    {
      bag_t0 = bag_t1 = t;
      bag_t_init      = true;
    }
    bag_t0 = std::min(bag_t0, t);
    bag_t1 = std::max(bag_t1, t);

    if (ts.msg_count == 0) ts.t_first_ns = t;
    ts.t_last_ns = t;
    ++ts.msg_count;
    ts.transform_count += tf_msg.transforms.size();
    for (const auto& tr : tf_msg.transforms)
    {
      ts.frames.insert(tr.header.frame_id);
      ts.frames.insert(tr.child_frame_id);
      auto& es = ts.edges[{tr.header.frame_id, tr.child_frame_id}];
      if (es.count == 0) es.t_first_ns = t;
      es.t_last_ns = t;
      ++es.count;
    }
  }

  std::vector<TopicStats> topics;
  topics.reserve(topic_map.size());
  for (auto& kv : topic_map) topics.push_back(std::move(kv.second));
  std::sort(
      topics.begin(), topics.end(),
      [](const TopicStats& a, const TopicStats& b) { return a.topic < b.topic; });

  // Terminal summary (plain).
  render(std::cout, topics, bag_t0, bag_t1, /*markdown=*/false);

  // Optional markdown file.
  if (!md_out.empty())
  {
    std::ofstream ofs(md_out);
    if (!ofs)
    {
      std::cerr << "Cannot write markdown to '" << md_out << "'\n";
      return 4;
    }
    render(ofs, topics, bag_t0, bag_t1, /*markdown=*/true);
    std::cerr << "Wrote markdown report: " << md_out << "\n";
  }

  return 0;
}
