#include "cepton_publisher.h"

#include <arpa/inet.h>
#include <cepton_sdk3.h>
#include <math.h>
#include <netinet/in.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <iostream>
#include <limits>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"

using PointCloud2 = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;
using namespace std::chrono_literals;
using namespace std;
namespace cepton_ros
{

inline void check_sdk_error(int re, const char* msg)
{
  if (re != CEPTON_SUCCESS) {
    cout << "Error: " << re << " " << string(msg) << endl;
  }
}

const float SDK_UNIT_TO_METERS = 1.0 / 65536.0;

inline double degrees_to_radians(double t) { return t * M_PI / 180.0; }

/**
 * Parse a network source string in the format "ip:port" or "ip:port:multicast"
 * @param source_str The source string to parse
 * @param ip Output parameter for IP address (empty string for nullptr/0.0.0.0)
 * @param port Output parameter for port number
 * @param multicast_group Output parameter for multicast group (empty string for
 * nullptr)
 * @return true if parsing succeeded, false otherwise
 */
bool parse_network_source(
  const string& source_str, string& ip, uint16_t& port, string& multicast_group)
{
  // Split by ':' delimiter
  size_t first_colon = source_str.find(':');
  if (first_colon == string::npos) {
    return false;
  }

  ip = source_str.substr(0, first_colon);
  size_t second_colon = source_str.find(':', first_colon + 1);

  string port_str;
  if (second_colon != string::npos) {
    // Format: ip:port:multicast
    port_str = source_str.substr(first_colon + 1, second_colon - first_colon - 1);
    multicast_group = source_str.substr(second_colon + 1);
  } else {
    // Format: ip:port
    port_str = source_str.substr(first_colon + 1);
    multicast_group = "";
  }

  // Parse port
  try {
    int port_int = stoi(port_str);
    if (port_int < 0 || port_int > 65535) {
      return false;
    }
    port = static_cast<uint16_t>(port_int);
  } catch (...) {
    return false;
  }

  return true;
}

/**
 * SDK callback for point data
 */
void on_ex_frame(
  CeptonSensorHandle handle, int64_t start_timestamp, size_t n_points,
  const struct CeptonPointEx* points, void* user_data)
{
  auto* node = reinterpret_cast<CeptonPublisher*>(user_data);
  node->publish_points(handle, start_timestamp, n_points, points);
}

/**
 * SDK callback for info data
 */
void on_info(CeptonSensorHandle handle, const struct CeptonSensor* info, void* user_data)
{
  auto* node = reinterpret_cast<CeptonPublisher*>(user_data);
  node->publish_info(handle, info);
}

void CeptonPublisher::publish_info(CeptonSensorHandle handle, const struct CeptonSensor* info)
{
  // Update the sensor status
  {
    lock_guard<mutex> lock(status_lock_);
    handle_to_serial_number_[handle] = info->serial_number;
#ifdef WITH_PTP
    if (info->time_sync_offset != 0) {
      time_sync_offsets_.emplace(handle, info->time_sync_offset);
    }
#endif
  }

  auto msg = cepton_messages::msg::CeptonSensorInfo();
  msg.serial_number = info->serial_number;
  msg.handle = handle;
  msg.model_name = reinterpret_cast<char const*>(info->model_name);
  msg.model = info->model;
  msg.part_number = info->part_number;
  msg.firmware_version = info->firmware_version;
  msg.power_up_timestamp = info->power_up_timestamp;
  msg.time_sync_offset = info->time_sync_offset;
  msg.time_sync_drift = info->time_sync_drift;
  msg.return_count = info->return_count;
  msg.channel_count = info->channel_count;
  msg.status_flags = info->status_flags;
  msg.temperature = info->temperature;
  msg.fault_summary = info->fault_summary;
  copy(begin(info->fault_entries), end(info->fault_entries), msg.fault_entries.begin());

  // Make sure this serial number has the needed publishers
  if (use_sn_for_pcl2_)
    ensure_pcl2_publisher(
      handle, "serial_" + to_string(info->serial_number), serial_points_publisher);

  // Publish info on the unified topic
  info_publisher->publish(msg);

  // Publish info on the per-sensor info topics.
  // Publish on the sensor-specific topic
  ensure_info_publisher(handle, "info_handle_" + to_string(handle), handle_to_info_publisher);
  handle_to_info_publisher[handle]->publish(msg);
}

void CeptonPublisher::publish_points(
  CeptonSensorHandle handle, int64_t start_timestamp, size_t n_points, const CeptonPointEx* points)
{
#ifdef WITH_PTP
  int64_t offset_us = 0;
#endif
  // Update the sensor status (time when the last points are received).
  // This is used for monitoring sensor timeout.
  {
    lock_guard<mutex> lock(status_lock_);
    last_points_time_[handle] = chrono::system_clock::now();

#ifdef WITH_PTP
    auto it = time_sync_offsets_.find(handle);
    if (it != time_sync_offsets_.end()) {
      offset_us = it->second;
    }
#endif
  }
#ifdef WITH_PTP
  start_timestamp += offset_us;
#endif

  // Store buffers for PointCloud2 point clouds (output)
  static unordered_map<CeptonSensorHandle, PointCloud2> clouds;
  static unordered_map<CeptonSensorHandle, uint8_t> frame_counter;
  static unordered_map<CeptonSensorHandle, size_t> aggregated_point_count;

  // Make sure the buffer is ready to be written (publish not in progress).
  // The publish task reads the buffers in place, so this wait must stay before
  // any write to them.
  if (pub_fut_.valid()) pub_fut_.wait();

  // Write the cloud into our buffer for publishing.
  // This is okay to write here, because publish_points gets called from a
  // single SDK thread so we don't need to lock a buffer, we just need to make
  // sure that the cloud is not currently being published.

  // Create a buffer and frame counter for this sensor's points, if needed
  if (clouds.find(handle) == clouds.end()) clouds[handle] = PointCloud2();
  if (frame_counter.find(handle) == frame_counter.end()) frame_counter[handle] = 0;
  if (aggregated_point_count.find(handle) == aggregated_point_count.end())
    aggregated_point_count[handle] = 0;

  // In a four-entry map microbenchmark (-O3, 18 accesses), repeated lookups took
  // 38.2 ns versus 2.4 ns when reusing a reference.
  auto& cloud = clouds[handle];

  sensor_msgs::PointCloud2Modifier cloud_modifier(cloud);

  int n_fields = 4;
#ifdef WITH_TS
  n_fields += 2;
#endif
#ifdef WITH_FRAME_OFFSET
  n_fields += 1;
#endif
#ifdef WITH_CH
  n_fields += 1;
#endif
#ifdef WITH_F
  n_fields += 1;
#endif
#ifdef WITH_POLAR
  n_fields += 3;
#endif

  if (frame_counter[handle] == 0) {
    aggregated_point_count[handle] = 0;
    // Clear the previous aggregation before starting a new one.
    cloud_modifier.clear();

    cloud.header.stamp.sec = start_timestamp / 1'000'000;
    // nanosec is the timestamp portion that is truncated from the sec.
    // portion.
    cloud.header.stamp.nanosec = (start_timestamp % 1'000'000) * 1'000;
    cloud.header.frame_id = "cepton3";

    cloud_modifier.setPointCloud2Fields(
      n_fields,
      // clang-format off
                "x", 1, PointField::FLOAT32,
                "y", 1, PointField::FLOAT32,
                "z", 1, PointField::FLOAT32,
                "intensity", 1, PointField::FLOAT32
                #ifdef WITH_TS
                ,
                "timestamp_s", 1, PointField::INT32,
                "timestamp_us", 1, PointField::INT32
                #endif
                #ifdef WITH_FRAME_OFFSET
                ,
                "relative_time_us", 1, PointField::UINT32
                #endif
                #ifdef WITH_CH
                ,
                "channel_id", 1, PointField::UINT16
                #endif
                #ifdef WITH_F
                ,
                "flags", 1, PointField::UINT16
                #endif
                #ifdef WITH_POLAR
                ,
                "azimuth", 1, PointField::FLOAT32,
                "elevation", 1, PointField::FLOAT32,
                "range", 1, PointField::FLOAT32
                #endif
      // clang-format on
    );

    cloud_modifier.reserve(n_points * aggregation_frame_count_);
    cloud_modifier.resize(n_points);
  } else {
    cloud_modifier.resize(aggregated_point_count[handle] + n_points);
  }

  // Populate the cloud fields
  // Each iterator is optional, and depends on whether the field was added
  // to the cloud.
  auto x_iter = sensor_msgs::PointCloud2Iterator<float>(cloud, "x");
  auto y_iter = sensor_msgs::PointCloud2Iterator<float>(cloud, "y");
  auto z_iter = sensor_msgs::PointCloud2Iterator<float>(cloud, "z");
  auto intensity_iter = sensor_msgs::PointCloud2Iterator<float>(cloud, "intensity");

#ifdef WITH_TS
  auto timestamp_sec_iter = sensor_msgs::PointCloud2Iterator<int32_t>(cloud, "timestamp_s");
  auto timestamp_usec_iter = sensor_msgs::PointCloud2Iterator<int32_t>(cloud, "timestamp_us");
#endif
#ifdef WITH_FRAME_OFFSET
  auto frame_offset_usec_iter =
    sensor_msgs::PointCloud2Iterator<uint32_t>(cloud, "relative_time_us");
#endif
#ifdef WITH_CH
  auto channel_id_iter = sensor_msgs::PointCloud2Iterator<uint16_t>(cloud, "channel_id");
#endif
#ifdef WITH_F
  auto flag_iter = sensor_msgs::PointCloud2Iterator<uint16_t>(cloud, "flags");
#endif

#ifdef WITH_POLAR
  auto azim_iter = sensor_msgs::PointCloud2Iterator<float>(cloud, "azimuth");
  auto elev_iter = sensor_msgs::PointCloud2Iterator<float>(cloud, "elevation");
  auto dist_iter = sensor_msgs::PointCloud2Iterator<float>(cloud, "range");
#endif

  // The maximum value of size_t is 4294967295 or 18446744073709551615,
  // and the maximum value of int is 2147483647,
  // so if aggregated_point_count exceeds the maximum value of int,
  // things might go wrong, but it should probably be fine.
  int const iterator_offset = static_cast<int>(aggregated_point_count[handle]);

  x_iter += iterator_offset;
  y_iter += iterator_offset;
  z_iter += iterator_offset;
  intensity_iter += iterator_offset;

#ifdef WITH_TS
  timestamp_sec_iter += iterator_offset;
  timestamp_usec_iter += iterator_offset;
#endif
#ifdef WITH_FRAME_OFFSET
  frame_offset_usec_iter += iterator_offset;
#endif
#ifdef WITH_CH
  channel_id_iter += iterator_offset;
#endif
#ifdef WITH_F
  flag_iter += iterator_offset;
#endif

#ifdef WITH_POLAR
  azim_iter += iterator_offset;
  elev_iter += iterator_offset;
  dist_iter += iterator_offset;
#endif

  auto const min_distance_squared = min_distance_ * min_distance_;
  auto const max_distance_squared = max_distance_ * max_distance_;

  // Each callback starts from its own start_timestamp, so frame aggregation
  // does not require keeping timestamp across calls.
#ifdef WITH_TS
  auto timestamp = start_timestamp;
#endif
#ifdef WITH_FRAME_OFFSET
  const int64_t ros_header_timestamp_us =
    static_cast<int64_t>(cloud.header.stamp.sec) * 1'000'000 + cloud.header.stamp.nanosec / 1'000;
  uint32_t frame_offset_us = static_cast<uint32_t>(start_timestamp - ros_header_timestamp_us);
#endif

  size_t skipped = 0;

  for (unsigned i = 0; i < n_points; i++) {
#ifdef WITH_TS
    // Keep timestamp progression aligned with the original point order, even
    // when later filters drop this point.
    // Skip the first point's delta; its timestamp is already start_timestamp.
    if (i != 0) {
      timestamp += points[i].relative_timestamp;
    }
#endif
#ifdef WITH_FRAME_OFFSET
    if (i != 0) {
      frame_offset_us += points[i].relative_timestamp;
    }
#endif

    // If point has flags that should not be included (specified by the
    // include_flag), continue
    if ((~(include_flag_) & (points[i].flags)) != 0) {
      ++skipped;
      continue;
    }

    float x = points[i].x * SDK_UNIT_TO_METERS;
    float y = points[i].y * SDK_UNIT_TO_METERS;
    float z = points[i].z * SDK_UNIT_TO_METERS;

    // Convert cepton coordinates to ROS coordinates
    {
      auto tx = y;
      auto ty = -x;
      auto tz = z;
      x = tx;
      y = ty;
      z = tz;
    }

    const float distance_squared = x * x + y * y + z * z;

    // Filter out points that are labelled ambient but have invalid
    // distance until point flag definitions are finalized (> 500m for
    // now)
    // if (distance_squared >= 500 * 500) {
    //   ++skipped;
    //   continue;
    // }

    const float image_x = y / x;  // horizontal tangent
    const float image_z = z / x;  // vertical tangent

    // Filter if the point is outside of the FOV
    if (
      image_x < min_image_x_ || image_x > max_image_x_ || image_z < min_image_z_ ||
      image_z > max_image_z_ || distance_squared < min_distance_squared ||
      distance_squared > max_distance_squared) {
      ++skipped;
      continue;
    }

    // x value
    *x_iter = x;
    ++x_iter;

    // y value
    *y_iter = y;
    ++y_iter;

    // z value
    *z_iter = z;
    ++z_iter;

    // intensity
    *intensity_iter = points[i].reflectivity * 0.01;
    ++intensity_iter;

#ifdef WITH_TS
    // timestamp - seconds
    *timestamp_sec_iter = timestamp / (int64_t)1e6;
    ++timestamp_sec_iter;

    // timestamp - microseconds
    *timestamp_usec_iter = timestamp % (int64_t)1e6;
    ++timestamp_usec_iter;
#endif
#ifdef WITH_FRAME_OFFSET
    *frame_offset_usec_iter = frame_offset_us;
    ++frame_offset_usec_iter;
#endif
#ifdef WITH_CH
    // channel id
    *channel_id_iter = points[i].channel_id;
    ++channel_id_iter;
#endif
#ifdef WITH_F
    // flags
    *flag_iter = points[i].flags;
    ++flag_iter;
#endif

#ifdef WITH_POLAR
    const double azimuth_rad = atan(image_x);
    const double elevation_rad = atan2(image_z, sqrt(image_x * image_x + 1));

    // If this point is a no-return, set the distance to 0
    bool const is_valid_return = (points[i].flags & CEPTON_POINT_NO_RETURN) == 0;
    float range_meas = is_valid_return ? sqrt(x * x + y * y + z * z) : 0.0;

    // azimuth
    *azim_iter = azimuth_rad;
    ++azim_iter;

    // elevation
    *elev_iter = elevation_rad;
    ++elev_iter;

    // distance
    *dist_iter = range_meas;
    ++dist_iter;
#endif
  }
  aggregated_point_count[handle] += n_points - skipped;
  ++frame_counter[handle];
  if (frame_counter[handle] < aggregation_frame_count_) return;
  frame_counter[handle] = 0;
  cloud_modifier.resize(aggregated_point_count[handle]);

  // Set the final dimension of the cloud
  cloud.width = aggregated_point_count[handle];
  cloud.height = 1;

  // Publish. Creating the publish future means we can no longer write buffers
  // until the publish completes.
  // The task reads the buffer in place instead of copying it (~26 MB per frame
  // for an X120Ultra). This relies on the wait on pub_fut_ above: the next call
  // waits for this publish to finish before it writes to any buffer.
  {
    const PointCloud2* out = &cloud;
    pub_fut_ = std::async(std::launch::async, [this, handle, out]() {
      // Publish points
      points_publisher->publish(*out);

      // Publish by handle - create publisher if needed
      if (use_handle_for_pcl2_) {
        ensure_pcl2_publisher(handle, "handle_" + to_string(handle), handle_points_publisher);
        handle_points_publisher[handle]->publish(*out);
      }

      // If info packet is received to link handle to serial number, publish
      // by serial number
      if (serial_points_publisher.count(handle) && use_sn_for_pcl2_)
        serial_points_publisher[handle]->publish(*out);
    });
  }
}

/// @brief Create a pcl2 publisher and store in the provided map, if not
/// already existing
/// @param topic
/// @param m
void CeptonPublisher::ensure_pcl2_publisher(
  CeptonSensorHandle handle, string const& topic, PointPublisherMap& m)
{
  if (!m.count(handle)) {
    RCLCPP_INFO(this->get_logger(), "Create point cloud publisher for %lu", handle);
    m[handle] = create_publisher<PointCloud2>(topic, 50);
  }
}

void CeptonPublisher::ensure_info_publisher(
  CeptonSensorHandle handle, string const& topic, InfoPublisherMap& m)
{
  if (!m.count(handle)) {
    RCLCPP_INFO(this->get_logger(), "Create info publisher");
    m[handle] = create_publisher<cepton_messages::msg::CeptonSensorInfo>(topic, 10);
  }
}

CeptonPublisher::CeptonPublisher() : Node("cepton_publisher")
{
  declare_parameter("capture_file", "");
  declare_parameter("capture_loop", false);
  declare_parameter("sensor_network_sources", std::vector<std::string>{"0.0.0.0:8808"});

  // Describe how to output point clouds (per-sensor topics).
  // Can be per-handle, per-serialnum, or both
  declare_parameter("pcl2_output_type",
                    "BOTH");  // "NONE" or "IP" or "SN" or "BOTH"

  declare_parameter("include_saturated_points", true);
  declare_parameter("include_second_return_points", false);
  declare_parameter("include_invalid_points", true);
  declare_parameter("include_noise_points", true);
  declare_parameter("include_blocked_points", true);
  declare_parameter("include_retro_points", true);
  declare_parameter("include_retro_weak_points", true);
  declare_parameter("include_ambient_points", false);
  declare_parameter("min_altitude", -90.);
  declare_parameter("max_altitude", 90.);
  declare_parameter("min_azimuth", -90.);
  declare_parameter("max_azimuth", 90.);
  declare_parameter("max_distance", numeric_limits<float>::max());
  declare_parameter("min_distance", 0.0);
  declare_parameter("expected_sensor_ips", vector<string>{});
  declare_parameter("aggregation_frame_count", 1);
  aggregation_frame_count_ =
    static_cast<uint8_t>(get_parameter("aggregation_frame_count").as_int());

  // Initialize sdk
  int ret = CeptonInitialize(CEPTON_API_VERSION, nullptr);
  check_sdk_error(ret, "CeptonInitialize");

  RCLCPP_INFO(this->get_logger(), "\n\n========== Version: %s ==========\n ", VERSION.c_str());

  RCLCPP_DEBUG(this->get_logger(), "========= Point Cloud Output Parameters =========");

  // Check whether to output pcl2 points
  rclcpp::Parameter pOutputPcl2 = get_parameter("pcl2_output_type");
  std::string pcl2_output_type = pOutputPcl2.as_string();
  if (pcl2_output_type == "NONE") {
    use_handle_for_pcl2_ = use_sn_for_pcl2_ = false;
    RCLCPP_DEBUG(this->get_logger(), "Not publishing PCL2 points!");
  } else {
    RCLCPP_DEBUG(this->get_logger(), "Publishing PCL2 points with: %s", pcl2_output_type.c_str());

    use_handle_for_pcl2_ = pcl2_output_type == "IP" || pcl2_output_type == "BOTH";
    RCLCPP_DEBUG(
      this->get_logger(), "\tPublishing PCL2 points with handle: %s",
      use_handle_for_pcl2_ ? "true" : "false");

    use_sn_for_pcl2_ = pcl2_output_type == "SN" || pcl2_output_type == "BOTH";
    RCLCPP_DEBUG(
      this->get_logger(), "\tPublishing PCL2 points with SN: %s",
      use_sn_for_pcl2_ ? "true" : "false");
    points_publisher = create_publisher<PointCloud2>("cepton_pcl2", 50);

    // Register callback
    ret = CeptonListenFramesEx(CEPTON_AGGREGATION_MODE_NATURAL, on_ex_frame, this);
    check_sdk_error(ret, "CeptonListenFramesEx");
  }
  RCLCPP_DEBUG(this->get_logger(), "=================================================");

  // ---------------------------------
  // Set up the sensor info publishing
  {
    // Create publisher
    RCLCPP_INFO(this->get_logger(), "Creating info publisher");
    info_publisher = create_publisher<cepton_messages::msg::CeptonSensorInfo>("cepton_info", 10);
    // Register callback
    ret = CeptonListenSensorInfo(on_info, this);
    check_sdk_error(ret, "CeptonListenSensorInfo");
  }

  // -----------------------------------
  // Set up the sensor status publishing
  {
    RCLCPP_INFO(this->get_logger(), "Creating status publisher");
    sensor_status_publisher =
      create_publisher<cepton_messages::msg::CeptonSensorStatus>("cepton_sensor_status", 5);

    // Start the status monitor
    sensor_status_thread = thread([&]() {
      while (!stopping_) {
        // Store the handle and serial number of each timed out sensor.
        // Use 0 if no serial number has been found.
        unordered_map<CeptonSensorHandle, uint32_t> timed_out_sensors;
        {
          lock_guard<mutex> lock(status_lock_);
          // Update status messages for each sensor
          auto now = chrono::system_clock::now();

          for (auto const& [handle, last_points_time] : last_points_time_) {
            if (now - last_points_time > SENSOR_POINTS_TIMEOUT) {
              timed_out_sensors[handle] =
                handle_to_serial_number_.count(handle) ? handle_to_serial_number_[handle] : 0;
            }
          }
        }
        for (auto const& [handle, serial_number] : timed_out_sensors) {
          auto msg = cepton_messages::msg::CeptonSensorStatus();
          msg.serial_number = serial_number;
          msg.handle = handle;
          msg.status = SENSOR_TIMED_OUT;
          sensor_status_publisher->publish(msg);
        }
        this_thread::sleep_for(chrono::seconds(1));
      }
    });
  }

  RCLCPP_DEBUG(this->get_logger(), "============= Point Flag Parameters =============");

  // Check whether to keep flagged points
  rclcpp::Parameter pKeepSaturated = get_parameter("include_saturated_points");
  include_flag_ |= (pKeepSaturated.as_bool() ? CEPTON_POINT_SATURATED : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Saturated points: %s",
    pKeepSaturated.as_bool() ? "true" : "false");
  // keep frame low_snr/parity/boundary as internal for now

  rclcpp::Parameter pKeepSecondReturn = get_parameter("include_second_return_points");
  include_flag_ |= (pKeepSecondReturn.as_bool() ? CEPTON_POINT_SECOND_RETURN : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Second Return points: %s",
    pKeepSecondReturn.as_bool() ? "true" : "false");

  rclcpp::Parameter pKeepInvalid = get_parameter("include_invalid_points");
  include_flag_ |= (pKeepInvalid.as_bool() ? CEPTON_POINT_NO_RETURN : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Invalid (No Return) points: %s",
    pKeepInvalid.as_bool() ? "true" : "false");

  rclcpp::Parameter pKeepNoise = get_parameter("include_noise_points");
  include_flag_ |= (pKeepNoise.as_bool() ? CEPTON_POINT_NOISE : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Noise points: %s", pKeepNoise.as_bool() ? "true" : "false");

  rclcpp::Parameter pKeepBlocked = get_parameter("include_blocked_points");
  include_flag_ |= (pKeepBlocked.as_bool() ? CEPTON_POINT_BLOCKED : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Blocked points: %s", pKeepBlocked.as_bool() ? "true" : "false");

  rclcpp::Parameter pKeepRetro = get_parameter("include_retro_points");
  include_flag_ |= (pKeepRetro.as_bool() ? CEPTON_POINT_RETRO : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Retro points: %s", pKeepRetro.as_bool() ? "true" : "false");

  rclcpp::Parameter pKeepRetroWeak = get_parameter("include_retro_weak_points");
  include_flag_ |= (pKeepRetroWeak.as_bool() ? CEPTON_POINT_RETRO_WEAK : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Retro Weak points: %s",
    pKeepRetroWeak.as_bool() ? "true" : "false");

  rclcpp::Parameter pKeepAmbient = get_parameter("include_ambient_points");
  include_flag_ |= (pKeepAmbient.as_bool() ? CEPTON_POINT_AMBIENT : 0);
  RCLCPP_DEBUG(
    this->get_logger(), "Including Ambient points: %s", pKeepAmbient.as_bool() ? "true" : "false");

  RCLCPP_DEBUG(this->get_logger(), "=================================================");

  uint32_t control_flags = 0;

  if (include_flag_ & CEPTON_POINT_AMBIENT) {
    control_flags |= CEPTON_SDK_CONTROL_FLAG_PARSE_AMBIENT;
  } else {
    control_flags |= CEPTON_SDK_CONTROL_FLAG_PARSE_TOF;
  }

  if (include_flag_ & CEPTON_POINT_SECOND_RETURN) {
    control_flags |= CEPTON_SDK_CONTROL_FLAG_RETURN_BOTH;
  } else {
    control_flags |= CEPTON_SDK_CONTROL_FLAG_RETURN_FIRST;
  }

  ret = CeptonSetSdkControlFlags(control_flags);
  check_sdk_error(ret, "CeptonSetSdkControlFlags");

  // Point filter settings
  min_altitude_ = get_parameter("min_altitude").as_double();
  max_altitude_ = get_parameter("max_altitude").as_double();
  min_azimuth_ = get_parameter("min_azimuth").as_double();
  max_azimuth_ = get_parameter("max_azimuth").as_double();

  // Clip so that we can safely take the tangent
  min_azimuth_ = max(-89.9, min_azimuth_);
  max_azimuth_ = min(89.9, max_azimuth_);
  min_altitude_ = max(-89.9, min_altitude_);
  max_altitude_ = min(89.9, max_altitude_);

  min_image_x_ = tan(degrees_to_radians(min_azimuth_));
  max_image_x_ = tan(degrees_to_radians(max_azimuth_));
  min_image_z_ = tan(degrees_to_radians(min_altitude_));
  max_image_z_ = tan(degrees_to_radians(max_altitude_));

  max_distance_ = get_parameter("max_distance").as_double();
  min_distance_ = get_parameter("min_distance").as_double();

  // Load a pcap for replay, or start networking for a live sensor
  rclcpp::Parameter captureFile = get_parameter("capture_file");
  if (!captureFile.as_string().empty()) {
    // If running replay, check for flags
    rclcpp::Parameter capturePlayLoop = get_parameter("capture_loop");
    int flag = 0;
    if (
      capturePlayLoop.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET &&
      capturePlayLoop.as_bool()) {
      flag |= CEPTON_REPLAY_FLAG_PLAY_LOOPED;
    }
    ret = CeptonReplayLoadPcap(captureFile.as_string().c_str(), flag, &replay_handle);
    check_sdk_error(ret, "CeptonReplayLoadPcap");
  } else {
    // Add networking sources for UDP data from specified network sources.
    // Format is "ip:port" or "ip:port:multicast_group"
    rclcpp::Parameter sources_param = get_parameter("sensor_network_sources");
    std::vector<std::string> sources = {"0.0.0.0:8808"};  // Default source
    if (sources_param.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
      sources = sources_param.as_string_array();
    }

    // Add a networking source for each configured source string
    for (const auto& source_str : sources) {
      std::string ip;
      uint16_t port;
      std::string multicast_group;

      if (!parse_network_source(source_str, ip, port, multicast_group)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to parse network source: %s", source_str.c_str());
        continue;
      }

      // Convert empty IP string or "0.0.0.0" to nullptr for SDK
      const char* ip_ptr = (ip.empty() || ip == "0.0.0.0") ? nullptr : ip.c_str();
      const char* multicast_ptr = multicast_group.empty() ? nullptr : multicast_group.c_str();

      RCLCPP_INFO(
        this->get_logger(), "Add networking source: ip=%s, port=%d, multicast=%s",
        ip_ptr ? ip_ptr : "0.0.0.0", port, multicast_ptr ? multicast_ptr : "none");

      ret = CeptonAddNetworkingSource(ip_ptr, port, multicast_ptr);
      if (ret != CEPTON_SUCCESS) {
        std::cout
          << "Source not added successfully, check that sensor is configured properly and running: "
          << source_str.c_str() << std::endl;
      }

      // Store for cleanup
      networking_sources_.push_back({ip, port, multicast_group});
    }
  }

  // Init the expected sensors
  auto p_expected_sensor_ips = get_parameter("expected_sensor_ips");

  // If expected IPs are set, then for each handle, set the last points time
  // to be the current time. The sensor will then time out if we don't get
  // points within the limit. By default, sensors would be discovered lazily.
  // This lets us raise an error message if an expected sensor was not connected
  // properly to the PC.
  if (p_expected_sensor_ips.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
    RCLCPP_DEBUG(this->get_logger(), "Set expected sensor IPs");
    auto expected_sensor_ips = p_expected_sensor_ips.as_string_array();
    for (auto const& expected_ip : expected_sensor_ips) {
      struct in_addr addr;
      inet_aton(expected_ip.c_str(), &addr);
      // handle is in big-endian. inet_aton returns little endian
      last_points_time_[ntohl(addr.s_addr)] = chrono::system_clock::now();
    }
  }
  RCLCPP_DEBUG(this->get_logger(), "Finished constructing");
}

CeptonPublisher::~CeptonPublisher()
{
  // Stop the status thread and wait for it to join
  stopping_ = true;
  if (sensor_status_thread.joinable()) sensor_status_thread.join();

  // Remove all networking sources
  for (const auto& source : networking_sources_) {
    const char* ip_ptr =
      (source.ip.empty() || source.ip == "0.0.0.0") ? nullptr : source.ip.c_str();
    const char* multicast_ptr =
      source.multicast_group.empty() ? nullptr : source.multicast_group.c_str();
    int ret = CeptonRemoveNetworkingSource(ip_ptr, source.port, multicast_ptr);
    check_sdk_error(ret, "CeptonRemoveNetworkingSource");
  }

  // Tear down the sdk
  CeptonDeinitialize();
}

}  // namespace cepton_ros
