/*
 * Copyright (c) 2014, ATR, Atsushi Watanabe
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

// ROS 2 port of the ROS 1 node. The VSSP protocol layer (include/vssp.h) is unchanged.
#include <boost/bind.hpp>
#include <boost/asio.hpp>

#include <algorithm>
#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <vssp.h>

class Hokuyo3dNode : public rclcpp::Node
{
public:
  Hokuyo3dNode()
    : rclcpp::Node("hokuyo3d")
    , timer_(driver_.getIoService())
  {
    horizontal_interlace_ = declare_parameter<int>("horizontal_interlace", 4);
    vertical_interlace_ = declare_parameter<int>("vertical_interlace", 1);
    ip_ = declare_parameter<std::string>("ip", "192.168.0.10");
    port_ = declare_parameter<int>("port", 10940);
    frame_id_ = declare_parameter<std::string>("frame_id", "hokuyo3d");
    imu_frame_id_ = declare_parameter<std::string>("imu_frame_id", frame_id_ + "_imu");
    mag_frame_id_ = declare_parameter<std::string>("mag_frame_id", frame_id_ + "_mag");
    range_min_ = declare_parameter<double>("range_min", 0.0);
    // "keep" leaves the sensor setting untouched; "true"/"false" change it.
    auto_reset_ = declare_parameter<std::string>("auto_reset", "keep");
    allow_jump_back_ = declare_parameter<bool>("allow_jump_back", false);
    const auto output_cycle = declare_parameter<std::string>("output_cycle", "field");

    if (output_cycle == "frame")
      cycle_ = CYCLE_FRAME;
    else if (output_cycle == "field")
      cycle_ = CYCLE_FIELD;
    else if (output_cycle == "line")
      cycle_ = CYCLE_LINE;
    else
      throw std::invalid_argument("Unknown output_cycle value " + output_cycle);

    cloud_.height = 1;
    cloud_.is_bigendian = false;
    cloud_.is_dense = false;
    sensor_msgs::PointCloud2Modifier modifier(cloud_);
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::msg::PointField::FLOAT32,
                                  "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);

    pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/points", rclcpp::QoS(5));
    pub_imu_ = create_publisher<sensor_msgs::msg::Imu>("~/imu", rclcpp::QoS(5));
    pub_mag_ = create_publisher<sensor_msgs::msg::MagneticField>("~/mag", rclcpp::QoS(5));

    driver_.setTimeout(2.0);
    RCLCPP_INFO(get_logger(), "Connecting to %s:%d", ip_.c_str(), port_);
    driver_.registerCallback(boost::bind(&Hokuyo3dNode::cbPoint, this, boost::placeholders::_1,
                                         boost::placeholders::_2, boost::placeholders::_3, boost::placeholders::_4,
                                         boost::placeholders::_5, boost::placeholders::_6));
    driver_.registerAuxCallback(boost::bind(&Hokuyo3dNode::cbAux, this, boost::placeholders::_1,
                                            boost::placeholders::_2, boost::placeholders::_3,
                                            boost::placeholders::_4));
    driver_.registerPingCallback(boost::bind(&Hokuyo3dNode::cbPing, this, boost::placeholders::_1,
                                             boost::placeholders::_2));
    driver_.registerErrorCallback(boost::bind(&Hokuyo3dNode::cbError, this, boost::placeholders::_1,
                                              boost::placeholders::_2, boost::placeholders::_3));

    driver_.connect(ip_.c_str(), port_, boost::bind(&Hokuyo3dNode::cbConnect, this, boost::placeholders::_1));
  }

  // Runs the sensor communication until the connection drops or ROS is asked to shut down.
  // Returns true when it ended because of a shutdown request.
  bool run()
  {
    scheduleShutdownCheck();
    driver_.spin();
    timer_.cancel();
    return stopping_;
  }

private:
  // Same sensor timestamp base as the ROS 1 node; the epoch value zero means "not synchronised yet".
  bool synchronised() const
  {
    return timestamp_base_.nanoseconds() != 0;
  }

  rclcpp::Time sensorTime(const double ms) const
  {
    return timestamp_base_ + rclcpp::Duration::from_seconds(ms * 0.001);
  }

  // Ctrl-C / SIGTERM: ask the sensor to stop streaming and give the commands time to leave
  // before stopping the io_service (once stopped, nothing else would be sent).
  void scheduleShutdownCheck()
  {
    timer_.expires_from_now(boost::posix_time::milliseconds(100));
    timer_.async_wait([this](const boost::system::error_code& error) {
      if (error)
      {
        // The driver shares no handler with this timer, so only run() cancels it.
        return;
      }
      if (stopping_)
      {
        driver_.stop();
        return;
      }
      if (!rclcpp::ok())
      {
        stopping_ = true;
        driver_.requestAuxData(false);
        driver_.requestData(true, false);
        driver_.requestData(false, false);
        timer_.expires_from_now(boost::posix_time::milliseconds(300));
        timer_.async_wait([this](const boost::system::error_code&) { driver_.stop(); });
        return;
      }
      scheduleShutdownCheck();
    });
  }

  void cbPoint(
      const vssp::Header& /*header*/,
      const vssp::RangeHeader& range_header,
      const vssp::RangeIndex& range_index,
      const boost::shared_array<uint16_t>& index,
      const boost::shared_array<vssp::XYZI>& points,
      const boost::posix_time::ptime& /*time_read*/)
  {
    if (!synchronised() || stopping_ || !rclcpp::ok())
      return;
    if (cloud_.data.empty())
    {
      // Start packing a new PointCloud2 message
      cloud_.header.frame_id = frame_id_;
      cloud_.header.stamp = sensorTime(range_header.line_head_timestamp_ms);
      cloud_.row_step = 0;
      cloud_.width = 0;
    }
    cloud_.data.resize((cloud_.width + index[range_index.nspots]) * cloud_.point_step);
    float* data = reinterpret_cast<float*>(cloud_.data.data());
    data += cloud_.width * cloud_.point_step / sizeof(float);
    for (int i = 0; i < index[range_index.nspots]; i++)
    {
      if (points[i].r < range_min_)
        continue;
      *(data++) = points[i].x;
      *(data++) = points[i].y;
      *(data++) = points[i].z;
      *(data++) = points[i].i;
      cloud_.width++;
    }
    cloud_.row_step = cloud_.width * cloud_.point_step;

    if ((cycle_ == CYCLE_FIELD && (range_header.field != field_ || range_header.frame != frame_)) ||
        (cycle_ == CYCLE_FRAME && (range_header.frame != frame_)) || (cycle_ == CYCLE_LINE))
    {
      cloud_.data.resize(cloud_.width * cloud_.point_step);
      const rclcpp::Time stamp(cloud_.header.stamp, RCL_SYSTEM_TIME);
      if (stamp < cloud_stamp_last_ && !allow_jump_back_)
        RCLCPP_INFO(get_logger(), "Dropping timestamp jump backed cloud");
      else
        pub_cloud_->publish(cloud_);
      cloud_stamp_last_ = stamp;
      cloud_.data.clear();
      if (range_header.frame != frame_)
        ping();
      frame_ = range_header.frame;
      field_ = range_header.field;
    }
  }

  void cbError(const vssp::Header& /*header*/, const std::string& message,
               const boost::posix_time::ptime& /*time_read*/)
  {
    RCLCPP_ERROR(get_logger(), "Sensor: %s", message.c_str());
  }

  void cbPing(const vssp::Header& header, const boost::posix_time::ptime& time_read)
  {
    const rclcpp::Time now = fromBoost(time_read);
    const rclcpp::Duration delay = rclcpp::Duration::from_seconds(
        ((now - time_ping_).seconds() - (header.send_time_ms - header.received_time_ms) * 0.001) * 0.5);
    const rclcpp::Time base =
        time_ping_ + delay - rclcpp::Duration::from_seconds(header.received_time_ms * 0.001);

    timestamp_base_buffer_.push_back(base.nanoseconds());
    if (timestamp_base_buffer_.size() > 5)
      timestamp_base_buffer_.pop_front();

    auto sorted = timestamp_base_buffer_;
    std::sort(sorted.begin(), sorted.end());
    const int64_t median = sorted[sorted.size() / 2];

    if (!synchronised())
      timestamp_base_ = rclcpp::Time(median, RCL_SYSTEM_TIME);
    else
      timestamp_base_ = rclcpp::Time(
          timestamp_base_.nanoseconds() + (median - timestamp_base_.nanoseconds()) / 10, RCL_SYSTEM_TIME);
  }

  void cbAux(const vssp::Header& /*header*/, const vssp::AuxHeader& aux_header,
             const boost::shared_array<vssp::Aux>& auxs, const boost::posix_time::ptime& /*time_read*/)
  {
    if (!synchronised() || stopping_ || !rclcpp::ok())
      return;
    const rclcpp::Time first = sensorTime(aux_header.timestamp_ms);
    const rclcpp::Duration step = rclcpp::Duration::from_seconds(aux_header.data_ms * 0.001);

    if ((aux_header.data_bitfield & (vssp::AX_MASK_ANGVEL | vssp::AX_MASK_LINACC)) ==
        (vssp::AX_MASK_ANGVEL | vssp::AX_MASK_LINACC))
    {
      sensor_msgs::msg::Imu imu;
      imu.header.frame_id = imu_frame_id_;
      imu.orientation_covariance[0] = -1.0;
      rclcpp::Time stamp = first;
      for (int i = 0; i < aux_header.data_count; i++, stamp += step)
      {
        imu.header.stamp = stamp;
        imu.angular_velocity.x = auxs[i].ang_vel.x;
        imu.angular_velocity.y = auxs[i].ang_vel.y;
        imu.angular_velocity.z = auxs[i].ang_vel.z;
        imu.linear_acceleration.x = auxs[i].lin_acc.x;
        imu.linear_acceleration.y = auxs[i].lin_acc.y;
        imu.linear_acceleration.z = auxs[i].lin_acc.z;
        if (stamp < imu_stamp_last_ && !allow_jump_back_)
          RCLCPP_INFO(get_logger(), "Dropping timestamp jump backed imu");
        else
          pub_imu_->publish(imu);
        imu_stamp_last_ = stamp;
      }
    }
    if ((aux_header.data_bitfield & vssp::AX_MASK_MAG) == vssp::AX_MASK_MAG)
    {
      sensor_msgs::msg::MagneticField mag;
      mag.header.frame_id = mag_frame_id_;
      rclcpp::Time stamp = first;
      for (int i = 0; i < aux_header.data_count; i++, stamp += step)
      {
        mag.header.stamp = stamp;
        mag.magnetic_field.x = auxs[i].mag.x;
        mag.magnetic_field.y = auxs[i].mag.y;
        mag.magnetic_field.z = auxs[i].mag.z;
        if (stamp < mag_stamp_last_ && !allow_jump_back_)
          RCLCPP_INFO(get_logger(), "Dropping timestamp jump backed mag");
        else
          pub_mag_->publish(mag);
        mag_stamp_last_ = stamp;
      }
    }
  }

  void cbConnect(bool success)
  {
    if (!success)
    {
      RCLCPP_ERROR(get_logger(), "Connection failed");
      return;
    }
    RCLCPP_INFO(get_logger(), "Connection established");
    ping();
    if (auto_reset_ == "true" || auto_reset_ == "false")
      driver_.setAutoReset(auto_reset_ == "true");
    driver_.setHorizontalInterlace(horizontal_interlace_);
    driver_.requestHorizontalTable();
    // The YVT-X002 (VSSP 1.1) rejects SET:_itv ("Command parameter is mismatch"), so only send
    // it when vertical interlace is actually requested.
    if (vertical_interlace_ > 1)
      driver_.setVerticalInterlace(vertical_interlace_);
    driver_.requestVerticalTable(vertical_interlace_);
    driver_.requestData(true, true);
    driver_.requestAuxData();
    driver_.receivePackets();
    RCLCPP_INFO(get_logger(), "Communication started");
  }

  void ping()
  {
    driver_.requestPing();
    time_ping_ = fromBoost(boost::posix_time::microsec_clock::universal_time());
  }

  static rclcpp::Time fromBoost(const boost::posix_time::ptime& time)
  {
    static const boost::posix_time::ptime epoch(boost::gregorian::date(1970, 1, 1));
    return rclcpp::Time((time - epoch).total_microseconds() * 1000, RCL_SYSTEM_TIME);
  }

  enum PublishCycle
  {
    CYCLE_FIELD,
    CYCLE_FRAME,
    CYCLE_LINE
  };

  vssp::VsspDriver driver_;
  boost::asio::deadline_timer timer_;
  bool stopping_ = false;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr pub_mag_;
  sensor_msgs::msg::PointCloud2 cloud_;

  rclcpp::Time time_ping_{0, 0, RCL_SYSTEM_TIME};
  rclcpp::Time timestamp_base_{0, 0, RCL_SYSTEM_TIME};
  std::deque<int64_t> timestamp_base_buffer_;
  rclcpp::Time imu_stamp_last_{0, 0, RCL_SYSTEM_TIME};
  rclcpp::Time mag_stamp_last_{0, 0, RCL_SYSTEM_TIME};
  rclcpp::Time cloud_stamp_last_{0, 0, RCL_SYSTEM_TIME};

  int field_ = 0;
  int frame_ = 0;
  PublishCycle cycle_;
  std::string ip_;
  int port_;
  int horizontal_interlace_;
  int vertical_interlace_;
  double range_min_;
  std::string frame_id_;
  std::string imu_frame_id_;
  std::string mag_frame_id_;
  std::string auto_reset_;
  bool allow_jump_back_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Hokuyo3dNode>();

  // Parameter and graph services live in their own thread; sensor I/O runs in this one.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread ros_thread([&executor]() { executor.spin(); });

  const bool requested = node->run();
  if (!requested)
    RCLCPP_ERROR(node->get_logger(), "Connection to the sensor closed or timed out");

  executor.cancel();
  ros_thread.join();
  rclcpp::shutdown();
  return requested ? 0 : 1;
}
