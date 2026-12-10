// -*- mode: c++ -*-
/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2016, Ryohei Ueda.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the JSK Lab nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#include "opencv_apps/nodelet.h"

namespace opencv_apps
{
Nodelet::Nodelet(const std::string& node_name, const rclcpp::NodeOptions& options)
  : rclcpp::Node(node_name, options), ever_subscribed_(false), connection_status_(NOT_INITIALIZED)
{
  always_subscribe_ = declare_parameter("always_subscribe", false);
  verbose_connection_ = declare_parameter("verbose_connection", false);
  latch_ = declare_parameter("latch", false);
  reliable_subscription_ = declare_parameter(
      "reliable_subscription", false,
      paramDescriptor("Subscribe the input topics with the reliable QoS, which does not connect to best effort "
                      "publishers, instead of the sensor data (best effort) QoS, which may lose large messages, e.g. "
                      "images through a network. Read at the start"));
  // timer to warn when no connection in a few seconds
  timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {
    timer_->cancel();
    warnNeverSubscribedCallback();
  });
#ifdef ROS2
  input_check_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() { checkInputsCallback(); });
#endif
#ifdef OPENCV_APPS_POLL_CONNECTION
  // call connectionCallback() when the subscribed state does not match the subscribers, not on every poll (e.g. to
  // log verbose_connection only on a change)
  connection_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
    if (always_subscribe_)
    {
      return;
    }
    bool changed;
    {
      std::lock_guard<std::mutex> lock(connection_mutex_);
      if (connection_status_ == NOT_INITIALIZED)
      {
        return;
      }
      changed = (numSubscribers() > 0) != (connection_status_ == SUBSCRIBED);
    }
    if (changed)
    {
      connectionCallback();
    }
  });
#endif
}

void Nodelet::onInitPostProcess()
{
  {
    std::lock_guard<std::mutex> lock(connection_mutex_);
    connection_status_ = NOT_SUBSCRIBED;
  }
  if (always_subscribe_)
  {
    subscribe();
  }
  else
  {
    // subscribers may be already matched
    connectionCallback();
  }
}

void Nodelet::warnNeverSubscribedCallback()
{
  if (!ever_subscribed_ && !always_subscribe_)
  {
    RCLCPP_WARN(get_logger(), "'%s' subscribes topics only with child subscribers.", get_name());
  }
}

void Nodelet::checkInputsCallback()
{
#ifdef ROS2  // ros1_compat.h has no graph of the topics
  std::map<std::string, std::vector<std::string>> inputs, topics, outputs;
  try
  {
    inputs = get_node_graph_interface()->get_subscriber_names_and_types_by_node(get_name(), get_namespace());
    outputs = get_node_graph_interface()->get_publisher_names_and_types_by_node(get_name(), get_namespace());
    topics = get_topic_names_and_types();
  }
  catch (const std::exception& e)
  {
    RCLCPP_DEBUG(get_logger(), "failed to get the topics: %s", e.what());
    return;
  }
  std::map<std::string, int> counts;
  for (const auto& input : inputs)
  {
    const std::string& topic = input.first;
    if (topic == "/parameter_events" || topic == "/clock" || topic == "/tf" || topic == "/tf_static" ||
        optional_inputs_.count(topic) || count_publishers(topic) > 0)
    {
      continue;
    }
    // warn at the second check (5 to 10 s), for the publishers starting slowly, and every minute after it
    int count = counts[topic] = no_publisher_counts_[topic] + 1;
    if (count % 12 != 2)
    {
      continue;
    }
    std::string candidates;
    int num_candidates = 0;
    for (const auto& other : topics)
    {
      if (other.first != topic && other.second == input.second && !outputs.count(other.first) &&
          count_publishers(other.first) > 0 && num_candidates++ < 8)
      {
        candidates += (candidates.empty() ? "" : ", ") + other.first;
      }
    }
    const std::string type = input.second.empty() ? "" : input.second[0];
    if (candidates.empty())
    {
      RCLCPP_WARN(get_logger(),
                  "no publisher of the input %s (%s), nor of any other topic of the type: is its publisher (e.g. the "
                  "driver of the camera, or the node of the previous step) running?",
                  topic.c_str(), type.c_str());
    }
    else
    {
      RCLCPP_WARN(get_logger(),
                  "no publisher of the input %s (%s): remap it to one of the published topics of the type, %s%s",
                  topic.c_str(), type.c_str(), candidates.c_str(), num_candidates > 8 ? ", ..." : "");
    }
  }
  for (const auto& count : no_publisher_counts_)
  {
    if (count.second >= 2 && !counts.count(count.first) && inputs.count(count.first))
    {
      RCLCPP_INFO(get_logger(), "the input %s is published now", count.first.c_str());
    }
  }
  no_publisher_counts_ = counts;
#endif
}

void Nodelet::optionalInput(const std::string& topic)
{
#ifdef ROS2
  // the name of the subscription, e.g. /templates of ~/template:=/templates
  optional_inputs_.insert(get_node_topics_interface()->resolve_topic_name(topic));
#else
  (void)topic;
#endif
}

rclcpp::QoS Nodelet::qos(int queue_size) const
{
  rclcpp::QoS qos(queue_size);
  if (latch_)
  {
    qos.transient_local();
  }
  return qos;
}

rclcpp::QoS Nodelet::subscriberQos(int queue_size) const
{
  if (reliable_subscription_)
  {
    return rclcpp::QoS(queue_size);
  }
  return rclcpp::SensorDataQoS().keep_last(queue_size);
}

rclcpp::PublisherOptions Nodelet::publisherOptions()
{
  rclcpp::PublisherOptions options;
#ifndef OPENCV_APPS_POLL_CONNECTION
  options.event_callbacks.matched_callback = [this](rclcpp::MatchedInfo&) { connectionCallback(); };
#endif
  return options;
}

image_transport::Publisher Nodelet::advertiseImage(const std::string& topic, int queue_size)
{
  std::lock_guard<std::mutex> lock(connection_mutex_);
#if __has_include(<image_transport/node_interfaces.hpp>)
  auto pub = image_transport::create_publisher(*this, topic, qos(queue_size), publisherOptions());
#elif defined(OPENCV_APPS_POLL_CONNECTION)
  // humble: no PublisherOptions, the subscribers are polled
  auto pub = image_transport::create_publisher(this, topic, qos(queue_size).get_rmw_qos_profile());
#else
  auto pub = image_transport::create_publisher(this, topic, qos(queue_size).get_rmw_qos_profile(), publisherOptions());
#endif
  image_publishers_.push_back(pub);
  return pub;
}

image_transport::CameraPublisher Nodelet::advertiseCamera(const std::string& topic, int queue_size)
{
  std::lock_guard<std::mutex> lock(connection_mutex_);
#if __has_include(<image_transport/node_interfaces.hpp>)
  auto pub = image_transport::create_camera_publisher(*this, topic, qos(queue_size), publisherOptions());
#elif defined(OPENCV_APPS_POLL_CONNECTION)
  // humble: no PublisherOptions, the subscribers are polled
  auto pub = image_transport::create_camera_publisher(this, topic, qos(queue_size).get_rmw_qos_profile());
#else
  auto pub =
      image_transport::create_camera_publisher(this, topic, qos(queue_size).get_rmw_qos_profile(), publisherOptions());
#endif
  camera_publishers_.push_back(pub);
  return pub;
}

size_t Nodelet::numSubscribers() const
{
  size_t num_subscribers = 0;
  for (const auto& pub : publishers_)
  {
    num_subscribers += pub->get_subscription_count();
  }
  for (const auto& pub : image_publishers_)
  {
    num_subscribers += pub.getNumSubscribers();
  }
  for (const auto& pub : camera_publishers_)
  {
    num_subscribers += pub.getNumSubscribers();
  }
  return num_subscribers;
}

void Nodelet::connectionCallback()
{
  if (verbose_connection_)
  {
    RCLCPP_INFO(get_logger(), "New connection or disconnection is detected");
  }
  if (always_subscribe_)
  {
    return;
  }
  std::lock_guard<std::mutex> lock(connection_mutex_);
  if (connection_status_ == NOT_INITIALIZED)
  {
    return;
  }
  if (numSubscribers() > 0)
  {
    ever_subscribed_ = true;
    if (connection_status_ != SUBSCRIBED)
    {
      if (verbose_connection_)
      {
        RCLCPP_INFO(get_logger(), "Subscribe input topics");
      }
      subscribe();
      connection_status_ = SUBSCRIBED;
    }
  }
  else if (connection_status_ == SUBSCRIBED)
  {
    if (verbose_connection_)
    {
      RCLCPP_INFO(get_logger(), "Unsubscribe input topics");
    }
    unsubscribe();
    connection_status_ = NOT_SUBSCRIBED;
  }
}

rcl_interfaces::msg::ParameterDescriptor paramDescriptor(const std::string& description)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  return descriptor;
}

rcl_interfaces::msg::ParameterDescriptor paramDescriptor(const std::string& description, int from_value, int to_value)
{
  auto descriptor = paramDescriptor(description);
  rcl_interfaces::msg::IntegerRange range;
  range.from_value = from_value;
  range.to_value = to_value;
  descriptor.integer_range.push_back(range);
  return descriptor;
}

rcl_interfaces::msg::ParameterDescriptor paramDescriptor(const std::string& description, double from_value,
                                                         double to_value)
{
  auto descriptor = paramDescriptor(description);
  rcl_interfaces::msg::FloatingPointRange range;
  range.from_value = from_value;
  range.to_value = to_value;
  descriptor.floating_point_range.push_back(range);
  return descriptor;
}
}  // namespace opencv_apps
