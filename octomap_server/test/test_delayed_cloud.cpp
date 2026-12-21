// Copyright 2020-2026, Square Robot, Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Square Robot, Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <memory>
#include <thread>

#include "octomap_server/octomap_server.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

namespace octomap_server
{
namespace
{
class TestServer : public OctomapServer
{
public:
  using OctomapServer::OctomapServer;

  void queueCloud(const PointCloud2::ConstSharedPtr & cloud)
  {
    tf_point_cloud_sub_->add(cloud);
  }

  void insertCloudCallback(const PointCloud2::ConstSharedPtr) override
  {
    insertion_thread.set_value(std::this_thread::get_id());
  }

  std::promise<std::thread::id> insertion_thread;
};

TEST(OctomapServer, DelayedCloudRunsOnMapExecutor)
{
  using namespace std::chrono_literals;
  rclcpp::init(0, nullptr);
  auto server = std::make_shared<TestServer>(rclcpp::NodeOptions{});
  tf2_ros::StaticTransformBroadcaster broadcaster(server);
  auto inserted = server->insertion_thread.get_future();

  // Queue directly in the filter so TF is guaranteed to arrive second.
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "delayed_cloud_sensor";
  cloud->header.stamp = server->now();
  server->queueCloud(cloud);
  EXPECT_EQ(inserted.wait_for(0s), std::future_status::timeout);

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = cloud->header.stamp;
  transform.header.frame_id = "map";
  transform.child_frame_id = cloud->header.frame_id;
  transform.transform.rotation.w = 1.0;
  broadcaster.sendTransform(transform);

  // A separate TF thread could insert while the executor clears the same tree.
  auto result = rclcpp::spin_until_future_complete(server, inserted, 5s);
  EXPECT_EQ(result, rclcpp::FutureReturnCode::SUCCESS);
  if (result == rclcpp::FutureReturnCode::SUCCESS) {
    EXPECT_EQ(inserted.get(), std::this_thread::get_id());
  }
  rclcpp::shutdown();
}

TEST(OctomapServer, GroundFilterWaitsForBaseFrame)
{
  using namespace std::chrono_literals;
  rclcpp::init(0, nullptr);
  auto server = std::make_shared<TestServer>(rclcpp::NodeOptions{});
  tf2_ros::StaticTransformBroadcaster broadcaster(server);
  auto inserted = server->insertion_thread.get_future();

  // The cloud is already in the world frame. Only the base transform is missing.
  EXPECT_TRUE(server->set_parameter(rclcpp::Parameter("filter_ground_plane", true)).successful);
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "map";
  cloud->header.stamp = server->now();
  server->queueCloud(cloud);
  EXPECT_EQ(inserted.wait_for(0s), std::future_status::timeout);

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = cloud->header.stamp;
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_footprint";
  transform.transform.rotation.w = 1.0;
  broadcaster.sendTransform(transform);
  EXPECT_EQ(
    rclcpp::spin_until_future_complete(server, inserted, 5s), rclcpp::FutureReturnCode::SUCCESS);
  rclcpp::shutdown();
}

TEST(OctomapServer, ShutdownWithPendingCloud)
{
  rclcpp::init(0, nullptr);
  auto server = std::make_shared<TestServer>(rclcpp::NodeOptions{});
  auto inserted = server->insertion_thread.get_future();

  // The filter must cancel its outstanding request while the TF buffer is alive.
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "missing_at_shutdown";
  cloud->header.stamp = server->now();
  server->queueCloud(cloud);
  EXPECT_EQ(inserted.wait_for(std::chrono::seconds(0)), std::future_status::timeout);
  rclcpp::shutdown();
  server.reset();
}
}  // namespace
}  // namespace octomap_server
