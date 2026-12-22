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
using namespace std::chrono_literals;

class TestServer : public OctomapServer
{
public:
  using OctomapServer::OctomapServer;
  std::promise<std::thread::id> inserted;

  void insertCloudCallback(const PointCloud2::ConstSharedPtr) override
  {
    inserted.set_value(std::this_thread::get_id());
  }

  void queueCloud(const char * frame)
  {
    auto cloud = std::make_shared<PointCloud2>();
    cloud->header.frame_id = frame;
    cloud->header.stamp = now();
    tf_point_cloud_sub_->add(cloud);
  }
};

class CloudFilter : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    server = std::make_shared<TestServer>(rclcpp::NodeOptions{});
    inserted = server->inserted.get_future();
  }

  void TearDown() override
  {
    rclcpp::shutdown();
    server.reset();
  }

  void expectDelayedInsertion(const char * sensor, const char * missing_frame)
  {
    tf2_ros::StaticTransformBroadcaster broadcaster(server);
    server->queueCloud(sensor);
    EXPECT_EQ(inserted.wait_for(0s), std::future_status::timeout);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = missing_frame;
    tf.transform.rotation.w = 1.0;
    broadcaster.sendTransform(tf);
    ASSERT_EQ(
      rclcpp::spin_until_future_complete(server, inserted, 5s), rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_EQ(inserted.get(), std::this_thread::get_id());
  }

  std::shared_ptr<TestServer> server;
  std::future<std::thread::id> inserted;
};

TEST_F(CloudFilter, DelayedCloudRunsOnMapExecutor)
{
  expectDelayedInsertion("sensor", "sensor");
}

TEST_F(CloudFilter, GroundFilterWaitsForBaseFrame)
{
  ASSERT_TRUE(server->set_parameter(rclcpp::Parameter("filter_ground_plane", true)).successful);
  expectDelayedInsertion("map", "base_footprint");
}

TEST_F(CloudFilter, ShutdownWithPendingCloud)
{
  server->queueCloud("missing_at_shutdown");
  EXPECT_EQ(inserted.wait_for(0s), std::future_status::timeout);
}
}  // namespace
}  // namespace octomap_server
