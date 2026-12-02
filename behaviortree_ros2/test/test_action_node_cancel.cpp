// Copyright (c) 2026 MonKey Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Halt / re-tick behaviour of BT::RosActionNode against an in-process action
// server whose response and cancel timings are scripted per goal.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "behaviortree_ros2/bt_action_node.hpp"
#include "btcpp_ros2_interfaces/action/sleep.hpp"

#ifndef BT_ROS2_MONKEY_CANCEL_FIX
#error "bt_action_node.hpp lacks the MonKey-Robotics cancel fix"
#endif

using namespace std::chrono_literals;
using Sleep = btcpp_ros2_interfaces::action::Sleep;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<Sleep>;
using BT::NodeStatus;

namespace
{

template <class Pred>
bool waitUntil(Pred pred, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while(!pred())
  {
    if(std::chrono::steady_clock::now() > deadline)
    {
      return false;
    }
    std::this_thread::sleep_for(5ms);
  }
  return true;
}

// Sleep action server. A goal runs for msec_timeout ms and publishes feedback
// cycle = goal_index * 1000 + n, so the client can tell which goal it came from.
class ScriptedSleepServer
{
public:
  struct Script
  {
    std::chrono::milliseconds goal_response_delay{ 0 };  // sleep in handle_goal
    std::chrono::milliseconds cancel_result_delay{ 0 };   // canceling -> canceled
  };

  explicit ScriptedSleepServer(const std::string& node_name,
                               const std::string& action_name)
  {
    node_ = std::make_shared<rclcpp::Node>(node_name);
    server_ = rclcpp_action::create_server<Sleep>(
        node_, action_name,
        [this](const rclcpp_action::GoalUUID& uuid, std::shared_ptr<const Sleep::Goal>) {
          Script script;
          {
            std::lock_guard<std::mutex> lk(mutex_);
            script = script_ ? script_(goals_received_) : Script{};
            goals_received_++;
            scripts_[uuid] = script;
          }
          std::this_thread::sleep_for(script.goal_response_delay);
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](std::shared_ptr<ServerGoalHandle> gh) {
          std::lock_guard<std::mutex> lk(mutex_);
          cancel_requested_.push_back(gh->get_goal_id());
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<ServerGoalHandle> gh) { onAccepted(gh); });
    executor_.add_node(node_);
    spin_thread_ = std::thread([this] { executor_.spin(); });
  }

  ~ScriptedSleepServer()
  {
    stopping_ = true;
    executor_.cancel();
    spin_thread_.join();
    for(auto& w : workers_)
    {
      w.join();
    }
  }

  void setScript(std::function<Script(size_t goal_index)> script)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    script_ = std::move(script);
  }

  std::vector<rclcpp_action::GoalUUID> accepted()
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return accepted_;
  }
  std::vector<rclcpp_action::GoalUUID> cancelRequested()
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return cancel_requested_;
  }
  size_t finished()
  {
    std::lock_guard<std::mutex> lk(mutex_);
    return finished_;
  }
  int active() const
  {
    return active_;
  }

private:
  void onAccepted(std::shared_ptr<ServerGoalHandle> gh)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    const size_t index = accepted_.size();
    accepted_.push_back(gh->get_goal_id());
    const Script script = scripts_[gh->get_goal_id()];
    active_++;
    workers_.emplace_back([this, gh, index, script] { run(gh, index, script); });
  }

  void run(std::shared_ptr<ServerGoalHandle> gh, size_t index, Script script)
  {
    const auto start = std::chrono::steady_clock::now();
    const auto duration = std::chrono::milliseconds(gh->get_goal()->msec_timeout);
    auto feedback = std::make_shared<Sleep::Feedback>();
    auto result = std::make_shared<Sleep::Result>();
    int n = 0;
    auto publishFeedback = [&] {
      feedback->cycle = static_cast<int32_t>(index * 1000 + size_t(n++ % 1000));
      gh->publish_feedback(feedback);
    };

    while(true)
    {
      if(stopping_)
      {
        result->done = false;
        gh->abort(result);
        break;
      }
      if(gh->is_canceling())
      {
        const auto until = std::chrono::steady_clock::now() + script.cancel_result_delay;
        while(std::chrono::steady_clock::now() < until && !stopping_)
        {
          publishFeedback();
          std::this_thread::sleep_for(20ms);
        }
        result->done = false;
        gh->canceled(result);
        break;
      }
      if(std::chrono::steady_clock::now() - start >= duration)
      {
        result->done = true;
        gh->succeed(result);
        break;
      }
      publishFeedback();
      std::this_thread::sleep_for(10ms);
    }
    std::lock_guard<std::mutex> lk(mutex_);
    finished_++;
    active_--;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Server<Sleep>::SharedPtr server_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread spin_thread_;

  std::mutex mutex_;
  std::function<Script(size_t)> script_;
  size_t goals_received_ = 0;
  std::map<rclcpp_action::GoalUUID, Script> scripts_;
  std::vector<rclcpp_action::GoalUUID> accepted_;
  std::vector<rclcpp_action::GoalUUID> cancel_requested_;
  size_t finished_ = 0;
  std::atomic<int> active_{ 0 };
  std::atomic<bool> stopping_{ false };
  std::vector<std::thread> workers_;
};

class SleepNode : public BT::RosActionNode<Sleep>
{
public:
  SleepNode(const std::string& name, const BT::NodeConfig& conf,
            const BT::RosNodeParams& params)
    : BT::RosActionNode<Sleep>(name, conf, params)
  {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({});
  }

  bool setGoal(Goal& goal) override
  {
    goal.msec_timeout = msec;
    return true;
  }

  NodeStatus onResultReceived(const WrappedResult& wr) override
  {
    results++;
    return wr.result->done ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
  }

  NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override
  {
    feedback_cycles.push_back(feedback->cycle);
    return NodeStatus::RUNNING;
  }

  using BT::RosActionNode<Sleep>::onFailure;
  NodeStatus onFailure(BT::ActionNodeErrorCode error) override
  {
    failures.push_back(error);
    return NodeStatus::FAILURE;
  }

  bool waitForServer(std::chrono::milliseconds timeout)
  {
    return client_instance_->action_client->wait_for_action_server(timeout);
  }

  // What a sibling RosActionNode sharing this client does when it ticks: spin
  // the shared callback executor, which runs this node's goal callbacks before
  // this node has read its own goal response.
  void pumpSharedExecutor(std::chrono::milliseconds duration)
  {
    std::unique_lock<std::mutex> lk(getMutex());
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while(std::chrono::steady_clock::now() < deadline)
    {
      client_instance_->callback_executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }

  // what a parent control node does after halting a child
  void haltAndReset()
  {
    haltNode();
    resetStatus();
  }

  void resetForNextTick()
  {
    resetStatus();
  }

  int32_t msec = 0;
  int results = 0;
  std::vector<int32_t> feedback_cycles;
  std::vector<BT::ActionNodeErrorCode> failures;
};

class ActionNodeCancelTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    const std::string test_name =
        ::testing::UnitTest::GetInstance()->current_test_info()->name();
    action_name_ = "/bt_action_node_cancel_test/" + test_name;
    server_ = std::make_unique<ScriptedSleepServer>("server_" + test_name, action_name_);
    client_node_ = std::make_shared<rclcpp::Node>("client_" + test_name);
  }

  void TearDown() override
  {
    bt_node_.reset();
    client_node_.reset();
    server_.reset();
  }

  SleepNode& makeNode(std::chrono::milliseconds server_timeout)
  {
    BT::RosNodeParams params(client_node_, action_name_);
    params.server_timeout = server_timeout;
    params.wait_for_server_timeout = 3s;
    BT::NodeConfig conf;
    conf.blackboard = BT::Blackboard::create();
    bt_node_ = std::make_unique<SleepNode>("sleep", conf, params);
    EXPECT_TRUE(bt_node_->waitForServer(3s));
    return *bt_node_;
  }

  // ticks every 5 ms until the node completes or the time is up
  static NodeStatus tickFor(SleepNode& node, std::chrono::milliseconds duration)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    NodeStatus status = node.executeTick();
    while(status == NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(5ms);
      status = node.executeTick();
    }
    return status;
  }

  // sends a goal and ticks until the client has read the server's acceptance
  void startGoal(SleepNode& node, size_t expected_accepted)
  {
    ASSERT_EQ(node.executeTick(), NodeStatus::RUNNING);
    ASSERT_TRUE(
        waitUntil([&] { return server_->accepted().size() == expected_accepted; }, 3s));
    ASSERT_EQ(tickFor(node, 100ms), NodeStatus::RUNNING);
  }

  bool serverIdle(std::chrono::milliseconds timeout = 3s)
  {
    return waitUntil([&] { return server_->active() == 0; }, timeout);
  }

  std::string action_name_;
  std::unique_ptr<ScriptedSleepServer> server_;
  rclcpp::Node::SharedPtr client_node_;
  std::unique_ptr<SleepNode> bt_node_;
};

}  // namespace

// Upstream kept the previous goal's handle across a resend: halting on the tick
// right after it tried to cancel the finished goal and rclcpp_action threw
// UnknownGoalHandleError, leaving the new goal running.
TEST_F(ActionNodeCancelTest, HaltRightAfterResendCancelsTheNewGoal)
{
  auto& node = makeNode(1000ms);
  node.msec = 10000;

  startGoal(node, 1);
  EXPECT_NO_THROW(node.haltAndReset());
  ASSERT_TRUE(serverIdle());

  ASSERT_EQ(node.executeTick(), NodeStatus::RUNNING);  // resend
  EXPECT_NO_THROW(node.haltAndReset());                // halt on the very next tick
  EXPECT_TRUE(serverIdle());

  const auto accepted = server_->accepted();
  const auto cancelled = server_->cancelRequested();
  ASSERT_EQ(accepted.size(), 2u);
  ASSERT_EQ(cancelled.size(), 2u);
  EXPECT_EQ(cancelled[0], accepted[0]);
  EXPECT_EQ(cancelled[1], accepted[1]);
  EXPECT_TRUE(node.failures.empty());
}

// The goal response and the result are both processed by a spin of the shared
// executor before this node's tick reads the response. Upstream dereferenced a
// null goal handle on the first goal and dropped the result on later goals.
TEST_F(ActionNodeCancelTest, ResultBeforeResponseTickIsAccepted)
{
  auto& node = makeNode(1000ms);
  node.msec = 0;

  for(size_t round = 0; round < 3; ++round)
  {
    ASSERT_EQ(node.executeTick(), NodeStatus::RUNNING) << "round " << round;
    ASSERT_TRUE(waitUntil([&] { return server_->finished() == round + 1; }, 3s));
    node.pumpSharedExecutor(300ms);
    EXPECT_EQ(node.executeTick(), NodeStatus::SUCCESS) << "round " << round;
    EXPECT_EQ(node.results, int(round + 1));
    node.resetForNextTick();
  }
  EXPECT_TRUE(node.failures.empty());
}

// The earlier goal's CANCELED result (and its feedback) arrive after the node
// was re-ticked but before the new goal's response is read. Upstream took them
// for the new goal's and failed with ACTION_CANCELLED.
TEST_F(ActionNodeCancelTest, LateResultOfCancelledGoalIsIgnored)
{
  // timeline after the halt at t0, server_timeout 1500 ms:
  //   t0+1500 cancelGoal() gives up waiting for the result; goal 1 is sent
  //   t0+2000 goal 0's CANCELED result arrives
  //   t0+2500 goal 1's response arrives (within its 1500 ms send timeout)
  server_->setScript([](size_t index) {
    ScriptedSleepServer::Script script;
    if(index == 0)
    {
      script.cancel_result_delay = 2000ms;
    }
    if(index == 1)
    {
      script.goal_response_delay = 1000ms;
    }
    return script;
  });

  auto& node = makeNode(1500ms);
  node.msec = 10000;
  startGoal(node, 1);
  node.haltAndReset();
  EXPECT_EQ(server_->active(), 1);  // goal 0 still canceling

  node.msec = 300;
  node.feedback_cycles.clear();
  EXPECT_EQ(tickFor(node, 5000ms), NodeStatus::SUCCESS);
  EXPECT_EQ(node.results, 1);
  EXPECT_TRUE(node.failures.empty());
  EXPECT_FALSE(node.feedback_cycles.empty());
  for(const auto cycle : node.feedback_cycles)
  {
    EXPECT_EQ(cycle / 1000, 1) << "feedback of goal " << cycle / 1000;
  }
  EXPECT_TRUE(serverIdle());
}

// Halting at every point of a goal's start-up, 50 times over, cancels every goal.
TEST_F(ActionNodeCancelTest, RepeatedHaltAndResendLeavesNoGoalRunning)
{
  auto& node = makeNode(1000ms);
  node.msec = 10000;
  constexpr size_t cycles = 50;

  for(size_t i = 0; i < cycles; ++i)
  {
    ASSERT_EQ(node.executeTick(), NodeStatus::RUNNING) << "cycle " << i;
    switch(i % 3)
    {
      case 0:  // halt on the tick right after the send
        break;
      case 1:  // one more tick, response most likely not read yet
        node.executeTick();
        break;
      default:  // response read
        ASSERT_TRUE(waitUntil([&] { return server_->accepted().size() == i + 1; }, 3s));
        tickFor(node, 30ms);
        break;
    }
    EXPECT_NO_THROW(node.haltAndReset()) << "cycle " << i;
  }

  EXPECT_TRUE(serverIdle());
  const auto accepted = server_->accepted();
  auto cancelled = server_->cancelRequested();
  ASSERT_EQ(accepted.size(), cycles);
  EXPECT_EQ(cancelled.size(), cycles);
  std::sort(cancelled.begin(), cancelled.end());
  for(const auto& id : accepted)
  {
    EXPECT_TRUE(std::binary_search(cancelled.begin(), cancelled.end(), id));
  }
  EXPECT_TRUE(node.failures.empty());
}
