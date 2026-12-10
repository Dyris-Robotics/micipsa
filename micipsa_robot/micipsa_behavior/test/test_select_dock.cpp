// Component tests for the SelectDock behavior tree action.
//
// SelectDock asks /dock_pose_node to switch its dock_frame parameter. The tree ticks on
// the test thread while the ROS node spins on its own executor thread, as in
// DefaultMission::run(). A fake dock_pose_node runs on a separate executor so that it can
// accept, reject or hold a request without affecting the client side.
//
// Every tick runs on a worker thread with a wall-clock budget, so a tick that blocks makes
// the test fail instead of hanging the run.

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>

#include "behaviortree_cpp/bt_factory.h"
#include "micipsa_behavior/action/select_dock.h"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// The parameter request timeout required for SelectDock.
constexpr auto REQUEST_TIMEOUT = 2s;
// A non-blocking tick must return far below the request timeout.
constexpr auto NON_BLOCKING_TICK_BUDGET = 250ms;
// Bound for ticks in tests that do not check blocking, so a hang still fails the test.
constexpr auto SAFETY_TICK_BUDGET = 5s;
// Accepted window around REQUEST_TIMEOUT for the FAILURE, covering the tick period and
// scheduling jitter on a loaded CI machine.
constexpr auto TIMEOUT_LOWER_BOUND = 1800ms;
constexpr auto TIMEOUT_UPPER_BOUND = 2800ms;
// Matches the 10 Hz order of magnitude of DefaultMission::run().
constexpr auto TICK_PERIOD = 20ms;
// Time given to the client executor to deliver a late response before checking it was ignored.
constexpr auto LATE_RESPONSE_SETTLE = 500ms;

const char *const DOCK = "fruit_dock";
const char *const DOCK_TYPE = "check_dock";

// Fake /dock_pose_node exposing the dock_frame parameter like dock_pose.py.
class FakeDockPoseServer {
   public:
    // HOLD_THEN_REJECT holds the first request and accepts it once released, then rejects
    // every later request, so a stale accept can be told apart from a fresh answer.
    enum class Mode { ACCEPT, REJECT, HOLD, HOLD_THEN_REJECT };

    explicit FakeDockPoseServer(Mode mode) : mode_(mode) {
        node_ = std::make_shared<rclcpp::Node>("dock_pose_node");
        node_->declare_parameter<std::string>("dock_frame", "home_dock");
        callback_handle_ = node_->add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> &parameters) {
                return setParametersCallback(parameters);
            });
        executor_.add_node(node_);
        spin_thread_ = std::thread([this]() { executor_.spin(); });
    }

    ~FakeDockPoseServer() {
        release();
        executor_.cancel();
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }
    }

    // Lets a held request complete with success.
    void release() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            is_released_ = true;
        }
        condition_.notify_all();
    }

    bool waitForHeldRequestAnswered(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, timeout, [this]() { return num_answered_ > 0; });
    }

    int numRequests() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return num_requests_;
    }

    std::string lastRequestedDockFrame() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return last_dock_frame_;
    }

   private:
    rcl_interfaces::msg::SetParametersResult setParametersCallback(
        const std::vector<rclcpp::Parameter> &parameters) {
        std::unique_lock<std::mutex> lock(mutex_);
        ++num_requests_;
        for (const auto &parameter : parameters) {
            if (parameter.get_name() == "dock_frame") {
                last_dock_frame_ = parameter.as_string();
            }
        }

        const bool is_first_request = num_requests_ == 1;
        const bool should_hold = mode_ == Mode::HOLD ||
                                 (mode_ == Mode::HOLD_THEN_REJECT && is_first_request);
        const bool should_reject = mode_ == Mode::REJECT ||
                                   (mode_ == Mode::HOLD_THEN_REJECT && !is_first_request);

        rcl_interfaces::msg::SetParametersResult result;
        result.successful = !should_reject;
        if (!result.successful) {
            result.reason = "rejected by fake dock_pose_node";
        }
        if (should_hold) {
            condition_.wait(lock, [this]() { return is_released_; });
        }
        ++num_answered_;
        condition_.notify_all();
        return result;
    }

    const Mode mode_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr callback_handle_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::thread spin_thread_;

    mutable std::mutex mutex_;
    std::condition_variable condition_;
    bool is_released_ = false;
    int num_requests_ = 0;
    int num_answered_ = 0;
    std::string last_dock_frame_;
};

struct TickOutcome {
    bool has_returned_in_budget = false;
    BT::NodeStatus status = BT::NodeStatus::IDLE;
    Clock::duration duration{};
};

struct RunOutcome {
    bool has_all_ticks_in_budget = true;
    bool has_finished = false;
    BT::NodeStatus final_status = BT::NodeStatus::IDLE;
    BT::NodeStatus first_status = BT::NodeStatus::IDLE;
    Clock::duration elapsed{};
    Clock::duration longest_tick{};
    int num_ticks = 0;
};

class SelectDockTest : public ::testing::Test {
   protected:
    void SetUp() override {
        node_ = std::make_shared<rclcpp::Node>("select_dock_test_behavior_node");
        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
        executor_->add_node(node_);
        spin_thread_ = std::thread([this]() { executor_->spin(); });

        factory_.registerNodeType<micipsa_behavior::SelectDock>("SelectDock");
        blackboard_ = BT::Blackboard::create();
        blackboard_->set("node", node_);
    }

    void TearDown() override {
        tree_.reset();
        server_.reset();
        executor_->cancel();
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }
        executor_.reset();
        node_.reset();
    }

    void startServer(FakeDockPoseServer::Mode mode) {
        server_ = std::make_unique<FakeDockPoseServer>(mode);
    }

    void createTree() {
        const std::string xml = std::string(R"(
            <root BTCPP_format="4">
                <BehaviorTree ID="SelectDockOnly">
                    <SelectDock dock=")") +
                                DOCK + R"(" dock_type=")" + DOCK_TYPE + R"("/>
                </BehaviorTree>
            </root>)";
        tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, blackboard_));
    }

    // Ticks once on a worker thread. If the tick exceeds the budget, the fake server is
    // released so a blocked tick can return and the worker can be joined.
    TickOutcome tickWithin(Clock::duration budget) {
        auto promise = std::make_shared<std::promise<BT::NodeStatus>>();
        auto future = promise->get_future();
        BT::Tree *tree = tree_.get();
        const auto start = Clock::now();
        std::thread worker([tree, promise]() {
            try {
                promise->set_value(tree->tickOnce());
            } catch (...) {
                promise->set_exception(std::current_exception());
            }
        });

        TickOutcome outcome;
        outcome.has_returned_in_budget = future.wait_for(budget) == std::future_status::ready;
        if (!outcome.has_returned_in_budget && server_) {
            server_->release();
        }
        worker.join();
        outcome.duration = Clock::now() - start;
        outcome.status = future.get();
        return outcome;
    }

    // Ticks until the tree leaves RUNNING, stopping at the first tick over the budget.
    RunOutcome tickUntilDone(Clock::duration tick_budget, Clock::duration deadline) {
        RunOutcome run;
        const auto start = Clock::now();
        while (Clock::now() - start < deadline) {
            const TickOutcome tick = tickWithin(tick_budget);
            ++run.num_ticks;
            if (run.num_ticks == 1) {
                run.first_status = tick.status;
            }
            run.longest_tick = std::max(run.longest_tick, tick.duration);
            if (!tick.has_returned_in_budget) {
                run.has_all_ticks_in_budget = false;
                run.final_status = tick.status;
                run.elapsed = Clock::now() - start;
                return run;
            }
            if (tick.status != BT::NodeStatus::RUNNING) {
                run.has_finished = true;
                run.final_status = tick.status;
                run.elapsed = Clock::now() - start;
                return run;
            }
            std::this_thread::sleep_for(TICK_PERIOD);
        }
        run.elapsed = Clock::now() - start;
        return run;
    }

    bool hasBlackboardEntry(const std::string &key) const {
        return blackboard_->getEntry(key) != nullptr;
    }

    static double toMs(Clock::duration duration) {
        return std::chrono::duration<double, std::milli>(duration).count();
    }

    rclcpp::Node::SharedPtr node_;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread spin_thread_;
    BT::BehaviorTreeFactory factory_;
    BT::Blackboard::Ptr blackboard_;
    std::unique_ptr<BT::Tree> tree_;
    std::unique_ptr<FakeDockPoseServer> server_;
};

// AC1: the server accepts the dock, so SelectDock succeeds and writes both outputs.
TEST_F(SelectDockTest, AcceptedDockSucceedsAndWritesBlackboard) {
    startServer(FakeDockPoseServer::Mode::ACCEPT);
    createTree();

    const RunOutcome run = tickUntilDone(SAFETY_TICK_BUDGET, 2 * SAFETY_TICK_BUDGET);

    ASSERT_TRUE(run.has_all_ticks_in_budget)
        << "a tick did not return within " << toMs(SAFETY_TICK_BUDGET) << " ms";
    ASSERT_TRUE(run.has_finished) << "SelectDock still RUNNING after " << toMs(run.elapsed)
                                  << " ms";
    EXPECT_EQ(run.final_status, BT::NodeStatus::SUCCESS);
    EXPECT_EQ(server_->lastRequestedDockFrame(), DOCK);
    ASSERT_TRUE(hasBlackboardEntry("selected_dock"));
    ASSERT_TRUE(hasBlackboardEntry("selected_dock_type"));
    EXPECT_EQ(blackboard_->get<std::string>("selected_dock"), DOCK);
    EXPECT_EQ(blackboard_->get<std::string>("selected_dock_type"), DOCK_TYPE);
}

// AC2: the server rejects the dock, so SelectDock fails and writes nothing.
TEST_F(SelectDockTest, RejectedDockFails) {
    startServer(FakeDockPoseServer::Mode::REJECT);
    createTree();

    const RunOutcome run = tickUntilDone(SAFETY_TICK_BUDGET, 2 * SAFETY_TICK_BUDGET);

    ASSERT_TRUE(run.has_all_ticks_in_budget)
        << "a tick did not return within " << toMs(SAFETY_TICK_BUDGET) << " ms";
    ASSERT_TRUE(run.has_finished) << "SelectDock still RUNNING after " << toMs(run.elapsed)
                                  << " ms";
    EXPECT_EQ(run.final_status, BT::NodeStatus::FAILURE);
    EXPECT_GE(server_->numRequests(), 1);
    EXPECT_FALSE(hasBlackboardEntry("selected_dock"));
    EXPECT_FALSE(hasBlackboardEntry("selected_dock_type"));
}

// AC3: no dock_pose_node, so every tick returns RUNNING quickly, then FAILURE after ~2 s.
TEST_F(SelectDockTest, MissingServerReturnsRunningThenFailsAfterTimeout) {
    createTree();

    const RunOutcome run = tickUntilDone(NON_BLOCKING_TICK_BUDGET, 3 * REQUEST_TIMEOUT);

    ASSERT_TRUE(run.has_all_ticks_in_budget)
        << "tick " << run.num_ticks << " blocked for " << toMs(run.longest_tick) << " ms, budget "
        << toMs(NON_BLOCKING_TICK_BUDGET) << " ms, returned status " << BT::toStr(run.final_status);
    EXPECT_EQ(run.first_status, BT::NodeStatus::RUNNING);
    ASSERT_TRUE(run.has_finished) << "SelectDock still RUNNING after " << toMs(run.elapsed)
                                  << " ms";
    EXPECT_EQ(run.final_status, BT::NodeStatus::FAILURE);
    EXPECT_GE(run.elapsed, TIMEOUT_LOWER_BOUND) << "failed after " << toMs(run.elapsed) << " ms";
    EXPECT_LE(run.elapsed, TIMEOUT_UPPER_BOUND) << "failed after " << toMs(run.elapsed) << " ms";
    EXPECT_FALSE(hasBlackboardEntry("selected_dock"));
}

// AC4: the server receives the request but never answers, so SelectDock fails after ~2 s
// and no tick blocks.
TEST_F(SelectDockTest, UnansweredRequestFailsAfterTimeoutWithoutBlocking) {
    startServer(FakeDockPoseServer::Mode::HOLD);
    createTree();

    const RunOutcome run = tickUntilDone(NON_BLOCKING_TICK_BUDGET, 3 * REQUEST_TIMEOUT);

    ASSERT_TRUE(run.has_all_ticks_in_budget)
        << "tick " << run.num_ticks << " blocked for " << toMs(run.longest_tick) << " ms, budget "
        << toMs(NON_BLOCKING_TICK_BUDGET)
        << " ms (unblocked only by releasing the fake server), returned status "
        << BT::toStr(run.final_status);
    ASSERT_TRUE(run.has_finished) << "SelectDock still RUNNING after " << toMs(run.elapsed)
                                  << " ms";
    EXPECT_EQ(run.final_status, BT::NodeStatus::FAILURE);
    EXPECT_GE(server_->numRequests(), 1) << "the request never reached dock_pose_node";
    EXPECT_GE(run.elapsed, TIMEOUT_LOWER_BOUND) << "failed after " << toMs(run.elapsed) << " ms";
    EXPECT_LE(run.elapsed, TIMEOUT_UPPER_BOUND) << "failed after " << toMs(run.elapsed) << " ms";
    EXPECT_FALSE(hasBlackboardEntry("selected_dock"));
}

// AC5: SelectDock is halted while the request is pending, so a later successful response
// must not write the blackboard, and the next activation must send a new request instead
// of consuming the stale accept. The fake rejects that new request, so only a fresh answer
// can produce FAILURE.
TEST_F(SelectDockTest, HaltWhileWaitingIgnoresLateResponse) {
    startServer(FakeDockPoseServer::Mode::HOLD_THEN_REJECT);
    createTree();

    const auto start = Clock::now();
    while (server_->numRequests() == 0 && Clock::now() - start < REQUEST_TIMEOUT) {
        const TickOutcome tick = tickWithin(NON_BLOCKING_TICK_BUDGET);
        ASSERT_TRUE(tick.has_returned_in_budget)
            << "tick blocked for " << toMs(tick.duration) << " ms, budget "
            << toMs(NON_BLOCKING_TICK_BUDGET)
            << " ms (unblocked only by releasing the fake server), returned status "
            << BT::toStr(tick.status);
        ASSERT_EQ(tick.status, BT::NodeStatus::RUNNING);
        std::this_thread::sleep_for(TICK_PERIOD);
    }
    ASSERT_GE(server_->numRequests(), 1) << "the request never reached dock_pose_node";

    tree_->haltTree();
    server_->release();
    ASSERT_TRUE(server_->waitForHeldRequestAnswered(REQUEST_TIMEOUT));
    std::this_thread::sleep_for(LATE_RESPONSE_SETTLE);

    EXPECT_FALSE(hasBlackboardEntry("selected_dock"));
    EXPECT_FALSE(hasBlackboardEntry("selected_dock_type"));

    const RunOutcome rerun = tickUntilDone(SAFETY_TICK_BUDGET, 2 * SAFETY_TICK_BUDGET);

    ASSERT_TRUE(rerun.has_all_ticks_in_budget)
        << "a tick did not return within " << toMs(SAFETY_TICK_BUDGET) << " ms";
    ASSERT_TRUE(rerun.has_finished)
        << "SelectDock still RUNNING after " << toMs(rerun.elapsed) << " ms";
    EXPECT_EQ(server_->numRequests(), 2) << "the activation after halt did not send a new request";
    EXPECT_EQ(rerun.final_status, BT::NodeStatus::FAILURE)
        << "the activation after halt reused the stale accepted response";
    EXPECT_EQ(server_->lastRequestedDockFrame(), DOCK);
    EXPECT_FALSE(hasBlackboardEntry("selected_dock"));
    EXPECT_FALSE(hasBlackboardEntry("selected_dock_type"));
}

}  // namespace

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
