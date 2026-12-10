// Component tests for the Dock, UnDock and Spin behavior tree actions.
//
// Each node sends one goal to a Nav2 action server per activation. The tree ticks on the
// test thread while the ROS node spins on its own MultiThreadedExecutor thread, as in
// DefaultMission::run(). A fake action server runs on a separate multi-threaded executor so
// that it can hold the acceptance of a goal, hold its result, refuse a cancel, or end a goal
// on command, without affecting the client side.
//
// Every tick runs on a worker thread with a wall-clock budget, so a tick that blocks makes
// the test fail instead of hanging the run.

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>
#include <nav2_msgs/action/dock_robot.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/undock_robot.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "behaviortree_cpp/bt_factory.h"
#include "micipsa_behavior/action/dock.h"
#include "micipsa_behavior/action/spin.h"
#include "micipsa_behavior/action/undock.h"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// A non-blocking tick must return well within one 10 Hz mission tick period.
constexpr auto NON_BLOCKING_TICK_BUDGET = 250ms;
// Bound for ticks in tests that do not check blocking, so a hang still fails the test.
constexpr auto SAFETY_TICK_BUDGET = 5s;
// Upper bound for a goal, cancel or result to cross the local middleware.
constexpr auto EVENT_TIMEOUT = 3s;
// Time given to the client executor to deliver a response or result before the next step.
constexpr auto DELIVERY_SETTLE = 500ms;
// Window during which ticks must keep returning RUNNING while the server holds the goal.
constexpr auto HOLD_OBSERVATION_WINDOW = 1s;
// Matches the 10 Hz order of magnitude of DefaultMission::run().
constexpr auto TICK_PERIOD = 20ms;
// Number of threads of the fake server, so a held goal does not block later goals or cancels.
constexpr size_t NUM_SERVER_THREADS = 4;

const char *const DOCK_ID = "fruit_dock";
const char *const DOCK_TYPE = "check_dock";
constexpr float SPIN_ANGLE_RAD = 1.25F;
// target_yaw is a float32 copied from a float port, so only rounding may differ.
constexpr float SPIN_ANGLE_TOLERANCE_RAD = 1e-6F;

double toMs(Clock::duration duration) {
    return std::chrono::duration<double, std::milli>(duration).count();
}

// Fake Nav2 action server. Goals are numbered in arrival order from 0. By default a goal is
// accepted, its result is held until finish() is called, and cancels are accepted.
template <typename ActionT>
class FakeActionServer {
   public:
    enum class Acceptance { ACCEPT, REJECT, HOLD_THEN_ACCEPT, HOLD_THEN_REJECT };

    using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
    using Goal = typename ActionT::Goal;

    explicit FakeActionServer(const std::string &action_name)
        : executor_(rclcpp::ExecutorOptions(), NUM_SERVER_THREADS) {
        node_ = std::make_shared<rclcpp::Node>("fake_action_server");
        callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        server_ = rclcpp_action::create_server<ActionT>(
            node_,
            action_name,
            [this](const rclcpp_action::GoalUUID &uuid, std::shared_ptr<const Goal> goal) {
                return handleGoal(uuid, std::move(goal));
            },
            [this](const std::shared_ptr<GoalHandle> goal_handle) {
                return handleCancel(goal_handle);
            },
            [this](const std::shared_ptr<GoalHandle> goal_handle) { handleAccepted(goal_handle); },
            rcl_action_server_get_default_options(),
            callback_group_);
        operator_client_ = rclcpp_action::create_client<ActionT>(node_,
                                                                 action_name,
                                                                 callback_group_);
        executor_.add_node(node_);
        spin_thread_ = std::thread([this]() { executor_.spin(); });
    }

    ~FakeActionServer() { stop(); }

    // Stops serving. Held goals are released so the server threads can be joined.
    void stop() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            is_stopping_ = true;
        }
        condition_.notify_all();
        executor_.cancel();
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }
    }

    // Sets how the goal with this arrival index is answered. Call before it arrives.
    void setAcceptance(size_t goal_index, Acceptance acceptance) {
        std::lock_guard<std::mutex> lock(mutex_);
        acceptances_[goal_index] = acceptance;
    }

    // Makes the server refuse every cancel request for this goal.
    void refuseCancel(size_t goal_index) {
        std::lock_guard<std::mutex> lock(mutex_);
        refused_cancels_.insert(goal_index);
    }

    // Lets a goal held in acceptance be answered.
    void releaseAcceptance(size_t goal_index) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            released_goals_.insert(goal_index);
        }
        condition_.notify_all();
    }

    void releaseAllAcceptances() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            is_stopping_ = true;
        }
        condition_.notify_all();
    }

    bool waitForGoals(size_t num_goals, Clock::duration timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, timeout, [this, num_goals]() {
            return goals_.size() >= num_goals;
        });
    }

    // Waits until the server has accepted the goal and started executing it.
    bool waitForAccepted(size_t goal_index, Clock::duration timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, timeout, [this, goal_index]() {
            return accepted_handles_.count(goal_index) > 0;
        });
    }

    bool waitForCancelRequest(size_t goal_index, Clock::duration timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return condition_.wait_for(lock, timeout, [this, goal_index]() {
            return numCancelsLocked(goal_index) > 0;
        });
    }

    int numCancelRequests(size_t goal_index) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return numCancelsLocked(goal_index);
    }

    size_t numGoals() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return goals_.size();
    }

    Goal goal(size_t goal_index) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return goals_.at(goal_index);
    }

    // Ends an accepted goal with SUCCEEDED or ABORTED. Returns false if the goal was not
    // accepted or is no longer executing.
    bool finish(size_t goal_index, rclcpp_action::ResultCode code) {
        const auto goal_handle = acceptedHandle(goal_index);
        if (!goal_handle || !goal_handle->is_executing()) {
            return false;
        }
        auto result = std::make_shared<typename ActionT::Result>();
        if (code == rclcpp_action::ResultCode::SUCCEEDED) {
            goal_handle->succeed(result);
        } else {
            goal_handle->abort(result);
        }
        return true;
    }

    // Cancels the goal from a second client, as an operator would, then confirms the cancel
    // so the goal ends with CANCELED. Returns false if any step times out.
    bool cancelFromOperator(size_t goal_index, Clock::duration timeout) {
        const auto goal_handle = acceptedHandle(goal_index);
        if (!goal_handle || !operator_client_->wait_for_action_server(timeout)) {
            return false;
        }
        operator_client_->async_cancel_all_goals();
        const auto deadline = Clock::now() + timeout;
        while (!goal_handle->is_canceling() && Clock::now() < deadline) {
            std::this_thread::sleep_for(TICK_PERIOD);
        }
        if (!goal_handle->is_canceling()) {
            return false;
        }
        goal_handle->canceled(std::make_shared<typename ActionT::Result>());
        return true;
    }

   private:
    rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID &uuid,
                                           std::shared_ptr<const Goal> goal) {
        std::unique_lock<std::mutex> lock(mutex_);
        const size_t goal_index = goals_.size();
        goals_.push_back(*goal);
        goal_indices_[uuid] = goal_index;
        condition_.notify_all();

        const auto found = acceptances_.find(goal_index);
        const Acceptance acceptance = found == acceptances_.end() ? Acceptance::ACCEPT
                                                                  : found->second;
        if (acceptance == Acceptance::HOLD_THEN_ACCEPT ||
            acceptance == Acceptance::HOLD_THEN_REJECT) {
            condition_.wait(lock, [this, goal_index]() {
                return is_stopping_ || released_goals_.count(goal_index) > 0;
            });
        }
        if (acceptance == Acceptance::REJECT || acceptance == Acceptance::HOLD_THEN_REJECT) {
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandle> goal_handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        const size_t goal_index = goal_indices_.at(goal_handle->get_goal_id());
        ++num_cancels_[goal_index];
        condition_.notify_all();
        return refused_cancels_.count(goal_index) > 0 ? rclcpp_action::CancelResponse::REJECT
                                                      : rclcpp_action::CancelResponse::ACCEPT;
    }

    void handleAccepted(const std::shared_ptr<GoalHandle> goal_handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        accepted_handles_[goal_indices_.at(goal_handle->get_goal_id())] = goal_handle;
        condition_.notify_all();
    }

    std::shared_ptr<GoalHandle> acceptedHandle(size_t goal_index) const {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto found = accepted_handles_.find(goal_index);
        return found == accepted_handles_.end() ? nullptr : found->second;
    }

    int numCancelsLocked(size_t goal_index) const {
        const auto found = num_cancels_.find(goal_index);
        return found == num_cancels_.end() ? 0 : found->second;
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::CallbackGroup::SharedPtr callback_group_;
    typename rclcpp_action::Server<ActionT>::SharedPtr server_;
    typename rclcpp_action::Client<ActionT>::SharedPtr operator_client_;
    rclcpp::executors::MultiThreadedExecutor executor_;
    std::thread spin_thread_;

    mutable std::mutex mutex_;
    std::condition_variable condition_;
    bool is_stopping_ = false;
    std::vector<Goal> goals_;
    std::map<rclcpp_action::GoalUUID, size_t> goal_indices_;
    std::map<size_t, Acceptance> acceptances_;
    std::set<size_t> released_goals_;
    std::set<size_t> refused_cancels_;
    std::map<size_t, int> num_cancels_;
    std::map<size_t, std::shared_ptr<GoalHandle>> accepted_handles_;
};

// Per-node description: action type and name, how the node is written in a tree with and
// without its input, the blackboard inputs it reads, and the goal it must send.
struct DockTraits {
    using NodeType = micipsa_behavior::Dock;
    using Action = nav2_msgs::action::DockRobot;
    static constexpr const char *ACTION_NAME = "/dock_robot";
    static constexpr const char *NODE_XML = R"(<Dock/>)";
    static constexpr const char *NODE_XML_WITHOUT_INPUT = R"(<Dock/>)";

    static void registerNode(BT::BehaviorTreeFactory &factory) {
        factory.registerNodeType<NodeType>("Dock");
    }

    static void prepareBlackboard(BT::Blackboard &blackboard) {
        blackboard.set("selected_dock", std::string(DOCK_ID));
    }

    static void expectExpectedGoal(const Action::Goal &goal) { EXPECT_EQ(goal.dock_id, DOCK_ID); }
};

struct UnDockTraits {
    using NodeType = micipsa_behavior::UnDock;
    using Action = nav2_msgs::action::UndockRobot;
    static constexpr const char *ACTION_NAME = "/undock_robot";
    static constexpr const char *NODE_XML = R"(<UnDock/>)";
    static constexpr const char *NODE_XML_WITHOUT_INPUT = R"(<UnDock/>)";

    static void registerNode(BT::BehaviorTreeFactory &factory) {
        factory.registerNodeType<NodeType>("UnDock");
    }

    static void prepareBlackboard(BT::Blackboard &blackboard) {
        blackboard.set("selected_dock_type", std::string(DOCK_TYPE));
    }

    static void expectExpectedGoal(const Action::Goal &goal) {
        EXPECT_EQ(goal.dock_type, DOCK_TYPE);
    }
};

struct SpinTraits {
    using NodeType = micipsa_behavior::Spin;
    using Action = nav2_msgs::action::Spin;
    static constexpr const char *ACTION_NAME = "/spin";
    static constexpr const char *NODE_XML = R"(<Spin angle="1.25"/>)";
    static constexpr const char *NODE_XML_WITHOUT_INPUT = R"(<Spin/>)";

    static void registerNode(BT::BehaviorTreeFactory &factory) {
        factory.registerNodeType<NodeType>("Spin");
    }

    static void prepareBlackboard(BT::Blackboard & /*blackboard*/) {}

    static void expectExpectedGoal(const Action::Goal &goal) {
        EXPECT_NEAR(goal.target_yaw, SPIN_ANGLE_RAD, SPIN_ANGLE_TOLERANCE_RAD);
    }
};

struct TickOutcome {
    bool has_returned_in_budget = false;
    BT::NodeStatus status = BT::NodeStatus::IDLE;
    Clock::duration duration{};
};

template <typename Traits>
class ActionNodeTest : public ::testing::Test {
   protected:
    using Server = FakeActionServer<typename Traits::Action>;
    using Acceptance = typename Server::Acceptance;

    void SetUp() override {
        node_ = std::make_shared<rclcpp::Node>("action_node_test_behavior_node");
        executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>();
        executor_->add_node(node_);
        spin_thread_ = std::thread([this]() { executor_->spin(); });

        if (should_start_server_) {
            server_ = std::make_unique<Server>(Traits::ACTION_NAME);
        }

        Traits::registerNode(factory_);
        blackboard_ = BT::Blackboard::create();
        blackboard_->set("node", node_);
        if (should_provide_inputs_) {
            Traits::prepareBlackboard(*blackboard_);
        }
        const std::string xml = std::string(R"(
            <root BTCPP_format="4">
                <BehaviorTree ID="ActionOnly">)") +
                                (should_provide_inputs_ ? Traits::NODE_XML
                                                        : Traits::NODE_XML_WITHOUT_INPUT) +
                                R"(</BehaviorTree>
            </root>)";
        tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromText(xml, blackboard_));
    }

    // The client executor stops before the tree is destroyed, so no late callback can reach
    // a destroyed node whatever the implementation.
    void TearDown() override {
        if (server_) {
            server_->releaseAllAcceptances();
        }
        executor_->cancel();
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }
        tree_.reset();
        server_.reset();
        executor_.reset();
        node_.reset();
    }

    // Ticks once on a worker thread. If the tick exceeds the budget, the fake server releases
    // every held acceptance so a blocked tick can return and the worker can be joined.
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
            server_->releaseAllAcceptances();
        }
        worker.join();
        outcome.duration = Clock::now() - start;
        outcome.status = future.get();
        return outcome;
    }

    // Starts an activation and waits until its goal reaches the server. A FAILURE before the
    // goal is sent only means the client has not discovered the server yet, so it retries.
    void startActivation(Clock::duration tick_budget = SAFETY_TICK_BUDGET) {
        const size_t num_goals_before = server_->numGoals();
        const auto deadline = Clock::now() + EVENT_TIMEOUT;
        TickOutcome tick;
        do {
            tick = tickWithin(tick_budget);
            ASSERT_TRUE(tick.has_returned_in_budget)
                << "first tick blocked for " << toMs(tick.duration) << " ms, budget "
                << toMs(tick_budget) << " ms";
            if (tick.status == BT::NodeStatus::RUNNING) {
                break;
            }
            std::this_thread::sleep_for(TICK_PERIOD);
        } while (Clock::now() < deadline);
        ASSERT_EQ(tick.status, BT::NodeStatus::RUNNING) << "the node never started its goal";
        ASSERT_TRUE(server_->waitForGoals(num_goals_before + 1, EVENT_TIMEOUT))
            << "the goal never reached " << Traits::ACTION_NAME;
    }

    // Ticks until the tree leaves RUNNING or the deadline passes, every tick within budget.
    BT::NodeStatus tickUntilDone(Clock::duration deadline = 2 * EVENT_TIMEOUT) {
        const auto start = Clock::now();
        while (Clock::now() - start < deadline) {
            const TickOutcome tick = tickWithin(SAFETY_TICK_BUDGET);
            EXPECT_TRUE(tick.has_returned_in_budget)
                << "a tick did not return within " << toMs(SAFETY_TICK_BUDGET) << " ms";
            if (!tick.has_returned_in_budget || tick.status != BT::NodeStatus::RUNNING) {
                return tick.status;
            }
            std::this_thread::sleep_for(TICK_PERIOD);
        }
        return BT::NodeStatus::RUNNING;
    }

    // Ticks for the window and expects every tick to return RUNNING within the budget.
    void expectRunningFor(Clock::duration window,
                          Clock::duration tick_budget,
                          const std::string &context) {
        const auto start = Clock::now();
        int num_ticks = 0;
        while (Clock::now() - start < window) {
            const TickOutcome tick = tickWithin(tick_budget);
            ++num_ticks;
            ASSERT_TRUE(tick.has_returned_in_budget)
                << context << ": tick " << num_ticks << " blocked for " << toMs(tick.duration)
                << " ms, budget " << toMs(tick_budget) << " ms";
            ASSERT_EQ(tick.status, BT::NodeStatus::RUNNING)
                << context << ": tick " << num_ticks << " returned " << BT::toStr(tick.status);
            std::this_thread::sleep_for(TICK_PERIOD);
        }
    }

    // Derived fixtures clear these in their constructor to vary SetUp.
    bool should_start_server_ = true;
    bool should_provide_inputs_ = true;

    rclcpp::Node::SharedPtr node_;
    std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread spin_thread_;
    BT::BehaviorTreeFactory factory_;
    BT::Blackboard::Ptr blackboard_;
    std::unique_ptr<BT::Tree> tree_;
    std::unique_ptr<Server> server_;
};

class TraitsNames {
   public:
    template <typename T>
    static std::string GetName(int /*index*/) {
        if (std::is_same<T, DockTraits>::value) {
            return "Dock";
        }
        if (std::is_same<T, UnDockTraits>::value) {
            return "UnDock";
        }
        return "Spin";
    }
};

// The fake server runs, but the tree lacks the input the node needs to build its goal.
template <typename Traits>
class ActionNodeMissingInputTest : public ActionNodeTest<Traits> {
   protected:
    ActionNodeMissingInputTest() { this->should_provide_inputs_ = false; }
};

// No action server exists under the node's action name.
template <typename Traits>
class ActionNodeWithoutServerTest : public ActionNodeTest<Traits> {
   protected:
    ActionNodeWithoutServerTest() { this->should_start_server_ = false; }
};

using ActionNodeTypes = ::testing::Types<DockTraits, UnDockTraits, SpinTraits>;
TYPED_TEST_SUITE(ActionNodeTest, ActionNodeTypes, TraitsNames);
TYPED_TEST_SUITE(ActionNodeMissingInputTest, ActionNodeTypes, TraitsNames);
TYPED_TEST_SUITE(ActionNodeWithoutServerTest, ActionNodeTypes, TraitsNames);

// Regression: SUCCEEDED gives SUCCESS, on the same action name and with the same goal.
TYPED_TEST(ActionNodeTest, SucceededGoalGivesSuccessWithExpectedGoal) {
    ASSERT_NO_FATAL_FAILURE(this->startActivation());
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));
    TypeParam::expectExpectedGoal(this->server_->goal(0));

    ASSERT_TRUE(this->server_->finish(0, rclcpp_action::ResultCode::SUCCEEDED));

    EXPECT_EQ(this->tickUntilDone(), BT::NodeStatus::SUCCESS);
}

// Regression: ABORTED gives FAILURE.
TYPED_TEST(ActionNodeTest, AbortedGoalGivesFailure) {
    ASSERT_NO_FATAL_FAILURE(this->startActivation());
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));

    ASSERT_TRUE(this->server_->finish(0, rclcpp_action::ResultCode::ABORTED));

    EXPECT_EQ(this->tickUntilDone(), BT::NodeStatus::FAILURE);
}

// Regression: CANCELED by someone else, such as an operator, gives FAILURE.
TYPED_TEST(ActionNodeTest, CanceledGoalGivesFailure) {
    ASSERT_NO_FATAL_FAILURE(this->startActivation());
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));

    ASSERT_TRUE(this->server_->cancelFromOperator(0, EVENT_TIMEOUT));

    EXPECT_EQ(this->tickUntilDone(), BT::NodeStatus::FAILURE);
}

// Regression: a rejected goal gives FAILURE.
TYPED_TEST(ActionNodeTest, RejectedGoalGivesFailure) {
    this->server_->setAcceptance(0, TestFixture::Acceptance::REJECT);

    ASSERT_NO_FATAL_FAILURE(this->startActivation());

    EXPECT_EQ(this->tickUntilDone(), BT::NodeStatus::FAILURE);
}

// Regression: a halt after the client knows the goal was accepted cancels that goal.
TYPED_TEST(ActionNodeTest, HaltAfterAcceptanceCancelsGoal) {
    ASSERT_NO_FATAL_FAILURE(this->startActivation());
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));
    std::this_thread::sleep_for(DELIVERY_SETTLE);

    this->tree_->haltTree();

    EXPECT_TRUE(this->server_->waitForCancelRequest(0, EVENT_TIMEOUT))
        << "the accepted goal was not cancelled after halt";
}

// Regression: ticks do not block while the server holds the acceptance, then the result.
TYPED_TEST(ActionNodeTest, TicksDoNotBlockWhileAcceptanceOrResultHeld) {
    this->server_->setAcceptance(0, TestFixture::Acceptance::HOLD_THEN_ACCEPT);

    ASSERT_NO_FATAL_FAILURE(this->startActivation(NON_BLOCKING_TICK_BUDGET));
    ASSERT_NO_FATAL_FAILURE(this->expectRunningFor(HOLD_OBSERVATION_WINDOW,
                                                   NON_BLOCKING_TICK_BUDGET,
                                                   "acceptance held"));

    this->server_->releaseAcceptance(0);
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));
    ASSERT_NO_FATAL_FAILURE(
        this->expectRunningFor(HOLD_OBSERVATION_WINDOW, NON_BLOCKING_TICK_BUDGET, "result held"));

    ASSERT_TRUE(this->server_->finish(0, rclcpp_action::ResultCode::SUCCEEDED));
    EXPECT_EQ(this->tickUntilDone(), BT::NodeStatus::SUCCESS);
}

// Required behavior 1: a halt before the server accepts the goal still cancels that goal
// once it is accepted.
TYPED_TEST(ActionNodeTest, HaltBeforeAcceptanceCancelsGoalOnceAccepted) {
    this->server_->setAcceptance(0, TestFixture::Acceptance::HOLD_THEN_ACCEPT);
    ASSERT_NO_FATAL_FAILURE(this->startActivation(NON_BLOCKING_TICK_BUDGET));

    this->tree_->haltTree();
    this->server_->releaseAcceptance(0);
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));

    ASSERT_TRUE(this->server_->waitForCancelRequest(0, EVENT_TIMEOUT))
        << "the goal of the halted activation keeps executing after it was accepted";
    // Gives a duplicate cancel time to arrive before counting.
    std::this_thread::sleep_for(DELIVERY_SETTLE);
    EXPECT_EQ(this->server_->numCancelRequests(0), 1)
        << "the halted goal must be cancelled exactly once";
}

// Required behavior 2: the result of a halted goal that the server refused to cancel does
// not end the next activation, whose own goal is still executing.
TYPED_TEST(ActionNodeTest, LateResultOfHaltedGoalDoesNotChangeCurrentStatus) {
    this->server_->refuseCancel(0);
    ASSERT_NO_FATAL_FAILURE(this->startActivation());
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));
    std::this_thread::sleep_for(DELIVERY_SETTLE);
    this->tree_->haltTree();

    ASSERT_NO_FATAL_FAILURE(this->startActivation());
    ASSERT_TRUE(this->server_->waitForAccepted(1, EVENT_TIMEOUT));
    std::this_thread::sleep_for(DELIVERY_SETTLE);

    ASSERT_TRUE(this->server_->finish(0, rclcpp_action::ResultCode::SUCCEEDED));
    std::this_thread::sleep_for(DELIVERY_SETTLE);
    ASSERT_NO_FATAL_FAILURE(
        this->expectRunningFor(TICK_PERIOD,
                               SAFETY_TICK_BUDGET,
                               "after the halted goal succeeded while the current goal executes"));

    ASSERT_TRUE(this->server_->finish(1, rclcpp_action::ResultCode::ABORTED));
    EXPECT_EQ(this->tickUntilDone(), BT::NodeStatus::FAILURE)
        << "the status does not come from the current goal";
}

// Required behavior 2: the rejection of a halted goal, answered late, does not fail the next
// activation, whose own goal was accepted.
TYPED_TEST(ActionNodeTest, LateRejectionOfHaltedGoalDoesNotChangeCurrentStatus) {
    this->server_->setAcceptance(0, TestFixture::Acceptance::HOLD_THEN_REJECT);
    ASSERT_NO_FATAL_FAILURE(this->startActivation(NON_BLOCKING_TICK_BUDGET));
    this->tree_->haltTree();

    ASSERT_NO_FATAL_FAILURE(this->startActivation(NON_BLOCKING_TICK_BUDGET));
    this->server_->releaseAcceptance(0);
    ASSERT_TRUE(this->server_->waitForAccepted(1, EVENT_TIMEOUT));
    std::this_thread::sleep_for(DELIVERY_SETTLE);
    ASSERT_NO_FATAL_FAILURE(this->expectRunningFor(TICK_PERIOD,
                                                   SAFETY_TICK_BUDGET,
                                                   "after the halted goal was rejected while the "
                                                   "current goal executes"));

    ASSERT_TRUE(this->server_->finish(1, rclcpp_action::ResultCode::SUCCEEDED));
    EXPECT_EQ(this->tickUntilDone(), BT::NodeStatus::SUCCESS)
        << "the status does not come from the current goal";
}

// Required behaviors 1 and 2: the acceptance of a halted goal, answered after the next
// goal was accepted, does not make a later halt cancel the halted goal instead of the
// current one. The halted goal is still cancelled once accepted.
TYPED_TEST(ActionNodeTest, LateAcceptanceOfHaltedGoalDoesNotRedirectLaterHalt) {
    this->server_->setAcceptance(0, TestFixture::Acceptance::HOLD_THEN_ACCEPT);
    ASSERT_NO_FATAL_FAILURE(this->startActivation(NON_BLOCKING_TICK_BUDGET));
    this->tree_->haltTree();

    ASSERT_NO_FATAL_FAILURE(this->startActivation(NON_BLOCKING_TICK_BUDGET));
    ASSERT_TRUE(this->server_->waitForAccepted(1, EVENT_TIMEOUT))
        << "the fake server did not accept the second goal while holding the first";
    std::this_thread::sleep_for(DELIVERY_SETTLE);
    this->server_->releaseAcceptance(0);
    ASSERT_TRUE(this->server_->waitForAccepted(0, EVENT_TIMEOUT));
    std::this_thread::sleep_for(DELIVERY_SETTLE);

    this->tree_->haltTree();

    EXPECT_TRUE(this->server_->waitForCancelRequest(1, EVENT_TIMEOUT))
        << "halting the current activation did not cancel its own goal";
    EXPECT_TRUE(this->server_->waitForCancelRequest(0, EVENT_TIMEOUT))
        << "the goal of the first halted activation was never cancelled";
    // Gives a duplicate cancel time to arrive before counting.
    std::this_thread::sleep_for(DELIVERY_SETTLE);
    EXPECT_EQ(this->server_->numCancelRequests(0), 1)
        << "the first halted goal must be cancelled exactly once";
    EXPECT_EQ(this->server_->numCancelRequests(1), 1)
        << "the current goal must be cancelled exactly once";
}

// Regression: a missing input fails the node without sending a goal, even though the action
// server is available.
TYPED_TEST(ActionNodeMissingInputTest, MissingInputFailsWithoutSendingGoal) {
    // Waits for discovery on the behavior node, so a FAILURE cannot come from the server
    // being unavailable.
    const auto probe_client = rclcpp_action::create_client<
        typename TypeParam::Action>(this->node_, TypeParam::ACTION_NAME);
    ASSERT_TRUE(probe_client->wait_for_action_server(EVENT_TIMEOUT))
        << TypeParam::ACTION_NAME << " was never discovered";

    const TickOutcome tick = this->tickWithin(NON_BLOCKING_TICK_BUDGET);

    ASSERT_TRUE(tick.has_returned_in_budget)
        << "first tick blocked for " << toMs(tick.duration) << " ms";
    EXPECT_EQ(tick.status, BT::NodeStatus::FAILURE);
    // Gives a goal sent by mistake time to reach the server before counting.
    std::this_thread::sleep_for(DELIVERY_SETTLE);
    EXPECT_EQ(this->server_->numGoals(), 0U) << "a goal was sent without its input";
}

// Regression: with no action server, the first tick fails without blocking.
TYPED_TEST(ActionNodeWithoutServerTest, UnavailableServerFailsFirstTickWithoutBlocking) {
    const TickOutcome tick = this->tickWithin(NON_BLOCKING_TICK_BUDGET);

    ASSERT_TRUE(tick.has_returned_in_budget)
        << "first tick blocked for " << toMs(tick.duration) << " ms, budget "
        << toMs(NON_BLOCKING_TICK_BUDGET) << " ms";
    EXPECT_EQ(tick.status, BT::NodeStatus::FAILURE);
}

}  // namespace

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
