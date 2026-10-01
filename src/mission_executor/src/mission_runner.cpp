#include <atomic>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <mutex>
#include <thread>
#include <behaviortree_ros2/tree_execution_server.hpp>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <flight_interfaces/msg/flight_state.hpp>
#include <flight_interfaces/msg/mission_state.hpp>
#include <flight_interfaces/msg/bt_transition.hpp>
#include <flight_interfaces/srv/finish_execution.hpp>

using namespace std::chrono_literals;
using FlightState=flight_interfaces::msg::FlightState;
class TransitionLogger : public BT::StatusChangeLogger {
public:
  TransitionLogger(const BT::Tree& tree,rclcpp::Node::SharedPtr node,
                   rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr publisher,
                   std::string id,std::string name)
    : StatusChangeLogger(tree.rootNode()),node_(node),id_(id),tree_(name),pub_(std::move(publisher)) {}
  void callback(BT::Duration,const BT::TreeNode& node,BT::NodeStatus previous,BT::NodeStatus current) override {
    flight_interfaces::msg::BTTransition msg;
    msg.header.stamp=node_->now(); msg.execution_id=id_; msg.tree=tree_;
    msg.node_uid=node.UID(); msg.node_name=node.name();
    msg.previous_status=BT::toStr(previous); msg.status=BT::toStr(current); pub_->publish(msg);
    RCLCPP_INFO(node_->get_logger(),"BT %s %u %s: %s -> %s",id_.c_str(),msg.node_uid,msg.node_name.c_str(),msg.previous_status.c_str(),msg.status.c_str());
  }
  void flush() override {}
private:
  rclcpp::Node::SharedPtr node_; std::string id_,tree_;
  rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr pub_;
};
class MissionExecutor : public BT::TreeExecutionServer {
public:
  explicit MissionExecutor(const rclcpp::Node::SharedPtr& node):TreeExecutionServer(node) {
    mission_=node->declare_parameter<std::string>("mission","Waypoint");
    deadline_s_=node->declare_parameter<double>("mission_timeout_s",300.0);
    recovery_s_=node->declare_parameter<double>("recovery_timeout_s",65.0);
    for(const auto& [key,value]:std::vector<std::pair<std::string,double>>{{"takeoff_m",2},{"x",2},{"y",0},{"z",2},{"route_x",0},{"route_y",2},{"route_z",2},{"tolerance_m",.35},{"hold_s",2},{"timeout_s",90}})
      values_.emplace_back(key,node->declare_parameter<double>(key,value));
    sub_=node->create_subscription<FlightState>("/flight/state",10,[this](FlightState::SharedPtr msg){
      std::lock_guard<std::mutex> lock(mutex_); state_=*msg; state_at_=std::chrono::steady_clock::now(); cv_.notify_all();
    });
    pub_=node->create_publisher<flight_interfaces::msg::MissionState>("/mission/state",rclcpp::QoS(1).transient_local());
    // Advertise before execution so pre-existing observers discover the endpoint
    // before the first tick. The per-run logger owns identity, not endpoint lifetime.
    transitions_=node->create_publisher<flight_interfaces::msg::BTTransition>("/mission/transitions",100);
    client_group_=node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    finish_=node->create_client<flight_interfaces::srv::FinishExecution>("/flight/finish_execution",rmw_qos_profile_services_default,client_group_);
  }
protected:
  bool onGoalReceived(const std::string& name,const std::string& payload) override {
    if(name!=mission_ || !payload.empty()) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if(busy_ || !state_.ready || std::chrono::steady_clock::now()-state_at_>3s) return false;
    busy_=true; id_="run-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    started_=std::chrono::steady_clock::now(); publish("accepted","checking execution ownership"); return true;
  }
  void onTreeCreated(BT::Tree& tree) override {
    auto board=tree.subtrees.front()->blackboard;
    board->set("execution_id",id_);
    for(const auto& [key,value]:values_) board->set(key,value);
    logger_=std::make_unique<TransitionLogger>(tree,node(),transitions_,id_,treeName());
    publish("running","tree created");
  }
  std::optional<BT::NodeStatus> onLoopAfterTick(BT::NodeStatus status) override {
    if(std::chrono::steady_clock::now()-started_>std::chrono::duration<double>(deadline_s_))
      return BT::NodeStatus::FAILURE;
    if(status==BT::NodeStatus::SUCCESS) {
      auto request=std::make_shared<flight_interfaces::srv::FinishExecution::Request>();
      request->execution_id=id_; request->success=true; request->reason="tree finished";
      if(!finish_->service_is_ready()) {
        RCLCPP_WARN(node()->get_logger(),"Execution %s: completion service unavailable",id_.c_str());
        return BT::NodeStatus::FAILURE;
      }
      auto future=finish_->async_send_request(request);
      if(future.wait_for(3s)!=std::future_status::ready) {
        RCLCPP_WARN(node()->get_logger(),"Execution %s: completion service deadline expired",id_.c_str());
        return BT::NodeStatus::FAILURE;
      }
      auto reply=future.get();
      if(!reply->safe) {
        RCLCPP_WARN(node()->get_logger(),"Execution %s: completion accepted=%d safe=%d: %s",
                    id_.c_str(),reply->accepted,reply->safe,reply->message.c_str());
        return BT::NodeStatus::FAILURE;
      }
    }
    return std::nullopt;
  }
  std::optional<std::string> onTreeExecutionCompleted(BT::NodeStatus status,bool cancelled) override {
    publish("recovering","confirming landed and disarmed before releasing execution");
    auto req=std::make_shared<flight_interfaces::srv::FinishExecution::Request>();
    req->execution_id=id_; req->success=status==BT::NodeStatus::SUCCESS&&!cancelled;
    req->reason=cancelled?"mission cancelled":"mission completed or failed";
    bool confirmed=false;
    if(finish_->wait_for_service(2s)) {
      auto future=finish_->async_send_request(req);
      if(future.wait_for(3s)==std::future_status::ready) {
        auto reply=future.get(); confirmed=reply->safe;
      }
    }
    std::unique_lock<std::mutex> lock(mutex_);
    if(!confirmed) confirmed=cv_.wait_for(lock,std::chrono::duration<double>(recovery_s_),[this]{
      return state_.landed&&!state_.armed&&!state_.recovering&&!state_.fault
        &&std::chrono::steady_clock::now()-state_at_<3s;
    });
    // Recovery can finish after the original completion request. Release its context.
    lock.unlock();
    if(confirmed && finish_->service_is_ready()) {
      auto future=finish_->async_send_request(req);
      if(future.wait_for(3s)!=std::future_status::ready) confirmed=false;
      else { auto reply=future.get(); confirmed=reply->safe || !reply->accepted; }
    }
    const std::string detail=confirmed?"landed and disarmed confirmed":"recovery unconfirmed; restart simulation";
    publish(confirmed?(cancelled?"cancelled":status==BT::NodeStatus::SUCCESS?"succeeded":"failed"):"recovery_unconfirmed",detail);
    logger_.reset(); busy_=false; return detail;
  }
  std::optional<std::string> onLoopFeedback() override {return id_+" running "+treeName();}
private:
  void publish(const std::string& state,const std::string& detail) {
    flight_interfaces::msg::MissionState msg;msg.header.stamp=node()->now();msg.execution_id=id_;msg.mission=mission_;msg.state=state;msg.detail=detail;pub_->publish(msg);
  }
  std::atomic<bool> busy_{false}; std::string id_,mission_;
  double deadline_s_,recovery_s_;
  std::vector<std::pair<std::string,double>> values_;
  std::chrono::steady_clock::time_point started_,state_at_;
  std::mutex mutex_;std::condition_variable cv_;FlightState state_;
  std::unique_ptr<TransitionLogger> logger_;
  rclcpp::Subscription<FlightState>::SharedPtr sub_;
  rclcpp::Publisher<flight_interfaces::msg::MissionState>::SharedPtr pub_;
  rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr transitions_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<flight_interfaces::srv::FinishExecution>::SharedPtr finish_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  auto node=std::make_shared<rclcpp::Node>("mission_executor");
  auto server=std::make_shared<MissionExecutor>(node);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),4);
  executor.add_node(node);executor.spin();rclcpp::shutdown();return 0;
}
