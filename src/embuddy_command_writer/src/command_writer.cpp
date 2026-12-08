// Isolation-only first implementation. No physical topic can be selected.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <time.h>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "interface_protocol/msg/body_vel_cmd.hpp"
#include "interface_protocol/msg/joint_state.hpp"
#include "interface_protocol/msg/joint_command.hpp"
#include "interface_protocol/msg/gamepad_keys.hpp"
#include "interface_protocol/msg/motion_state.hpp"
#include "embuddy_navigation_interfaces/msg/command_lease.hpp"

using Lease = embuddy_navigation_interfaces::msg::CommandLease;
static uint64_t mono() {
  timespec t{}; clock_gettime(CLOCK_MONOTONIC, &t);
  return static_cast<uint64_t>(t.tv_sec)*1000000000ULL+t.tv_nsec;
}
static bool env_is(const char *key, const char *value) {
  const auto p=std::getenv(key);return p && std::string(p)==value;
}
struct Observation {
  uint64_t at=0; bool valid=false;
  bool fresh(uint64_t now, uint64_t limit) const {return at && now>=at && now-at<=limit && valid;}
};

class Writer : public rclcpp::Node {
 public:
  Writer():Node("embuddy_isolated_command_writer", rclcpp::NodeOptions().enable_rosout(false)) {
    const auto dds=std::getenv("CYCLONEDDS_URI");
    if (!env_is("ROS_DOMAIN_ID","79") || !env_is("ROS_LOCALHOST_ONLY","1") || (dds && *dds))
      throw std::runtime_error("Only isolated ROS79 localhost with factory DDS config unset is implemented");
    session_=declare_parameter<std::string>("session_id","");
    if (session_.empty() || session_.size()>80) throw std::runtime_error("Explicit session_id required");
    const std::string prefix="/embuddy/command_shadow/";
    input_=prefix+"lease"; output_=prefix+"body_vel_cmd";
    // Topic remapping must not bypass isolation: validate resolved names before creating endpoints.
    for (auto name : {input_,output_,prefix+"status"}) {
      auto resolved=get_node_topics_interface()->resolve_topic_name(name);
      if (resolved!=name) throw std::runtime_error("Writer topic remapping is forbidden");
    }
    auto qos=rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    out_=create_publisher<interface_protocol::msg::BodyVelCmd>(output_,qos);
    status_=create_publisher<std_msgs::msg::String>(prefix+"status",10);
    lease_=create_subscription<Lease>(input_,qos,[this](Lease::ConstSharedPtr m){accept(*m);});
    pad_sub_=create_subscription<interface_protocol::msg::GamepadKeys>(prefix+"gamepad",qos,[this](interface_protocol::msg::GamepadKeys::ConstSharedPtr m){
      bool ok=m->hardware_connected && m->analog_states.size()>=4 && m->digital_states.size()>=1;
      for(auto x:m->analog_states) ok=ok && std::isfinite(x) && std::abs(x)<=.08;
      for(auto x:m->digital_states) ok=ok && x==0;
      pad_={mono(),ok}; if(armed_ && !ok) fault("manual_takeover_or_disconnected");
    });
    motion_sub_=create_subscription<interface_protocol::msg::MotionState>(prefix+"motion",qos,[this](interface_protocol::msg::MotionState::ConstSharedPtr m){
      motion_={mono(),m->current_motion_task=="rl_basic"};if(armed_ && !motion_.valid)fault("motion_mode_changed");
    });
    joint_sub_=create_subscription<interface_protocol::msg::JointState>(prefix+"joints",qos,[this](interface_protocol::msg::JointState::ConstSharedPtr m){
      q_=m->position;joints_={mono(),positions_ok(q_)};
      if(armed_ && !joints_.valid)fault("invalid_joint_feedback");
    });
    feedback_sub_=create_subscription<interface_protocol::msg::JointCommand>(prefix+"feedback",qos,[this](interface_protocol::msg::JointCommand::ConstSharedPtr m){
      desired_=m->position;feedback_={mono(),positions_ok(desired_)};
      if(armed_ && !feedback_.valid)fault("invalid_command_feedback");
    });
    odom_sub_=create_subscription<nav_msgs::msg::Odometry>(prefix+"odom",qos,[this](nav_msgs::msg::Odometry::ConstSharedPtr m){
      const auto &p=m->pose.pose.position;const auto &q=m->pose.pose.orientation;
      const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
      uint64_t stamp=static_cast<uint64_t>(m->header.stamp.sec)*1000000000ULL+m->header.stamp.nanosec;
      bool valid=m->header.stamp.sec>=0 && stamp>last_odom_stamp_ && m->header.frame_id=="shadow/odom" &&
        std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&std::isfinite(norm)&&norm>.9&&norm<1.1;
      last_odom_stamp_=stamp; odom_={mono(),valid};
    });
    cloud_sub_=create_subscription<sensor_msgs::msg::PointCloud2>(prefix+"cloud",qos,[this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){
      cloud_={mono(),m->header.frame_id=="shadow/odom" && m->width>0 && m->height>0 &&
        m->point_step>=12 && static_cast<uint64_t>(m->row_step)>=static_cast<uint64_t>(m->width)*m->point_step &&
        m->data.size()>=static_cast<uint64_t>(m->row_step)*m->height};
    });
    localization_sub_=create_subscription<std_msgs::msg::Bool>(prefix+"localization_valid",qos,[this](std_msgs::msg::Bool::ConstSharedPtr m){
      localization_={mono(),m->data};if(armed_ && !m->data)fault("localization_invalid");
    });
    timer_=create_wall_timer(std::chrono::milliseconds(10),[this](){tick();});
  }
 private:
  static bool positions_ok(const std::vector<double>&q) {
    return q.size()==43 && std::all_of(q.begin(),q.end(),[](double x){return std::isfinite(x);});
  }
  void fault(const std::string &s) { if(fault_.empty())fault_=s; }
  std::string gate(uint64_t now) const {
    for(const auto &pair:std::initializer_list<std::pair<const Observation*,const char*>>{
        {&pad_,"gamepad"},{&joints_,"joints"},{&feedback_,"feedback"},{&odom_,"odom"},{&cloud_,"cloud"},{&localization_,"localization"}})
      if(!pair.first->fresh(now,200000000ULL)) return std::string("invalid_or_stale_")+pair.second;
    if(!motion_.fresh(now,700000000ULL))return "invalid_or_stale_motion";
    for(auto i:{12,41,42}) if(std::abs(desired_[i])>.03 || std::abs(q_[i]-desired_[i])>.03)return "head_or_waist_not_neutral";
    return "";
  }
  void accept(const Lease &m) {
    const auto now=mono();
    if(!fault_.empty())return;
    if(armed_ && now>=deadline_) {fault("lease_expired");return;}
    if(m.session_id!=session_) {if(armed_)fault("unexpected_session");return;}
    if(!m.sequence || m.sequence<=sequence_) {fault("replayed_sequence");return;}
    sequence_=m.sequence;
    if(!m.valid_for_ms || m.valid_for_ms>250 || m.issued_monotonic_ns>now ||
       now-m.issued_monotonic_ns>static_cast<uint64_t>(m.valid_for_ms)*1000000ULL) {fault("invalid_or_expired_lease");return;}
    for(size_t i=0;i<3;++i) if(!std::isfinite(m.body_command[i]) || std::abs(m.body_command[i])>(i==2?.5:1.)) {fault("invalid_command");return;}
    if(!m.controller_ready) {if(armed_)fault("controller_not_ready");return;}
    if(!armed_) {if(!gate(now).empty())return; armed_=true;}
    issued_=m.issued_monotonic_ns;deadline_=issued_+static_cast<uint64_t>(m.valid_for_ms)*1000000ULL;
    command_=m.body_command;
  }
  void tick() {
    const auto now=mono();
    const double gap=previous_?static_cast<double>(now-previous_)*1e-9:0.;previous_=now;
    if(armed_)max_gap_=std::max(max_gap_,gap);
    if(armed_ && gap>.08)fault("writer_deadline");
    if(armed_ && now>=deadline_)fault("lease_expired");
    auto reason=gate(now);if(armed_ && !reason.empty())fault(reason);
    // Independent graph gate; synthetic only. No claim of production arbitration.
    if(now-last_graph_>100000000ULL) {
      last_graph_=now;
      if(armed_ && count_publishers(input_)!=1)fault("controller_graph_changed");
      if(armed_ && count_publishers(output_)!=1)fault("writer_graph_changed");
    }
    interface_protocol::msg::BodyVelCmd out;out.header.stamp=this->now();out.header.frame_id="shadow/body";
    const bool moving=armed_ && fault_.empty();
    out.linear_velocity={moving?command_[0]:0.,moving?command_[1]:0.};out.yaw_velocity=moving?command_[2]:0.;
    out_->publish(out);++published_;
    if(now-last_status_>50000000ULL) {
      last_status_=now;
      std::ostringstream s;s<<"{\"armed\":"<<(armed_?"true":"false")<<",\"state\":\""<<(!fault_.empty()?"FAULT":armed_?"ACTIVE":"WAITING")
        <<"\",\"reason\":\""<<(!fault_.empty()?fault_:reason)<<"\",\"sequence\":"<<sequence_<<",\"published\":"<<published_
        <<",\"command_age_sec\":"<<(issued_?static_cast<double>(now-issued_)*1e-9:0.)<<",\"max_publish_gap_sec\":"<<max_gap_
        <<",\"physical_output_enabled\":false}";
      std_msgs::msg::String msg;msg.data=s.str();status_->publish(msg);
    }
  }
  std::string session_,input_,output_,fault_;
  Observation pad_,motion_,joints_,feedback_,odom_,cloud_,localization_;
  std::vector<double> q_,desired_;std::array<double,3>command_{};
  bool armed_=false;uint64_t sequence_=0,issued_=0,deadline_=0,previous_=0,last_status_=0,last_graph_=0,published_=0,last_odom_stamp_=0;
  double max_gap_=0.;
  rclcpp::Publisher<interface_protocol::msg::BodyVelCmd>::SharedPtr out_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Subscription<Lease>::SharedPtr lease_;
  rclcpp::Subscription<interface_protocol::msg::GamepadKeys>::SharedPtr pad_sub_;
  rclcpp::Subscription<interface_protocol::msg::MotionState>::SharedPtr motion_sub_;
  rclcpp::Subscription<interface_protocol::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<interface_protocol::msg::JointCommand>::SharedPtr feedback_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr localization_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc,char**argv) {
  rclcpp::init(argc,argv);
  try{auto writer=std::make_shared<Writer>();rclcpp::spin(writer);}
  catch(const std::exception&e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 2;}
  rclcpp::shutdown();return 0;
}
