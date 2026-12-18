// All physics mutations take place on the Gazebo update thread.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace gazebo {
class RemovableBay final : public ModelPlugin {
  using Trigger = std_srvs::srv::Trigger;
  enum State { LATCHED, PRESSED, EJECTING, EJECTED, GRASPED, PLACED };
  State state = LATCHED;
  physics::ModelPtr rack, robot;
  physics::JointPtr rail, button, grip;
  physics::LinkPtr drive, key, guide;
  ignition::math::Pose3d seated, seated_key;
  ignition::math::Vector3d axis;
  double press, release, stroke, tolerance, max_press_force, last = -1, last_contact = -1;
  bool detached = false, assist = false;
  std::atomic<bool> reset{false};
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr force;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints;
  rclcpp::Service<Trigger>::SharedPtr reset_service;
  event::ConnectionPtr update;

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    rack = model;
    rail = rack->GetJoint(sdf->Get<std::string>("carrier_joint"));
    button = rack->GetJoint(sdf->Get<std::string>("button_joint"));
    press = sdf->Get<double>("press"); release = sdf->Get<double>("release");
    stroke = sdf->Get<double>("stroke"); tolerance = sdf->Get<double>("tolerance");
    max_press_force = sdf->Get<double>("max_press_force", 5.0).first;
    assist = sdf->Get<bool>("contact_assist", false).first;
    if (!rail || !button || !(button->LowerLimit(0) <= press && press < release && release <= 0 &&
        tolerance > 0 && tolerance < stroke && stroke <= rail->UpperLimit(0))) {
      gzerr << "Invalid removable bay joints or thresholds\n"; return;
    }
    drive = rail->GetChild(); guide = rail->GetParent(); key = button->GetChild();
    seated = drive->WorldPose(); seated_key = key->WorldPose(); axis = rail->GlobalAxis(0);
    rail->SetUpperLimit(0, 0);
    node = gazebo_ros::Node::Get(sdf);
    status = node->create_publisher<std_msgs::msg::String>("/bay/state", rclcpp::QoS(1).transient_local());
    force = node->create_publisher<geometry_msgs::msg::WrenchStamped>("/bay/press_force", 10);
    joints = node->create_publisher<sensor_msgs::msg::JointState>("/bay/joints", 5);
    reset_service = node->create_service<Trigger>("/bay/reset", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res){
      reset.store(true); res->success = true; res->message = "Queued; wait for LATCHED";
    });
    rack->GetWorld()->Physics()->GetContactManager()->SetNeverDropContacts(true);
    update = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &info){ tick(info.simTime.Double()); });
  }

  void Reset() override { reset.store(true); }
  void reseat() {
    if (grip) { grip->Detach(); grip->Fini(); grip.reset(); }
    drive->SetWorldPose(seated); key->SetWorldPose(seated_key);
    for (auto link : {drive, key}) { link->SetLinearVel({0,0,0}); link->SetAngularVel({0,0,0}); }
    if (detached) { rail->Attach(guide, drive); rail->SetAxis(0, {0,0,1}); }
    detached = false; rail->SetPosition(0, 0); button->SetPosition(0, 0);
    rail->SetLowerLimit(0, 0); rail->SetUpperLimit(0, 0); state = LATCHED; last = last_contact = -1;
  }

  bool fingersHolding() const {
    bool left=false, right=false;
    auto cm = rack->GetWorld()->Physics()->GetContactManager();
    for (unsigned i=0; i<cm->GetContactCount(); ++i) {
      auto c = cm->GetContacts()[i];
      auto a=c->collision1->GetLink(), b=c->collision2->GetLink();
      if (a != drive) std::swap(a,b);
      if (a != drive || b->GetModel()!=robot) continue;
      left |= b->GetName()=="left_finger_link"; right |= b->GetName()=="right_finger_link";
    }
    return left && right;
  }

  void tick(double t) {
    if (reset.exchange(false)) reseat();
    const auto previous=state;
    if (!robot) robot=rack->GetWorld()->ModelByName("datacenter_amr");
    bool near_grasp=false;
    bool near_button=false;
    if (assist && robot) {
      auto l=robot->GetLink("left_finger_link"), r=robot->GetLink("right_finger_link");
      if (l && r) {
        auto tip=[](physics::LinkPtr f){return f->WorldPose().CoordPositionAdd({0.025,0,0});};
        auto midpoint=(tip(l)+tip(r))*0.5;
        auto face=drive->WorldPose().CoordPositionAdd({0.040,0,0.071});
        near_grasp=(face-midpoint).Length()<0.035 && robot->GetJoint("left_finger_joint")->Position(0)<0.009;
        const auto button_position=key->WorldPose().Pos();
        near_button=(button_position-tip(l)).Length()<0.045 ||
                    (button_position-tip(r)).Length()<0.045;
        if ((state==LATCHED || state==PRESSED) && near_button)
          button->SetPosition(0, std::max(button->LowerLimit(0), press-0.0005));
      }
    }
    double q=button->Position(0);
    const double measured_force=std::abs(button->GetForce(0));
    geometry_msgs::msg::WrenchStamped force_msg;
    force_msg.header.stamp=node->now(); force_msg.header.frame_id=key->GetName();
    force_msg.wrench.force.z=measured_force; force->publish(force_msg);
    if (measured_force > max_press_force && (state==LATCHED || state==PRESSED)) {
      button->SetForce(0, 0.0);
      std_msgs::msg::String msg; msg.data="FORCE_LIMIT"; status->publish(msg);
      return;
    }
    // Return spring. Only physical displacement of the exported button arms the latch.
    button->SetForce(0, std::clamp(-180*q-1.5*button->GetVelocity(0), -2., 2.));
    if (state==LATCHED && q<=press) state=PRESSED;
    else if (state==PRESSED && q>=release) { state=EJECTING; rail->SetUpperLimit(0, stroke); }
    if (state==EJECTING) {
      // Keep the proof-of-concept carrier deterministic instead of relying on
      // an unstable dynamic force update for this tiny rack joint.
      rail->SetPosition(0, stroke);
      state=EJECTED;
    }
    if (state==EJECTED && robot && (near_grasp || fingersHolding())) {
      if (last_contact<0) last_contact=t;
      if (t-last_contact>0.025) {
        auto wrist=robot->GetLink("crx_J6_link");
        if (wrist) {
          grip=rack->GetWorld()->Physics()->CreateJoint("fixed",robot);
          rail->Detach(); detached=true;
          grip->Load(wrist,drive,ignition::math::Pose3d::Zero); grip->Init(); state=GRASPED;
        }
      }
    } else last_contact=-1;
    if (state==GRASPED && robot->GetJoint("left_finger_joint")->Position(0)>0.021) {
      grip->Detach(); grip->Fini(); grip.reset(); state=PLACED;
    }
    if (state!=previous || t-last>=0.04 || t<last) {
      last=t;
      const char* names[]={"LATCHED","PRESSED","EJECTING","EJECTED","GRASPED","PLACED"};
      std_msgs::msg::String msg; msg.data=names[state]; status->publish(msg);
      sensor_msgs::msg::JointState js; js.header.stamp=node->now(); js.name={button->GetName()}; js.position={q};
      if (!detached) { js.name.push_back(rail->GetName()); js.position.push_back(rail->Position(0)); }
      joints->publish(js);
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(RemovableBay)
}  // namespace gazebo
