// All physics mutations take place on the Gazebo update thread.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/ode/ODECollision.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <datacenter_server_control/srv/check_press_clearance.hpp>

namespace gazebo {
class RemovableBay final : public ModelPlugin {
  using Trigger = std_srvs::srv::Trigger;
  using Clearance = datacenter_server_control::srv::CheckPressClearance;
  enum State { LATCHED, PRESSED, EJECTING, EJECTED, GRASPED, PLACED, FORCE_LIMIT, CONTACT_STOP };
  State state = LATCHED;
  physics::ModelPtr rack, robot;
  physics::JointPtr rail, button, grip;
  physics::LinkPtr drive, key;
  sdf::ElementPtr rail_spec;
  ignition::math::Pose3d seated, seated_key;
  ignition::math::Vector3d axis;
  double press, release, stroke, tolerance, max_press_force, last = -1, last_contact = -1;
  bool assist = false, selected = false;
  double retract_force;
  std::string contact_reason = "CLEAR";
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr contact_status;
  std::atomic<bool> reset{false};
  std::atomic<bool> active{true};
  bool button_enabled = true;
  double button_travel = 0;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr selection;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr force;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints;
  rclcpp::Service<Trigger>::SharedPtr reset_service;
  rclcpp::Service<Trigger>::SharedPtr eject_service;
  rclcpp::Service<Clearance>::SharedPtr clearance_service;
  std::atomic<bool> eject_request{false};
  event::ConnectionPtr update;

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    rack = model;
    rail = rack->GetJoint(sdf->Get<std::string>("carrier_joint"));
    button = rack->GetJoint(sdf->Get<std::string>("button_joint"));
    press = sdf->Get<double>("press"); release = sdf->Get<double>("release");
    stroke = sdf->Get<double>("stroke"); tolerance = sdf->Get<double>("tolerance");
    max_press_force = sdf->Get<double>("max_press_force", 5.0).first;
    assist = sdf->Get<bool>("contact_assist", false).first;
    selected = sdf->HasElement("bay_id");
    retract_force = sdf->Get<double>("retract_force", 0.8).first;
    if (selected && !(retract_force > 0 && retract_force < max_press_force)) {
      gzerr << "Invalid selected-bay retract force\n"; return;
    }
    if (!rail || !button || !(button->LowerLimit(0) <= press && press < release && release <= 0 &&
        tolerance > 0 && tolerance < stroke && stroke <= rail->UpperLimit(0))) {
      gzerr << "Invalid removable bay joints or thresholds\n"; return;
    }
    rail_spec = rail->GetSDF()->Clone();
    drive = rail->GetChild(); key = button->GetChild();
    seated = drive->WorldPose(); seated_key = key->WorldPose(); axis = rail->GlobalAxis(0);
    rail->SetUpperLimit(0, 0);
    node = gazebo_ros::Node::Get(sdf);
    if (sdf->Get<bool>("dashboard_selection", false).first) {
      const int bay_id = sdf->Get<int>("bay_id");
      button_travel = button->LowerLimit(0);
      active.store(false);
      selection = node->create_subscription<std_msgs::msg::Int32>(
        "/dashboard/hdd/selected_bay", rclcpp::QoS(1).transient_local(),
        [this, bay_id](std_msgs::msg::Int32::SharedPtr msg) { active.store(msg->data == bay_id); });
    }
    auto prefix = selected ? "/bay/id_" + std::to_string(sdf->Get<int>("bay_id")) : "/bay";
    if (selected) contact_status = node->create_publisher<std_msgs::msg::String>(prefix+"/contact_status", 10);
    if (selected) clearance_service = node->create_service<Clearance>(prefix+"/check_clearance",
      [this](Clearance::Request::SharedPtr req, Clearance::Response::SharedPtr res) {
        res->detail = checkClearance(*req);
        res->clear = res->detail.empty();
      });
    status = node->create_publisher<std_msgs::msg::String>(prefix+"/state", rclcpp::QoS(1).transient_local());
    force = node->create_publisher<geometry_msgs::msg::WrenchStamped>(prefix+"/press_force", 10);
    joints = node->create_publisher<sensor_msgs::msg::JointState>(prefix+"/joints", 5);
    reset_service = node->create_service<Trigger>(prefix+"/reset", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res){
      reset.store(true); res->success = true; res->message = "Queued; wait for LATCHED";
    });
    eject_service = node->create_service<Trigger>(prefix+"/eject", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res){
      eject_request.store(true);
      res->success = true;
      res->message = "Ejection queued; wait for EJECTED";
    });
    rack->GetWorld()->Physics()->GetContactManager()->SetNeverDropContacts(true);
    update = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &info){ tick(info.simTime.Double()); });
  }

  void Reset() override { reset.store(true); }

  // Sweep the actual two finger collision boxes at a fixed jaw opening and roll.
  // The temporary ODE box is not in any space: it cannot apply a contact force.
  std::string checkClearance(const Clearance::Request &req) {
    auto physics = rack->GetWorld()->Physics();
    boost::recursive_mutex::scoped_lock lock(*physics->GetPhysicsUpdateMutex());
    physics->InitForThread();
    auto arm = rack->GetWorld()->ModelByName("datacenter_amr");
    if (!arm || physics->GetType() != "ode") return "Gazebo ODE arm unavailable";
    const auto &p = req.pad_contact.position;
    const auto &q = req.pad_contact.orientation;
    ignition::math::Quaterniond orientation(q.w,q.x,q.y,q.z);
    if (!std::isfinite(p.x+p.y+p.z) || !orientation.IsFinite() ||
        std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) > 1e-4 ||
        !(req.standoff >= 0.01 && req.standoff <= 0.31)) return "Invalid clearance pose";
    const auto goal = arm->WorldPose() * ignition::math::Pose3d({p.x,p.y,p.z},orientation);
    auto left = arm->GetLink("left_finger_link");
    if (!left) return "Missing left finger";
    const double length = req.standoff - press;
    const double margin = 0.0005;  // Include 0.5 mm around the swept finger volume.
    for (auto name : {"left_finger_link", "right_finger_link"}) {
      auto finger = arm->GetLink(name);
      if (!finger || finger->GetCollisions().size()!=1) return "Missing finger collision box";
      auto collision = finger->GetCollisions().front();
      auto shape = boost::dynamic_pointer_cast<physics::BoxShape>(collision->GetShape());
      if (!shape) return "Unsupported finger geometry";
      auto size = shape->Size();
      auto relative = left->WorldPose().Inverse() * collision->WorldPose();
      // Both parallel finger boxes are aligned with TCP axes in parallel_gripper.xacro.
      if (relative.Rot().Euler().Length()>0.001) return "Finger axes are not parallel";
      auto center = relative.Pos();
      center.X() += -size.X()/2 - req.standoff + length/2;
      auto world_center = goal.CoordPositionAdd(center);
      auto box = dCreateBox(nullptr, size.X()+length+2*margin, size.Y()+2*margin, size.Z()+2*margin);
      dQuaternion quat = {goal.Rot().W(),goal.Rot().X(),goal.Rot().Y(),goal.Rot().Z()};
      dGeomSetQuaternion(box,quat);
      dGeomSetPosition(box,world_center.X(),world_center.Y(),world_center.Z());
      std::string hit;
      for (const auto &part : rack->GetLinks()) {
        if (finger==left && part==key) continue;
        for (const auto &obstacle : part->GetCollisions()) {
          auto ode = boost::dynamic_pointer_cast<physics::ODECollision>(obstacle);
          dContactGeom contact;
          if (!ode || !ode->GetCollisionId() ||
              dCollide(box,ode->GetCollisionId(),1,&contact,sizeof(contact))) {
            hit = finger->GetName()+" sweep obstructed by "+obstacle->GetScopedName();
            break;
          }
        }
        if (!hit.empty()) break;
      }
      dGeomDestroy(box);
      if (!hit.empty()) return hit;
    }
    return "";
  }
  void reseat() {
    contact_reason = "CLEAR";
    if (grip) { grip->Detach(); grip->Fini(); grip.reset(); }
    drive->SetWorldPose(seated); key->SetWorldPose(seated_key);
    for (auto link : {drive, key}) { link->SetLinearVel({0,0,0}); link->SetAngularVel({0,0,0}); }
    if (!rail) {
      rail = rack->CreateJoint(rail_spec->Clone());
      if (!rail) {
        gzerr << "Could not restore HDD carrier joint\n";
        state = CONTACT_STOP;
        contact_reason = "Carrier joint unavailable";
        return;
      }
      rail->Init();
    }
    rail->SetPosition(0, 0); button->SetPosition(0, 0);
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

  double rackContacts(std::string &unexpected) const {
    double total = 0;
    auto cm = rack->GetWorld()->Physics()->GetContactManager();
    for (unsigned i=0; i<cm->GetContactCount(); ++i) {
      auto c = cm->GetContacts()[i];
      auto a=c->collision1->GetLink(), b=c->collision2->GetLink();
      if (a->GetModel()!=rack) std::swap(a,b);
      if (a->GetModel()!=rack || b->GetModel()!=robot || !c->count) continue;
      if (a!=key || b->GetName()!="left_finger_link") {
        unexpected = c->collision1->GetScopedName()+" <-> "+c->collision2->GetScopedName();
        continue;
      }
      for (int j=0; j<c->count; ++j) total += c->wrench[j].body1Force.Length();
    }
    return total;
  }

  bool fingersClear() const {
    if (!robot) return false;
    for (auto name : {"left_finger_link", "right_finger_link"}) {
      auto finger = robot->GetLink(name);
      // Include the finger's half length; require clearance along the ejection axis.
      if (!finger || (finger->WorldPose().Pos()-seated_key.Pos()).Dot(axis)<stroke+0.04)
        return false;
    }
    return true;
  }

  void tick(double t) {
    if (reset.exchange(false)) reseat();
    const bool eject_requested = eject_request.exchange(false);
    // Other bays stay latched. In particular, their contact monitors must
    // not interpret a planned press on the selected bay as a rack collision.
    if (selection) {
      const bool enabled = active.load();
      if (enabled != button_enabled) {
        button->SetLowerLimit(0, enabled ? button_travel : 0);
        button_enabled = enabled;
      }
      if (!enabled) return;
    }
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
    std::string unexpected;
    const double measured_force=selected ? rackContacts(unexpected) : std::abs(button->GetForce(0));
    geometry_msgs::msg::WrenchStamped force_msg;
    force_msg.header.stamp=node->now(); force_msg.header.frame_id=key->GetName();
    force_msg.wrench.force.z=measured_force; force->publish(force_msg);
    if (measured_force > max_press_force && (state==LATCHED || state==PRESSED)) {
      if (selected) { state=FORCE_LIMIT; contact_reason="Pad hard force limit"; }
      button->SetForce(0, 0.0);
      std_msgs::msg::String msg; msg.data="FORCE_LIMIT"; status->publish(msg);
      return;
    }
    // Return spring. Only physical displacement of the exported button arms the latch.
    button->SetForce(0, std::clamp(-180*q-1.5*button->GetVelocity(0), -2., 2.));
    if (selected && !unexpected.empty() && (state==LATCHED || state==PRESSED)) {
      state=CONTACT_STOP; contact_reason=unexpected;
    }
    else if (state==LATCHED && q<=press && (!selected || measured_force>0)) state=PRESSED;
    else if (selected && state==LATCHED && measured_force>=retract_force) {
      state=CONTACT_STOP; contact_reason="Pad force before 2 mm press: "+std::to_string(measured_force)+" N";
    }
    else if (state==PRESSED && q>=release && (!selected || fingersClear())) {
      state=EJECTING; rail->SetUpperLimit(0, stroke);
    }
    // A contact stop means the button was not pressed far enough to enter
    // PRESSED. Once the arm is verified clear, allow an explicit eject.
    if (eject_requested && rail && state==CONTACT_STOP && q>=release && fingersClear()) {
      state=EJECTING; rail->SetUpperLimit(0, stroke);
    }
    if (state==EJECTING) {
      // Keep the proof-of-concept carrier deterministic instead of relying on
      // an unstable dynamic force update for this tiny rack joint.
      rail->SetPosition(0, stroke);
      if (std::abs(rail->Position(0)-stroke)<=tolerance) state=EJECTED;
    }
    // The selected demo bay follows the same attachment path as the
    // unselected bays.  `selected` only controls which bay publishes the
    // public demo feedback namespace; it must not prevent the HDD from being
    // attached after a successful ejection.
    if (state==EJECTED && robot && (near_grasp || fingersHolding())) {
      if (last_contact<0) last_contact=t;
      if (t-last_contact>0.025) {
        auto wrist=robot->GetLink("crx_J6_link");
        if (wrist) {
          // Unregister the slider from the model before ODE steps again.
          // Detach alone leaves a bodyless slider available to joint readers.
          if (rack->RemoveJoint(rail->GetName())) {
            rail.reset();
            // Create this after finalizing the rail: Gazebo 11.10 clears
            // Joint's shared SDF template when a joint is finalized.
            grip=rack->GetWorld()->Physics()->CreateJoint("fixed",robot);
          }
          if (grip) {
            grip->Load(wrist,drive,ignition::math::Pose3d::Zero);
            grip->Init();
            state=GRASPED;
          } else {
            state=CONTACT_STOP;
            contact_reason="Could not transfer HDD from rail to wrist";
          }
        }
      }
    } else last_contact=-1;
    if (state==GRASPED && robot->GetJoint("left_finger_joint")->Position(0)>0.021) {
      grip->Detach(); grip->Fini(); grip.reset(); state=PLACED;
    }
    if (state!=previous || t-last>=0.04 || t<last) {
      last=t;
      const char* names[]={"LATCHED","PRESSED","EJECTING","EJECTED","GRASPED","PLACED","FORCE_LIMIT","CONTACT_STOP"};
      if (selected) {
        std_msgs::msg::String contact; contact.data=contact_reason; contact_status->publish(contact);
        if (state!=previous && state==CONTACT_STOP) gzwarn << "Press interrupted: " << contact_reason << "\n";
      }
      std_msgs::msg::String msg; msg.data=names[state]; status->publish(msg);
      sensor_msgs::msg::JointState js; js.header.stamp=node->now(); js.name={button->GetName()}; js.position={q};
      if (rail) { js.name.push_back(rail->GetName()); js.position.push_back(rail->Position(0)); }
      joints->publish(js);
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(RemovableBay)
}  // namespace gazebo
