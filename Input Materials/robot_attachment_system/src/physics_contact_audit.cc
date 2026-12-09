// Read-only physics-step contact evidence, including explicit empty frames.
#include <chrono>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <vector>
#include <gz/plugin/RegisterMore.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>

namespace robot_attachment_system {
class PhysicsContactAudit final : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPostUpdate {
  struct Collision {
    gz::sim::Entity id;
    std::string name;
    unsigned observed{0};
  };
  struct Event {
    std::string a, b;
    bool attached;
    double first, last;
    unsigned count{0};
  };
  gz::transport::Node node;
  gz::transport::Node::Publisher publisher;
  std::vector<Collision> inventory;
  std::map<std::string, Event> events;
  uint64_t steps{0}, firstIteration{0};
  double firstTime{0};
 public:
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &,
      gz::sim::EntityComponentManager &, gz::sim::EventManager &) override {
    publisher = node.Advertise<gz::msgs::StringMsg>("/panda/physics/contact_frame");
  }
  void PostUpdate(const gz::sim::UpdateInfo &info,
      const gz::sim::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const double now = std::chrono::duration<double>(info.simTime).count();
    if (steps == 0) {
      firstTime = now;
      firstIteration = info.iterations;
      inventory.clear();
      ecm.Each<gz::sim::components::Collision, gz::sim::components::Name>(
        [&](const gz::sim::Entity &id, const auto *, const auto *) {
          auto ancestor = id;
          while (ancestor != gz::sim::kNullEntity) {
            const auto *model = ecm.Component<gz::sim::components::Model>(ancestor);
            const auto *name = ecm.Component<gz::sim::components::Name>(ancestor);
            if (model && name && (name->Data() == "panda" || name->Data() == "book_017")) {
              inventory.push_back({id, gz::sim::scopedName(id, ecm, "::", false), 0});
              break;
            }
            const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(ancestor);
            if (!parent) break;
            ancestor = parent->Data();
          }
          return true;
        });
    }
    bool attached = false;
    ecm.Each<gz::sim::components::DetachableJoint>(
      [&](const gz::sim::Entity &, const auto *joint) {
        const auto *name = ecm.Component<gz::sim::components::Name>(joint->Data().childLink);
        const auto *parent = ecm.Component<gz::sim::components::ParentEntity>(joint->Data().childLink);
        const auto *modelName = parent ? ecm.Component<gz::sim::components::Name>(parent->Data()) : nullptr;
        if (name && modelName && modelName->Data() == "book_017") attached = true;
        return true;
      });
    for (auto &collision : inventory) {
      const auto *data = ecm.Component<gz::sim::components::ContactSensorData>(collision.id);
      if (!data) continue;
      ++collision.observed;
      for (const auto &contact : data->Data().contact()) {
        auto a = gz::sim::scopedName(contact.collision1().id(), ecm, "::", false);
        auto b = gz::sim::scopedName(contact.collision2().id(), ecm, "::", false);
        if (a.empty()) a = contact.collision1().name();
        if (b.empty()) b = contact.collision2().name();
        if (a > b) std::swap(a, b);
        const auto key = a + "|" + b + (attached ? "|attached" : "|free");
        auto [it, inserted] = events.emplace(key, Event{a,b,attached,now,now,0});
        it->second.last = now;
        ++it->second.count;
      }
    }
    ++steps;
    if (steps < 50) return;
    std::ostringstream out;
    out << std::setprecision(17) << "{\"first_iteration\":" << firstIteration
        << ",\"last_iteration\":" << info.iterations << ",\"physics_step_count\":" << steps
        << ",\"first_sim_time_sec\":" << firstTime << ",\"last_sim_time_sec\":" << now
        << ",\"book_joint_present\":" << (attached ? "true" : "false") << ",\"inventory\":[";
    bool comma = false;
    for (const auto &c : inventory) {
      if (comma) out << ',';
      comma = true;
      out << "{\"collision_id\":" << c.id << ",\"name\":\"" << c.name
          << "\",\"observed_physics_steps\":" << c.observed << '}';
    }
    out << "],\"events\":[";
    comma = false;
    for (const auto &[key,e] : events) {
      if (comma) out << ',';
      comma = true;
      out << "{\"pair\":[\"" << e.a << "\",\"" << e.b
          << "\"],\"book_joint_present\":" << (e.attached ? "true" : "false")
          << ",\"first_sim_time_sec\":" << e.first << ",\"last_sim_time_sec\":" << e.last
          << ",\"contact_observations\":" << e.count << '}';
    }
    out << "]}";
    gz::msgs::StringMsg msg;
    msg.set_data(out.str());
    publisher.Publish(msg);
    steps = 0;
    events.clear();
  }
};
}
GZ_ADD_PLUGIN(robot_attachment_system::PhysicsContactAudit, gz::sim::System,
              robot_attachment_system::PhysicsContactAudit::ISystemConfigure,
              robot_attachment_system::PhysicsContactAudit::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(robot_attachment_system::PhysicsContactAudit,
                   "robot_attachment_system::PhysicsContactAudit")
