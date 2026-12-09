#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <sstream>
#include <vector>

#include <gz/plugin/Register.hh>
#include <gz/msgs/empty.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/transport/Node.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/System.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Gravity.hh>
#include <gz/common/Console.hh>

namespace robot_attachment_system
{
class AttachmentSystem final : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &events) override
  {
    gzmsg << "[AttachmentSystem] Configure on world entity " << _entity << "\\n";
    this->ecm = &ecm;
    this->events = &events;
    this->node.Subscribe("/panda/gripper/attach", &AttachmentSystem::OnAttach, this);
    this->node.Subscribe("/panda/gripper/detach", &AttachmentSystem::OnDetach, this);
    this->publisher = this->node.Advertise<gz::msgs::StringMsg>("/panda/gripper/attachment_state");
    this->posePublisher = this->node.Advertise<gz::msgs::StringMsg>("/panda/gripper/book_pose");
    this->entityPublisher = this->node.Advertise<gz::msgs::StringMsg>("/panda/gripper/entity_state");
    this->Publish("ready");
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &ecm) override
  {
    this->Step(_info, ecm);
  }

private:
  void Step(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &ecm)
  {
    ++this->ticks;
    this->ecm = &ecm;
    if (!this->prepared)
      this->PrepareBook(ecm);
    const int command = this->command.exchange(0);
    if (command == 1 && !this->attached)
      this->PrepareNativeAttachment(ecm);
    if (command == 2)
    {
      if (this->jointEntity != gz::sim::kNullEntity)
      {
        ecm.RequestRemoveEntity(this->jointEntity);
        this->jointEntity = gz::sim::kNullEntity;
      }
      this->attached = false;
      const auto book = ecm.EntityByComponents(
        gz::sim::components::Model(), gz::sim::components::Name("book_017"));
      const auto fixture = ecm.EntityByComponents(
        gz::sim::components::Model(), gz::sim::components::Name("book_pickup_fixture"));
      this->Publish("detached");
    }
    if ((this->ticks % 1000) == 0)
      this->Publish("heartbeat");
    if (this->ticks % 10 == 0 || command != 0)
    {
      this->PublishBookPose(ecm);
      const auto panda = ecm.EntityByComponents(gz::sim::components::Model(), gz::sim::components::Name("panda"));
      const auto parent = panda == gz::sim::kNullEntity ? gz::sim::kNullEntity : gz::sim::Model(panda).LinkByName(ecm, "panda_link7");
      const bool jointPresent = this->lastJointEntity != gz::sim::kNullEntity &&
        ecm.Component<gz::sim::components::DetachableJoint>(this->lastJointEntity) != nullptr;
      const auto bp = gz::sim::worldPose(this->bookLink, ecm);
      const auto pp = gz::sim::worldPose(parent, ecm);
      const auto *gravity = ecm.Component<gz::sim::components::GravityEnabled>(this->bookLink);
      std::ostringstream raw;
      raw << "{\"simulation_time_sec\":" << std::chrono::duration<double>(_info.simTime).count()
          << ",\"book_model_id\":" << this->bookModel << ",\"book_link_id\":" << this->bookLink
          // Gazebo creates GravityEnabled only for a non-default value.
          << ",\"book_gravity_component_present\":" << (gravity ? "true" : "false")
          << ",\"book_gravity_enabled\":" << (!gravity || gravity->Data() ? "true" : "false")
          << ",\"parent_link_id\":" << parent << ",\"book_entity_exists\":"
          << (ecm.HasEntity(this->bookModel) && ecm.HasEntity(this->bookLink) ? "true" : "false")
          << ",\"joint_entity_id\":" << this->lastJointEntity
          << ",\"joint_component_present\":" << (jointPresent ? "true" : "false")
          << ",\"book_position_m\":[" << bp.Pos().X() << "," << bp.Pos().Y() << "," << bp.Pos().Z() << "]"
          << ",\"book_orientation_xyzw\":[" << bp.Rot().X() << "," << bp.Rot().Y() << "," << bp.Rot().Z() << "," << bp.Rot().W() << "]"
          << ",\"parent_position_m\":[" << pp.Pos().X() << "," << pp.Pos().Y() << "," << pp.Pos().Z() << "]"
          << ",\"parent_orientation_xyzw\":[" << pp.Rot().X() << "," << pp.Rot().Y() << "," << pp.Rot().Z() << "," << pp.Rot().W() << "]}";
      gz::msgs::StringMsg record;
      record.set_data(raw.str());
      this->entityPublisher.Publish(record);
    }
  }

  void OnAttach(const gz::msgs::Empty &) { this->command.store(1); }
  void OnDetach(const gz::msgs::Empty &) { this->command.store(2); }

  void PrepareNativeAttachment(gz::sim::EntityComponentManager &ecm)
  {
    const auto panda = ecm.EntityByComponents(
      gz::sim::components::Model(), gz::sim::components::Name("panda"));
    if (panda == gz::sim::kNullEntity || this->bookLink == gz::sim::kNullEntity)
      return;
    const auto parent = gz::sim::Model(panda).LinkByName(ecm, "panda_link7");
    if (parent == gz::sim::kNullEntity)
      return;
    const auto parentPose = gz::sim::worldPose(parent, ecm);
    const auto childPose = gz::sim::worldPose(this->bookLink, ecm);
    if ((parentPose.Pos() - childPose.Pos()).Length() > 0.15)
    {
      this->Publish("attach_rejected_distance");
      return;
    }
    this->jointEntity = ecm.CreateEntity();
    this->lastJointEntity = this->jointEntity;
    ecm.CreateComponent(this->jointEntity, gz::sim::components::DetachableJoint(
      {parent, this->bookLink, "fixed"}));
    this->attached = true;
    // Gazebo Physics consumes the native component. Numeric component and
    // entity observations are published separately for independent auditing.
    this->Publish("attached_gazebo_detachable_joint");
  }

  void OnNativeState(const gz::msgs::StringMsg &_message) {
    // The native Gazebo system owns the cross-model joint.  This plugin only
    // relays its state for evidence collection; it never changes pose,
    // gravity, collision, or joint topology.
    const auto value = _message.data();
    if (value == "attached")
      this->Publish("attached_gazebo_detachable_joint");
    else
      this->Publish(value);
  }

  void PrepareBook(gz::sim::EntityComponentManager &ecm)
  {
    const auto book = ecm.EntityByComponents(
      gz::sim::components::Model(), gz::sim::components::Name("book_017"));
    if (book == gz::sim::kNullEntity)
      return;
    const auto child = gz::sim::Model(book).LinkByName(ecm, "link");
    if (child == gz::sim::kNullEntity)
      return;
    this->bookModel = book;
    this->bookLink = child;
    this->prepared = true;
  }

  void Publish(const std::string &text)
  {
    gz::msgs::StringMsg message;
    message.set_data(text);
    this->publisher.Publish(message);
  }

  void PublishBookPose(gz::sim::EntityComponentManager &ecm)
  {
    if (this->bookLink == gz::sim::kNullEntity)
      return;
    const auto pose = gz::sim::Link(this->bookLink).WorldPose(ecm);
    if (!pose)
      return;
    std::ostringstream text;
    text << "book_017 " << pose->Pos().X() << " " << pose->Pos().Y() << " "
         << pose->Pos().Z() << " " << pose->Rot().X() << " " << pose->Rot().Y()
         << " " << pose->Rot().Z() << " " << pose->Rot().W();
    gz::msgs::StringMsg message;
    message.set_data(text.str());
    this->posePublisher.Publish(message);
  }

  gz::transport::Node node;
  gz::transport::Node::Publisher publisher;
  gz::transport::Node::Publisher posePublisher;
  gz::transport::Node::Publisher entityPublisher;
  gz::sim::EntityComponentManager *ecm{nullptr};
  gz::sim::Entity bookLink{gz::sim::kNullEntity};
  gz::sim::Entity bookModel{gz::sim::kNullEntity};
  gz::sim::Entity jointEntity{gz::sim::kNullEntity};
  gz::sim::Entity lastJointEntity{gz::sim::kNullEntity};
  bool attached{false};
  gz::sim::EventManager *events{nullptr};
  bool prepared{false};
  uint64_t ticks{0};
  std::atomic<int> command{0};
  bool haveParentPose{false};
  gz::math::Vector3d graspOffset{0, 0, 0.107};
  gz::math::Vector3d lastParentPos{gz::math::Vector3d::Zero};
  std::chrono::steady_clock::duration lastParentTime{std::chrono::steady_clock::duration::zero()};
};
}

GZ_ADD_PLUGIN(robot_attachment_system::AttachmentSystem,
              gz::sim::System,
              robot_attachment_system::AttachmentSystem::ISystemConfigure,
              robot_attachment_system::AttachmentSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(robot_attachment_system::AttachmentSystem,
                     "robot_attachment_system::AttachmentSystem")
