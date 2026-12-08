#include <chrono>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <sdf/Element.hh>

namespace robot_camera
{
namespace sim = gz::sim;

// Test-world observer. Use the same discrete update clock as the sensor
// renderer. World poses come directly from physics, independently of ROS TF.
class PoseRecorder final : public sim::System, public sim::ISystemConfigure,
  public sim::ISystemPostUpdate
{
public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
    sim::EntityComponentManager &, sim::EventManager &) override
  {
    world_ = entity;
    trace_.open(sdf->Get<std::string>("output"));
    if (!trace_) {
      throw std::runtime_error("Cannot open camera pose trace");
    }
    trace_ << std::setprecision(17)
           << "iteration,sim_ns,body_x,body_y,body_z,body_qx,body_qy,body_qz,body_qw,"
           << "head_x,head_y,head_z,head_qx,head_qy,head_qz,head_qw,pitch\n";
  }

  void PostUpdate(const sim::UpdateInfo &info, const sim::EntityComponentManager &ecm) override
  {
    if (info.paused) {return;}
    if (head_ == sim::kNullEntity || body_ == sim::kNullEntity) {
      const auto robot = sim::World(world_).ModelByName(ecm, "my_robot");
      if (robot == sim::kNullEntity) {return;}
      const sim::Model model(robot);
      body_ = model.LinkByName(ecm, "base_footprint");
      head_ = model.LinkByName(ecm, "head_link");
      if (head_ == sim::kNullEntity || body_ == sim::kNullEntity) {return;}
    }
    const auto body = sim::worldPose(body_, ecm);
    const auto head = sim::worldPose(head_, ecm);
    const auto relative = body.Rot().Inverse() * head.Rot();
    trace_ << info.iterations << ','
           << std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    WritePose(body);
    WritePose(head);
    trace_ << ',' << -relative.Pitch() << '\n';
    // The test consumes completed lines while the simulation is running.
    trace_.flush();
  }

private:
  void WritePose(const gz::math::Pose3d &pose)
  {
    const auto &p = pose.Pos();
    const auto &q = pose.Rot();
    trace_ << ',' << p.X() << ',' << p.Y() << ',' << p.Z()
           << ',' << q.X() << ',' << q.Y() << ',' << q.Z() << ',' << q.W();
  }
  std::ofstream trace_;
  sim::Entity world_{sim::kNullEntity}, body_{sim::kNullEntity}, head_{sim::kNullEntity};
};
}  // namespace robot_camera

GZ_ADD_PLUGIN(robot_camera::PoseRecorder, gz::sim::System,
  gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
