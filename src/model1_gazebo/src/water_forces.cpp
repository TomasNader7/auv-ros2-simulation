#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/plugin/Register.hh>
#include <sdf/Element.hh>

namespace model1
{
namespace sim = ignition::gazebo;
using ignition::math::Vector3d;

class WaterForces final : public sim::System,
                         public sim::ISystemConfigure,
                         public sim::ISystemPreUpdate
{
  struct Fin
  {
    const char *name;
    Vector3d offset;
    Vector3d span;
    sim::Link link;
  };

  std::array<Fin, 4> fins{{
    {"upper_rudder", {-0.045, 0, 0.126}, {0, 0, 1}, sim::Link{}},
    {"lower_rudder", {-0.045, 0, -0.126}, {0, 0, -1}, sim::Link{}},
    {"port_elevator", {-0.045, 0.126, 0}, {0, 1, 0}, sim::Link{}},
    {"starboard_elevator", {-0.045, -0.126, 0}, {0, -1, 0}, sim::Link{}}
  }};
  sim::Link hull;
  Vector3d current;
  Vector3d buoyancyCenter;
  double density{}, volume{}, gravity{}, finArea{}, liftSlope{}, profileDrag{}, inducedDrag{};
  double surfaceZ{}, hullRadius{}, stallAngle{};

public:
  void Configure(const sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 sim::EntityComponentManager &ecm, sim::EventManager &) override
  {
    sim::Model model(entity);
    hull = sim::Link(model.LinkByName(ecm, "base_link"));
    hull.EnableVelocityChecks(ecm);
    for (auto &fin : fins)
    {
      fin.link = sim::Link(model.LinkByName(ecm, fin.name));
      fin.link.EnableVelocityChecks(ecm);
    }

    density = sdf->Get<double>("density");
    volume = sdf->Get<double>("volume");
    gravity = sdf->Get<double>("gravity");
    current = sdf->Get<Vector3d>("current");
    buoyancyCenter = sdf->Get<Vector3d>("buoyancy_center");
    surfaceZ = sdf->Get<double>("surface_z");
    hullRadius = sdf->Get<double>("hull_radius");
    finArea = sdf->Get<double>("fin_area");
    liftSlope = sdf->Get<double>("lift_slope");
    profileDrag = sdf->Get<double>("profile_drag");
    inducedDrag = sdf->Get<double>("induced_drag");
    stallAngle = sdf->Get<double>("stall_angle");
  }

  void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    if (info.paused)
      return;
    const auto hullPose = hull.WorldPose(ecm);
    if (!hullPose)
      return;
    const auto waterCenter = hullPose->Rot().RotateVector(buoyancyCenter);
    // Linear wet fraction near the surface. The ordinary operating region is fully submerged.
    const double submerged = std::clamp(
      (surfaceZ - (hullPose->Pos() + waterCenter).Z() + hullRadius) / (2 * hullRadius),
      0.0, 1.0);
    const Vector3d buoyancy(0, 0, density * volume * gravity * submerged);
    hull.AddWorldWrench(ecm, buoyancy, waterCenter.Cross(buoyancy));

    const auto forward = hullPose->Rot().RotateVector(Vector3d::UnitX);
    for (const auto &fin : fins)
    {
      const auto pose = fin.link.WorldPose(ecm);
      const auto velocity = fin.link.WorldLinearVelocity(ecm, fin.offset);
      if (!pose || !velocity)
        continue;

      const Vector3d arm = pose->Rot().RotateVector(fin.offset);
      if ((pose->Pos() + arm).Z() >= surfaceZ)
        continue;
      const Vector3d relative = *velocity - current;
      // A stationary vehicle has authority only when a current supplies forward flow.
      if (relative.Dot(forward) < 0.03)
        continue;
      const Vector3d span = pose->Rot().RotateVector(fin.span);
      const Vector3d chord = pose->Rot().RotateVector(Vector3d::UnitX);
      const Vector3d normal = chord.Cross(span);
      const Vector3d planeSpeed = relative - span * relative.Dot(span);
      const double speed = planeSpeed.Length();
      if (speed < 0.03)
        continue;

      const double alpha = std::atan2(planeSpeed.Dot(normal), planeSpeed.Dot(chord));
      const double lift = -liftSlope * std::clamp(alpha, -stallAngle, stallAngle) *
        std::max(0.0, std::cos(std::max(0.0, std::abs(alpha) - stallAngle)));
      const Vector3d downstream = planeSpeed / speed;
      const Vector3d liftDirection = downstream.Cross(span);
      const double pressureArea = 0.5 * density * speed * speed * finArea;
      const Vector3d force = pressureArea *
        (lift * liftDirection - (profileDrag + inducedDrag * lift * lift) * downstream);
      // Apply at the foil's pressure center. The joint transmits the moment to the hull.
      fin.link.AddWorldWrench(ecm, force, arm.Cross(force));
    }
  }
};
}  // namespace model1

IGNITION_ADD_PLUGIN(model1::WaterForces, ignition::gazebo::System,
                    ignition::gazebo::ISystemConfigure, ignition::gazebo::ISystemPreUpdate)
IGNITION_ADD_PLUGIN_ALIAS(model1::WaterForces, "model1::WaterForces")
