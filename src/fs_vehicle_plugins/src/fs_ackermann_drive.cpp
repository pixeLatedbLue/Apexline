#include "fs_vehicle_plugins/fs_ackermann_drive.hpp"

#include <algorithm>
#include <cmath>

#include <gz/plugin/Register.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/Util.hh>

namespace fs_plugins
{

// ─────────────────────────────────────────────────────────────────────────────
// Helpers
// ─────────────────────────────────────────────────────────────────────────────
static void ensureVelCmd(gz::sim::EntityComponentManager & ecm,
                         gz::sim::Entity joint)
{
  if (!ecm.Component<gz::sim::components::JointVelocityCmd>(joint))
    ecm.CreateComponent(joint, gz::sim::components::JointVelocityCmd({0.0}));
}

static void ensureForceCmd(gz::sim::EntityComponentManager & ecm,
                           gz::sim::Entity joint)
{
  if (!ecm.Component<gz::sim::components::JointForceCmd>(joint))
    ecm.CreateComponent(joint, gz::sim::components::JointForceCmd({0.0}));
}

static void ensureVelFeedback(gz::sim::EntityComponentManager & ecm,
                              gz::sim::Entity joint)
{
  if (!ecm.Component<gz::sim::components::JointVelocity>(joint))
    ecm.CreateComponent(joint, gz::sim::components::JointVelocity({0.0}));
}

static void ensurePosFeedback(gz::sim::EntityComponentManager & ecm,
                               gz::sim::Entity joint)
{
  if (!ecm.Component<gz::sim::components::JointPosition>(joint))
    ecm.CreateComponent(joint, gz::sim::components::JointPosition({0.0}));
}

// ─────────────────────────────────────────────────────────────────────────────
// ISystemConfigure
// ─────────────────────────────────────────────────────────────────────────────
void FsAckermannDrive::Configure(
  const gz::sim::Entity & entity,
  const std::shared_ptr<const sdf::Element> & sdf,
  gz::sim::EntityComponentManager & ecm,
  gz::sim::EventManager & /*eventMgr*/)
{
  model_ = gz::sim::Model(entity);
  if (!model_.Valid(ecm)) {
    gzerr << "[FsAckermannDrive] Invalid model entity\n";
    return;
  }

  // ── Read SDF parameters ──────────────────────────────────────────────────
  wheel_radius_    = sdf->Get<double>("wheel_radius",    0.2032).first;
  wheel_base_      = sdf->Get<double>("wheel_base",      1.58  ).first;
  wheel_sep_       = sdf->Get<double>("wheel_sep",       1.4   ).first;
  max_steer_       = sdf->Get<double>("max_steer",       0.5   ).first;
  steer_kp_        = sdf->Get<double>("steer_kp",        8.0   ).first;
  max_steer_rate_  = sdf->Get<double>("max_steer_rate",  3.0   ).first;
  max_accel_       = sdf->Get<double>("max_accel",       4.0   ).first;
  max_decel_       = sdf->Get<double>("max_decel",       8.0   ).first;
  const std::string topic = sdf->Get<std::string>("topic", "/cmd_vel").first;
  const std::string mode  = sdf->Get<std::string>("drive_mode", "velocity").first;
  torque_mode_      = (mode == "torque");
  brake_bias_front_ = sdf->Get<double>("brake_bias_front", 0.6 ).first;
  brake_omega_eps_  = sdf->Get<double>("brake_omega_eps",  1.0 ).first;
  max_drive_torque_ = sdf->Get<double>("max_drive_torque", 250.0 ).first;
  max_wheel_omega_  = sdf->Get<double>("max_wheel_omega",  140.0 ).first;
  omega_taper_frac_ = sdf->Get<double>("omega_taper_frac", 0.8   ).first;
  max_brake_torque_ = sdf->Get<double>("max_brake_torque", 1200.0).first;
  const std::string drive_topic =
    sdf->Get<std::string>("drive_topic", "/cmd_drive").first;

  // ── Resolve joint entities ───────────────────────────────────────────────
  left_rear_joint_   = model_.JointByName(ecm, "left_rear_wheel_joint");
  right_rear_joint_  = model_.JointByName(ecm, "right_rear_wheel_joint");
  left_steer_joint_  = model_.JointByName(ecm, "left_steering_hinge_joint");
  right_steer_joint_ = model_.JointByName(ecm, "right_steering_hinge_joint");
  left_front_joint_  = model_.JointByName(ecm, "left_front_wheel_joint");
  right_front_joint_ = model_.JointByName(ecm, "right_front_wheel_joint");

  if (left_rear_joint_   == gz::sim::kNullEntity ||
      right_rear_joint_  == gz::sim::kNullEntity ||
      left_steer_joint_  == gz::sim::kNullEntity ||
      right_steer_joint_ == gz::sim::kNullEntity)
  {
    gzerr << "[FsAckermannDrive] Failed to find one or more joints. "
          << "Check joint names in URDF.\n";
    return;
  }

  // ── Create control & feedback components ────────────────────────────────
  for (auto j : {left_rear_joint_, right_rear_joint_,
                  left_steer_joint_, right_steer_joint_})
  {
    ensureVelCmd(ecm, j);
  }
  for (auto j : {left_steer_joint_, right_steer_joint_})
    ensurePosFeedback(ecm, j);

  if (torque_mode_) {
    // Wheels are driven by TORQUE, and we need their spin rate to know which
    // way brake torque should act.
    for (auto j : {left_rear_joint_, right_rear_joint_}) {
      ensureForceCmd(ecm, j); ensureVelFeedback(ecm, j);
    }
    for (auto j : {left_front_joint_, right_front_joint_}) {
      if (j != gz::sim::kNullEntity) { ensureForceCmd(ecm, j); ensureVelFeedback(ecm, j); }
    }
  }

  // ── Subscribe ────────────────────────────────────────────────────────────
  if (torque_mode_)
    node_.Subscribe(drive_topic, &FsAckermannDrive::OnCmdDrive, this);
  else
    node_.Subscribe(topic, &FsAckermannDrive::OnCmdVel, this);

  gzmsg << "[FsAckermannDrive] Loaded. mode=" << (torque_mode_ ? "TORQUE" : "velocity")
        << "  topic=" << (torque_mode_ ? drive_topic : topic)
        << "  wheel_radius=" << wheel_radius_
        << "  wheel_base="   << wheel_base_
        << "  wheel_sep="    << wheel_sep_
        << "  max_steer="    << max_steer_
        << "  max_accel="    << max_accel_
        << "  max_decel="    << max_decel_ << "\n";

  configured_ = true;
}

// ─────────────────────────────────────────────────────────────────────────────
// ISystemPreUpdate  — runs every physics tick, before integration
// ─────────────────────────────────────────────────────────────────────────────
void FsAckermannDrive::PreUpdate(
  const gz::sim::UpdateInfo & info,
  gz::sim::EntityComponentManager & ecm)
{
  if (!configured_ || info.paused) return;

  // Time step in seconds (0.008 s at 125 Hz physics)
  const double dt = std::chrono::duration<double>(info.dt).count();

  // Snapshot desired state set by the command callback
  double target_speed, target_steer;
  {
    std::lock_guard<std::mutex> lk(mutex_);
    target_speed = target_speed_;
    target_steer = target_steer_;
  }

  if (torque_mode_) {
    // ── TORQUE MODE: apply wheel torques, let physics decide the motion ─────
    // Nothing here forces a speed. Acceleration, wheelspin, lockup and the
    // grip ceiling all emerge from the tyre contact patch.
    double drive_tau, brake_tau;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      drive_tau = target_drive_torque_;
      brake_tau = target_brake_torque_;
    }
    drive_tau = std::clamp(drive_tau, -max_drive_torque_, max_drive_torque_);
    brake_tau = std::clamp(brake_tau, 0.0, max_brake_torque_);

    // Splitting drive torque EQUALLY across the rear pair is exactly what an
    // open differential does, so no explicit differential term is needed here
    // (unlike velocity mode, where forcing equal speeds acts as a locked spool).
    const double drive_each       = drive_tau / 2.0;
    const double brake_front_each = brake_tau * brake_bias_front_ / 2.0;
    const double brake_rear_each  = brake_tau * (1.0 - brake_bias_front_) / 2.0;

    auto omega = [&](gz::sim::Entity j) -> double {
      const auto * v = ecm.Component<gz::sim::components::JointVelocity>(j);
      return (v && !v->Data().empty()) ? v->Data()[0] : 0.0;
    };
    auto apply = [&](gz::sim::Entity j, double drive, double brake) {
      if (j == gz::sim::kNullEntity) return;
      const double w = omega(j);
      // Motor speed ceiling: fade drive torque out as the wheel approaches
      // max_wheel_omega (models back-EMF). Only fades torque that would push
      // the wheel FURTHER in its current direction, so braking is unaffected.
      const double lo = omega_taper_frac_ * max_wheel_omega_;
      const double sp = std::abs(w);
      double fade = 1.0;
      if (sp > lo) fade = std::clamp((max_wheel_omega_ - sp) / std::max(max_wheel_omega_ - lo, 1e-6), 0.0, 1.0);
      if (drive * w > 0.0 || std::abs(w) < 1e-6) drive *= fade;
      // Brake torque opposes rotation, tapered to zero as the wheel stops so it
      // can never drive the wheel backwards or chatter at standstill.
      const double taper = std::clamp(std::abs(w) / brake_omega_eps_, 0.0, 1.0);
      const double dir   = (std::abs(w) < 1e-6) ? 0.0 : ((w > 0.0) ? 1.0 : -1.0);
      const double tau   = drive - dir * brake * taper;
      auto * c = ecm.Component<gz::sim::components::JointForceCmd>(j);
      if (c) c->Data()[0] = tau;
    };
    apply(left_rear_joint_,   drive_each, brake_rear_each);
    apply(right_rear_joint_,  drive_each, brake_rear_each);
    apply(left_front_joint_,  0.0,        brake_front_each);   // front brakes only
    apply(right_front_joint_, 0.0,        brake_front_each);
  } else {
    // ── 1. Speed ramping ─────────────────────────────────────────────────────
    // Advance current_speed_ toward target at max_accel or max_decel rate.
    // Decelerating = we want a smaller speed magnitude, or crossing through zero.
    // This prevents the instant speed jumps that make teleop feel jerky.
    {
      const double error = target_speed - current_speed_;
      const bool decelerating = (error * current_speed_ < 0.0) ||
                                (std::abs(target_speed) < std::abs(current_speed_));
      const double rate = decelerating ? max_decel_ : max_accel_;
      const double step = rate * dt;

      if (std::abs(error) <= step)
        current_speed_ = target_speed;   // close enough — snap to target
      else
        current_speed_ += std::copysign(step, error);
    }

    // ── 2. Rear wheel drive (with a DIFFERENTIAL) ────────────────────────────
    // The two rear wheels must NOT be forced to the same speed. In a turn the
    // outer wheel travels a longer arc than the inner one, so commanding both to
    // v/r acts like a fully locked spool: the rear axle fights the turn and the
    // car understeers badly. Measured before this fix: the car achieved only
    // ~75% of the commanded yaw rate at EVERY speed and steer angle (a constant
    // deficit, which is the signature of a geometric error rather than tyre
    // slip), so it ran wide in every corner, clipped cones, and eventually left
    // the track entirely.
    //
    // For a rigid body moving at v with yaw rate w, a point at lateral offset y
    // has forward speed v - w*y. The left wheel sits at y = +sep/2 and the right
    // at y = -sep/2, so the inner wheel of the turn is slower and the outer one
    // faster -- exactly what a differential provides.
    const double yaw_rate = (std::abs(wheel_base_) > 1e-9)
      ? current_speed_ * std::tan(target_steer) / wheel_base_ : 0.0;
    const double v_left  = current_speed_ - yaw_rate * wheel_sep_ / 2.0;
    const double v_right = current_speed_ + yaw_rate * wheel_sep_ / 2.0;
    if (auto * c = ecm.Component<gz::sim::components::JointVelocityCmd>(left_rear_joint_))
      c->Data()[0] = v_left / wheel_radius_;
    if (auto * c = ecm.Component<gz::sim::components::JointVelocityCmd>(right_rear_joint_))
      c->Data()[0] = v_right / wheel_radius_;
  }

  // ── 3. Per-wheel Ackermann steer angles ──────────────────────────────────
  // For centre steer angle δ, the turning radius is R = L / tan(δ).
  // Inner wheel (tighter arc) must turn more than outer to avoid tyre scrub:
  //   δ_inner = atan( L / (R − w/2) )
  //   δ_outer = atan( L / (R + w/2) )
  // The left hinge is inner for a left turn (δ > 0) and vice versa.
  // The formula handles both signs correctly because tan and atan are odd.
  double left_target, right_target;
  if (std::abs(target_steer) < 1e-6) {
    left_target = right_target = 0.0;
  } else {
    const double R      = wheel_base_ / std::tan(target_steer);
    const double half_w = wheel_sep_ / 2.0;
    left_target  = std::atan(wheel_base_ / (R - half_w));
    right_target = std::atan(wheel_base_ / (R + half_w));
  }
  left_target  = std::clamp(left_target,  -max_steer_, max_steer_);
  right_target = std::clamp(right_target, -max_steer_, max_steer_);

  // ── 4. Steering hinge P-velocity controller ──────────────────────────────
  // Read current hinge angle, compute error, push a proportional velocity.
  // The physics engine integrates velocity → smooth, realistic steering feel.
  const double targets[2] = {left_target, right_target};
  const gz::sim::Entity hinges[2] = {left_steer_joint_, right_steer_joint_};

  for (int i = 0; i < 2; ++i) {
    double current_angle = 0.0;
    const auto * pos = ecm.Component<gz::sim::components::JointPosition>(hinges[i]);
    if (pos && !pos->Data().empty())
      current_angle = pos->Data()[0];

    const double error   = targets[i] - current_angle;
    const double vel_cmd = std::clamp(steer_kp_ * error,
                                      -max_steer_rate_, max_steer_rate_);

    auto * cmd = ecm.Component<gz::sim::components::JointVelocityCmd>(hinges[i]);
    if (cmd) cmd->Data()[0] = vel_cmd;
  }
}

// ─────────────────────────────────────────────────────────────────────────────
// gz-transport callback  (called on gz internal thread — use mutex)
// ─────────────────────────────────────────────────────────────────────────────
void FsAckermannDrive::OnCmdVel(const gz::msgs::Twist & msg)
{
  const double v = msg.linear().x();
  const double w = msg.angular().z();

  // Ackermann inverse kinematics for the centre steering angle:
  //   δ = atan( L · ω / |v| )
  // At very low speed, fall back to a direct ω→δ mapping to avoid ÷0.
  double steer = 0.0;
  if (std::abs(v) > 0.05) {
    steer = std::atan2(wheel_base_ * w, std::abs(v));
  } else {
    // Scale so max angular.z ≈ wheel_base_ rad/s maps to max_steer
    steer = std::clamp(w * (wheel_base_ / 2.0), -max_steer_, max_steer_);
  }
  steer = std::clamp(steer, -max_steer_, max_steer_);

  std::lock_guard<std::mutex> lk(mutex_);
  target_speed_ = v;
  target_steer_ = steer;
}

void FsAckermannDrive::OnCmdDrive(const gz::msgs::Twist & msg)
{
  // gz.msgs.Twist reused as an actuator command carrier:
  //   linear.x = drive torque [N m], linear.y = brake torque [N m],
  //   angular.z = absolute steering angle [rad].
  const double steer = std::clamp(msg.angular().z(), -max_steer_, max_steer_);
  std::lock_guard<std::mutex> lk(mutex_);
  target_drive_torque_ = msg.linear().x();
  target_brake_torque_ = std::max(0.0, msg.linear().y());
  target_steer_ = steer;
}

}  // namespace fs_plugins

// ── Plugin registration ──────────────────────────────────────────────────────
GZ_ADD_PLUGIN(
  fs_plugins::FsAckermannDrive,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(fs_plugins::FsAckermannDrive, "fs_plugins::FsAckermannDrive")
