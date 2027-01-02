#include "cdf_vacuum_gripper/vacuum_gripper_plugin.hpp"

#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>

#include <chrono>
#include <cmath>

GZ_ADD_PLUGIN(
  cdf_vacuum_gripper::VacuumGripper,
  gz::sim::System,
  cdf_vacuum_gripper::VacuumGripper::ISystemConfigure,
  cdf_vacuum_gripper::VacuumGripper::ISystemPreUpdate)

namespace cdf_vacuum_gripper
{
namespace
{
constexpr auto kResponseTimeout = std::chrono::seconds(2);
}

VacuumGripper::~VacuumGripper()
{
  if (executor_) {
    executor_->cancel();
  }
  if (executorThread_.joinable()) {
    executorThread_.join();
  }
}

void VacuumGripper::Configure(
  const gz::sim::Entity & entity,
  const std::shared_ptr<const sdf::Element> & sdf,
  gz::sim::EntityComponentManager & ecm,
  gz::sim::EventManager &)
{
  if (sdf->HasElement("cup_link")) {
    cupLinkName_ = sdf->Get<std::string>("cup_link");
  }
  if (sdf->HasElement("service_name")) {
    serviceName_ = sdf->Get<std::string>("service_name");
  }
  if (sdf->HasElement("filter")) {
    filter_ = sdf->Get<std::string>("filter");
  }
  if (sdf->HasElement("max_distance")) {
    maxDistance_ = sdf->Get<double>("max_distance");
  }
  if (sdf->HasElement("lift")) {
    lift_ = sdf->Get<double>("lift");
  }

  gz::sim::Model model(entity);
  cupLink_ = model.LinkByName(ecm, cupLinkName_);
  if (cupLink_ == gz::sim::kNullEntity) {
    gzerr << "VacuumGripper: cup link '" << cupLinkName_
          << "' not found" << std::endl;
    return;
  }

  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  node_ = rclcpp::Node::make_shared("vacuum_gripper_" + cupLinkName_);
  node_->set_parameter(rclcpp::Parameter("use_sim_time", true));
  attached_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
    "/vacuum/front/attached", 10);
  service_ = node_->create_service<std_srvs::srv::SetBool>(
    serviceName_,
    std::bind(
      &VacuumGripper::handleRequest, this,
      std::placeholders::_1, std::placeholders::_2));

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  executorThread_ = std::thread([this]() {executor_->spin();});

  gzmsg << "VacuumGripper: " << serviceName_
        << " on " << cupLinkName_ << std::endl;
}

void VacuumGripper::handleRequest(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (requestPending_) {
    response->success = false;
    response->message = "Another vacuum request is pending";
    return;
  }

  requestPending_ = true;
  requestEnable_ = request->data;
  responseReady_ = false;
  cv_.notify_all();

  if (!cv_.wait_for(
      lock, kResponseTimeout, [this]() {return responseReady_;}))
  {
    requestPending_ = false;
    response->success = false;
    response->message = "Timed out waiting for the simulation";
    return;
  }

  response->success = responseSuccess_;
  response->message = responseMessage_;
  requestPending_ = false;
  responseReady_ = false;
}

gz::sim::Entity VacuumGripper::findClosestStone(
  gz::sim::EntityComponentManager & ecm)
{
  const auto cupPose = gz::sim::worldPose(cupLink_, ecm);

  gz::sim::Entity best = gz::sim::kNullEntity;
  double bestDistance = maxDistance_;

  ecm.Each<gz::sim::components::Model,
    gz::sim::components::Name,
    gz::sim::components::Pose>(
    [&](const gz::sim::Entity & entity,
    const gz::sim::components::Model *,
    const gz::sim::components::Name * name,
    const gz::sim::components::Pose * pose)
    {
      if (name->Data().rfind(filter_, 0) != 0) {
        return true;
      }

      gz::sim::Model model(entity);
      if (model.LinkByName(ecm, "link") == gz::sim::kNullEntity) {
        return true;
      }

      const double distance =
        (pose->Data().Pos() - cupPose.Pos()).Length();
      if (distance < bestDistance) {
        bestDistance = distance;
        best = entity;
      }
      return true;
    });

  return best;
}

void VacuumGripper::PreUpdate(
  const gz::sim::UpdateInfo &,
  gz::sim::EntityComponentManager & ecm)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (attachPending_) {
    for (const auto & link : pendingLinks_) {
      const auto joint = ecm.CreateEntity();
      ecm.CreateComponent(
        joint, gz::sim::components::DetachableJoint({cupLink_, link, "fixed"}));
      ecm.CreateComponent(
        joint, gz::sim::components::Name("vacuum_joint"));
      jointEntities_.push_back(joint);
    }
    pendingLinks_.clear();
    attachPending_ = false;
    heldStone_ = pendingStone_;
    pendingStone_ = gz::sim::kNullEntity;
    std_msgs::msg::Bool attached;
    attached.data = true;
    attached_pub_->publish(attached);
    responseSuccess_ = true;
    responseMessage_ = "Stone attached";
    responseReady_ = true;
    cv_.notify_all();
    return;
  }

  if (!requestPending_) {
    return;
  }

  if (releasePending_) {
    // The detachable joint removal requested in the previous step has now
    // been processed.  Only now report the release to the service caller.
    heldStone_ = gz::sim::kNullEntity;
    jointEntities_.clear();
    std_msgs::msg::Bool attached;
    attached.data = false;
    attached_pub_->publish(attached);
    responseSuccess_ = true;
    responseMessage_ = "Stone released";
    responseReady_ = true;
    releasePending_ = false;
    cv_.notify_all();
    return;
  }

  if (requestEnable_) {
    if (heldStone_ != gz::sim::kNullEntity) {
      responseSuccess_ = true;
      responseMessage_ = "Already holding a stone";
    } else {
      const auto stone = findClosestStone(ecm);
      if (stone == gz::sim::kNullEntity) {
        responseSuccess_ = false;
        responseMessage_ = "No stone within reach";
      } else {
        const auto stoneLink =
          gz::sim::Model(stone).LinkByName(ecm, "link");
        if (stoneLink == gz::sim::kNullEntity) {
          responseSuccess_ = false;
          responseMessage_ = "Stone has no link";
        } else {
          // Lift the stack to avoid dragging the bottom box, but keep the
          // top box at its pre-grab height so its ArUco tag is not raised.
          const auto targetPose = gz::sim::worldPose(stone, ecm);
          const auto cupPose = gz::sim::worldPose(cupLink_, ecm);
          RCLCPP_INFO(
            node_->get_logger(), "Vacuum attach distance %.3f m",
            (targetPose.Pos() - cupPose.Pos()).Length());
          const auto rotateVec = [](const gz::math::Quaterniond & q,
            const gz::math::Vector3d & v)
            {
              const double x = q.X(), y = q.Y(), z = q.Z(), w = q.W();
              const double tx = 2.0 * (y * v.Z() - z * v.Y());
              const double ty = 2.0 * (z * v.X() - x * v.Z());
              const double tz = 2.0 * (x * v.Y() - y * v.X());
              return gz::math::Vector3d(
                v.X() + w * tx + (y * tz - z * ty),
                v.Y() + w * ty + (z * tx - x * tz),
                v.Z() + w * tz + (x * ty - y * tx));
            };
          const auto cupAxisRaw = rotateVec(cupPose.Rot(), gz::math::Vector3d(0, 0, 1));
          const auto boxLongRaw = rotateVec(targetPose.Rot(), gz::math::Vector3d(0, 0, 1));
          const double cupH = std::hypot(cupAxisRaw.X(), cupAxisRaw.Y());
          double yawDelta = 0.0;
          double cupFx = std::cos(cupPose.Rot().Yaw());
          double cupFy = std::sin(cupPose.Rot().Yaw());
          const double boxH = std::hypot(boxLongRaw.X(), boxLongRaw.Y());
          double cupYaw = std::atan2(cupFy, cupFx);
          if (cupH > 0.1) {
            cupFx = cupAxisRaw.X() / cupH;
            cupFy = cupAxisRaw.Y() / cupH;
            cupYaw = std::atan2(cupFy, cupFx);
            if (boxH > 0.1) {
              const double boxYaw = std::atan2(boxLongRaw.Y(), boxLongRaw.X());
              const double d1 = std::remainder(cupYaw + M_PI / 2.0 - boxYaw, 2.0 * M_PI);
              const double d2 = std::remainder(cupYaw - M_PI / 2.0 - boxYaw, 2.0 * M_PI);
              yawDelta = std::abs(d1) < std::abs(d2) ? d1 : d2;
            } else {
              yawDelta = std::remainder(cupYaw + M_PI / 2.0, 2.0 * M_PI);
            }
          }
          const double cupLatX = -cupFy;
          const double cupLatY = cupFx;
          constexpr double kLongFaceHalfWidth = 0.055;
          double top_z = targetPose.Pos().Z();
          int stack_count = 0;
          ecm.Each<gz::sim::components::Model,
            gz::sim::components::Name,
            gz::sim::components::Pose>(
            [&](const gz::sim::Entity &,
            const gz::sim::components::Model *,
            const gz::sim::components::Name * name,
            const gz::sim::components::Pose * pose)
            {
              if (name->Data().rfind(filter_, 0) != 0) {
                return true;
              }
              const auto delta = pose->Data().Pos() - targetPose.Pos();
              if (std::abs(delta.X()) < 0.075 &&
                  std::abs(delta.Y()) < 0.075 &&
                  delta.Z() > -0.02 && delta.Z() < 0.5)
              {
                top_z = std::max(top_z, pose->Data().Pos().Z());
                ++stack_count;
              }
              return true;
            });

          pendingLinks_.clear();
          ecm.Each<gz::sim::components::Model,
            gz::sim::components::Name,
            gz::sim::components::Pose>(
            [&](const gz::sim::Entity & entity,
            const gz::sim::components::Model *,
            const gz::sim::components::Name * name,
            const gz::sim::components::Pose * pose)
            {
              if (name->Data().rfind(filter_, 0) != 0) {
                return true;
              }
              const auto delta = pose->Data().Pos() - targetPose.Pos();
              if (std::abs(delta.X()) < 0.075 &&
                  std::abs(delta.Y()) < 0.075 &&
                  delta.Z() > -0.02 && delta.Z() < 0.5)
              {
                auto lifted = pose->Data();
                const bool top_box = stack_count > 1 &&
                  std::abs(pose->Data().Pos().Z() - top_z) < 1e-4;
                if (!top_box) {
                  lifted.Pos().Z(lifted.Pos().Z() + lift_);
                }
                // Face a long side to the cup and keep the lateral offset.
                const gz::math::Quaterniond yawQ(0.0, 0.0, yawDelta);
                const double lateral =
                  (pose->Data().Pos().X() - cupPose.Pos().X()) * cupLatX +
                  (pose->Data().Pos().Y() - cupPose.Pos().Y()) * cupLatY;
                const double newX =
                  cupPose.Pos().X() + cupFx * kLongFaceHalfWidth +
                  cupLatX * lateral;
                const double newY =
                  cupPose.Pos().Y() + cupFy * kLongFaceHalfWidth +
                  cupLatY * lateral;
                const gz::math::Pose3d corrected(
                  gz::math::Vector3d(newX, newY, lifted.Pos().Z()),
                  yawQ * lifted.Rot());
                gz::sim::Model(entity).SetWorldPoseCmd(ecm, corrected);
                const auto link = gz::sim::Model(entity).LinkByName(ecm, "link");
                if (link != gz::sim::kNullEntity) {
                  pendingLinks_.push_back(link);
                }
              }
              return true;
            });

          if (pendingLinks_.empty()) {
            responseSuccess_ = false;
            responseMessage_ = "Stone has no link";
          } else {
            // Defer the joint creation by one step so that it is created from
            // the lifted pose instead of the pose on the table.
            pendingStone_ = stone;
            attachPending_ = true;
            responseReady_ = false;
            return;
          }
        }
      }
    }
  } else {
    if (heldStone_ == gz::sim::kNullEntity) {
      responseSuccess_ = true;
      responseMessage_ = "Nothing attached";
    } else {
      for (const auto & joint : jointEntities_) {
        ecm.RequestRemoveEntity(joint);
      }
      jointEntities_.clear();
      heldStone_ = gz::sim::kNullEntity;
      releasePending_ = true;
      // Response is completed on the next PreUpdate, after the removal has
      // been applied.  This keeps the service reply aligned with the actual
      // physical release.
      return;
    }
  }

  responseReady_ = true;
  cv_.notify_all();
}

}  // namespace cdf_vacuum_gripper
