#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <rclcpp/rclcpp.hpp>

#include "rc10_collision_snapshot/srv/check_snapshot.hpp"

namespace
{
using Check = rc10_collision_snapshot::srv::CheckSnapshot;

void apply_hypothesis(planning_scene::PlanningScene& scene, const Check::Request& request)
{
  const auto ignored = [&](const std::string& id) {
    return std::find(request.ignore_ids.begin(), request.ignore_ids.end(), id) != request.ignore_ids.end();
  };
  auto& observed = scene.getCurrentStateNonConst();
  if (request.override_held && !request.held_id.empty() && !ignored(request.held_id) &&
      !observed.hasAttachedBody(request.held_id))
  {
    moveit_msgs::msg::AttachedCollisionObject body;
    body.link_name = "tcp";
    body.touch_links = { "left_finger_pad", "right_finger_pad" };
    body.object.id = request.held_id;
    body.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    // With no new shapes, MoveIt takes the existing body's geometry and
    // expresses its observed transform relative to the link.
    if (!scene.processAttachedCollisionObjectMsg(body))
      throw std::invalid_argument("held object has no geometry in the collision snapshot");
  }

  std::vector<const moveit::core::AttachedBody*> attached;
  observed.getAttachedBodies(attached);
  std::vector<std::string> remove;
  for (const auto* body : attached)
  {
    const auto& id = body->getName();
    if (ignored(id) || (request.override_held && id != request.held_id))
      remove.push_back(id);
  }
  for (const auto& id : remove)
    observed.clearAttachedBody(id);
  for (const auto& id : request.ignore_ids)
    scene.getWorldNonConst()->removeObject(id);
}

void check(const moveit::core::RobotModelConstPtr& model, const Check::Request& request,
           Check::Response& response)
{
  try
  {
    if (request.scene.is_diff || request.configurations.empty() || request.configurations.size() > 256)
      throw std::invalid_argument("expected a full planning scene and 1..256 configurations");
    planning_scene::PlanningScene scene(model);
    if (!scene.setPlanningSceneMsg(request.scene))
      throw std::invalid_argument("failed to import full collision snapshot");
    if (!request.scene.world.octomap.octomap.data.empty() &&
        !scene.getWorld()->hasObject(planning_scene::PlanningScene::OCTOMAP_NS))
      throw std::invalid_argument("failed to import snapshot octomap");
    apply_hypothesis(scene, request);

    for (const auto& configuration : request.configurations)
    {
      if (configuration.name.size() != configuration.position.size())
        throw std::invalid_argument("joint names and positions differ in length");
      moveit::core::RobotState state(scene.getCurrentState());
      state.setVariablePositions(configuration.name, configuration.position);
      state.update();

      collision_detection::CollisionRequest query;
      query.contacts = true;
      query.max_contacts = 64;
      query.max_contacts_per_pair = 1;
      collision_detection::CollisionResult result;
      scene.checkCollision(query, result, state);
      const auto offset = response.contacts.size();
      for (const auto& pair : result.contacts)
      {
        for (const auto& contact : pair.second)
        {
          moveit_msgs::msg::ContactInformation item;
          item.contact_body_1 = contact.body_name_1;
          item.contact_body_2 = contact.body_name_2;
          item.depth = contact.depth;
          response.contacts.push_back(item);
        }
      }
      response.contact_counts.push_back(response.contacts.size() - offset);
      response.collision_free.push_back(!result.collision);
    }
  }
  catch (const std::exception& error)
  {
    response.error = error.what();
  }
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "rc10_collision_snapshot", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  robot_model_loader::RobotModelLoader loader(node, "robot_description", false);
  auto model = loader.getModel();
  if (!model)
  {
    RCLCPP_FATAL(node->get_logger(), "Could not load the RC10 MoveIt robot model");
    return 1;
  }
  auto service = node->create_service<Check>(
      "/rc10/check_snapshot",
      [model](const Check::Request::SharedPtr request, Check::Response::SharedPtr response) {
        check(model, *request, *response);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
