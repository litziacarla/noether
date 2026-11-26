#include <noether_tpp/tool_path_modifiers/normals_from_search_radius_modifier.h>

#include <pcl/conversions.h>

#include <stdexcept>

namespace noether
{
namespace
{
Eigen::Isometry3d poseFromNormal(const Eigen::Isometry3d& waypoint, const Eigen::Vector3d& normal)
{
  const Eigen::Vector3d path_direction = waypoint.linear().col(0);
  Eigen::Vector3d y = normal.cross(path_direction);
  if (y.squaredNorm() < 1e-12)
    return waypoint;

  y.normalize();
  const Eigen::Vector3d x = y.cross(normal).normalized();

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = waypoint.translation();
  pose.linear().col(0) = x;
  pose.linear().col(1) = y;
  pose.linear().col(2) = normal;
  return pose;
}
}  // namespace

NormalsFromSearchRadiusModifier::NormalsFromSearchRadiusModifier(pcl::PolygonMesh mesh, double search_radius)
  : mesh_(std::move(mesh)), search_radius_(search_radius), cloud_(pcl::make_shared<pcl::PointCloud<pcl::PointNormal>>())
{
  if (search_radius_ <= 0.0)
    return;

  pcl::fromPCLPointCloud2(mesh_.cloud, *cloud_);
  if (cloud_->empty())
    throw std::runtime_error("NormalsFromSearchRadiusModifier received an empty mesh");

  tree_.setInputCloud(cloud_);
}

ToolPaths NormalsFromSearchRadiusModifier::modify(ToolPaths tool_paths) const
{
  if (search_radius_ <= 0.0 || !cloud_ || cloud_->empty())
    return tool_paths;

  for (ToolPath& tool_path : tool_paths)
  {
    for (ToolPathSegment& segment : tool_path)
    {
      for (ToolPathWaypoint& waypoint : segment)
      {
        pcl::PointNormal query;
        query.x = static_cast<float>(waypoint.translation().x());
        query.y = static_cast<float>(waypoint.translation().y());
        query.z = static_cast<float>(waypoint.translation().z());

        std::vector<int> indices;
        std::vector<float> distances;
        if (tree_.radiusSearch(query, search_radius_, indices, distances) < 1)
          tree_.nearestKSearch(query, 1, indices, distances);

        Eigen::Vector3d normal = Eigen::Vector3d::Zero();
        for (const int index : indices)
        {
          const Eigen::Vector3d vertex_normal = cloud_->at(index).getNormalVector3fMap().cast<double>();
          if (vertex_normal.allFinite() && vertex_normal.squaredNorm() > 1e-12)
            normal += vertex_normal.normalized();
        }
        if (normal.squaredNorm() < 1e-12)
          continue;

        waypoint = poseFromNormal(waypoint, normal.normalized());
      }
    }
  }

  return tool_paths;
}

}  // namespace noether
