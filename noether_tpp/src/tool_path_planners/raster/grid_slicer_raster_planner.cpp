#include <noether_tpp/tool_path_planners/raster/grid_slicer_raster_planner.h>
#include <noether_tpp/tool_path_planners/raster/direction_generators/fixed_direction_generator.h>
#include <noether_tpp/tool_path_planners/raster/origin_generators/fixed_origin_generator.h>
#include <noether_tpp/tool_path_planners/raster/plane_slicer_raster_planner.h>

#include <pcl/common/common.h>
#include <pcl/common/pca.h>
#include <pcl/conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <iterator>
#include <stdexcept>

namespace noether
{
namespace
{
Eigen::Vector3d meshNormal(const pcl::PolygonMesh& mesh)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromPCLPointCloud2(mesh.cloud, *cloud);
  if (cloud->size() < 3)
    throw std::runtime_error("GridSlicerRasterPlanner requires a mesh with at least 3 vertices");

  pcl::PCA<pcl::PointXYZ> pca;
  pca.setInputCloud(cloud);
  return pca.getEigenVectors().col(2).cast<double>().normalized();
}

Eigen::Vector3d rotatedInPlane(const Eigen::Vector3d& direction, const Eigen::Vector3d& in_plane_normal, double angle)
{
  return (std::cos(angle) * direction + std::sin(angle) * in_plane_normal).normalized();
}
}  // namespace

GridSlicerRasterPlanner::GridSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen, OriginGenerator::ConstPtr origin_gen)
  : dir_gen_(std::move(dir_gen)), origin_gen_(std::move(origin_gen))
{
}

void GridSlicerRasterPlanner::setLineSpacing(const double line_spacing) { line_spacing_ = line_spacing; }

void GridSlicerRasterPlanner::setIntersectionAngle(const double intersection_angle)
{
  const double half_pi = static_cast<double>(EIGEN_PI) / 2.0;
  intersection_angle_ = std::clamp(intersection_angle, 0.0, half_pi);
}

ToolPaths GridSlicerRasterPlanner::plan(const pcl::PolygonMesh& mesh) const
{
  if (line_spacing_ <= 0.0)
    throw std::runtime_error("GridSlicerRasterPlanner line spacing must be positive");

  const Eigen::Vector3d cut_direction = dir_gen_->generate(mesh).normalized();
  const Eigen::Vector3d mesh_normal = meshNormal(mesh);
  const Eigen::Vector3d cut_normal = cut_direction.cross(mesh_normal).normalized();
  const Eigen::Vector3d cut_origin = origin_gen_->generate(mesh);

  const Eigen::Vector3d primary_direction =
      rotatedInPlane(cut_direction, cut_normal, EIGEN_PI / 2.0 - intersection_angle_ / 2.0);
  const Eigen::Vector3d primary_normal = primary_direction.cross(mesh_normal).normalized();
  const Eigen::Vector3d secondary_direction = rotatedInPlane(primary_direction, primary_normal, intersection_angle_);

  auto plan_direction = [&](const Eigen::Vector3d& direction) {
    auto planner = std::make_unique<PlaneSlicerRasterPlanner>(std::make_unique<FixedDirectionGenerator>(direction),
                                                              std::make_unique<FixedOriginGenerator>(cut_origin));
    planner->setLineSpacing(line_spacing_);
    return planner->plan(mesh);
  };

  ToolPaths tool_paths = plan_direction(primary_direction);
  ToolPaths secondary = plan_direction(secondary_direction);
  tool_paths.insert(tool_paths.end(), std::make_move_iterator(secondary.begin()), std::make_move_iterator(secondary.end()));
  return tool_paths;
}

}  // namespace noether
