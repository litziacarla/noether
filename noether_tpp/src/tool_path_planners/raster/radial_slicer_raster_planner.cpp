#include <noether_tpp/tool_path_planners/raster/radial_slicer_raster_planner.h>
#include <noether_tpp/tool_path_planners/raster/direction_generators/fixed_direction_generator.h>
#include <noether_tpp/tool_path_planners/raster/origin_generators/fixed_origin_generator.h>
#include <noether_tpp/tool_path_planners/raster/plane_slicer_raster_planner.h>

#include <pcl/common/pca.h>
#include <pcl/conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace noether
{
namespace
{
constexpr double kSinglePlaneSpacing = 1.0e6;

Eigen::Vector3d meshNormal(const pcl::PolygonMesh& mesh)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromPCLPointCloud2(mesh.cloud, *cloud);
  if (cloud->size() < 3)
    throw std::runtime_error("RadialSlicerRasterPlanner requires a mesh with at least 3 vertices");

  pcl::PCA<pcl::PointXYZ> pca;
  pca.setInputCloud(cloud);
  return pca.getEigenVectors().col(2).cast<double>().normalized();
}

Eigen::Vector3d rotatedInPlane(const Eigen::Vector3d& direction, const Eigen::Vector3d& in_plane_normal, double angle)
{
  return (std::cos(angle) * direction + std::sin(angle) * in_plane_normal).normalized();
}

ToolPathSegment clipOutward(const ToolPathSegment& segment, const Eigen::Vector3d& origin,
                            const Eigen::Vector3d& cut_direction)
{
  if (segment.size() < 2)
    return {};

  std::size_t closest = 0;
  double best_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < segment.size(); ++i)
  {
    const double distance = (segment[i].translation() - origin).squaredNorm();
    if (distance < best_distance)
    {
      best_distance = distance;
      closest = i;
    }
  }

  const Eigen::Vector3d direction = cut_direction.normalized();
  const Eigen::Vector3d center = segment[closest].translation();

  auto collect = [&](int begin, int end, int step) {
    ToolPathSegment ray;
    ray.push_back(segment[static_cast<std::size_t>(begin)]);
    for (int index = begin + step; index != end; index += step)
    {
      const Eigen::Vector3d offset = segment[static_cast<std::size_t>(index)].translation() - center;
      if (offset.dot(direction) <= 0.0)
        break;
      ray.push_back(segment[static_cast<std::size_t>(index)]);
    }
    return ray;
  };

  ToolPathSegment forward = collect(static_cast<int>(closest), static_cast<int>(segment.size()), 1);
  ToolPathSegment backward = collect(static_cast<int>(closest), -1, -1);
  if (backward.size() > forward.size())
    return backward;
  return forward;
}

ToolPaths cutRay(const pcl::PolygonMesh& mesh, const Eigen::Vector3d& direction, const Eigen::Vector3d& origin)
{
  auto planner = std::make_unique<PlaneSlicerRasterPlanner>(std::make_unique<FixedDirectionGenerator>(direction),
                                                            std::make_unique<FixedOriginGenerator>(origin));
  planner->setLineSpacing(kSinglePlaneSpacing);

  ToolPaths rays;
  for (ToolPath& tool_path : planner->plan(mesh))
  {
    ToolPath ray;
    for (ToolPathSegment& segment : tool_path)
    {
      ToolPathSegment clipped = clipOutward(segment, origin, direction);
      if (clipped.size() > 1)
        ray.push_back(std::move(clipped));
    }
    if (!ray.empty())
      rays.push_back(std::move(ray));
  }
  return rays;
}
}  // namespace

RadialSlicerRasterPlanner::RadialSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen,
                                                     OriginGenerator::ConstPtr origin_gen)
  : dir_gen_(std::move(dir_gen)), origin_gen_(std::move(origin_gen))
{
}

void RadialSlicerRasterPlanner::setRadialNumCuts(const int num_radial_cuts)
{
  if (num_radial_cuts < 1)
    throw std::runtime_error("RadialSlicerRasterPlanner requires at least one radial cut");
  num_radial_cuts_ = num_radial_cuts;
}

void RadialSlicerRasterPlanner::setCutSymmetry(const bool symmetric_cuts) { symmetric_cuts_ = symmetric_cuts; }

ToolPaths RadialSlicerRasterPlanner::plan(const pcl::PolygonMesh& mesh) const
{
  const Eigen::Vector3d cut_direction = dir_gen_->generate(mesh);
  const Eigen::Vector3d mesh_normal = meshNormal(mesh);
  Eigen::Vector3d cut_normal = cut_direction.cross(mesh_normal);
  if (cut_normal.squaredNorm() < 1e-12)
    throw std::runtime_error("RadialSlicerRasterPlanner cut direction is parallel to the mesh normal");
  cut_normal.normalize();

  const Eigen::Vector3d cut_origin = origin_gen_->generate(mesh);
  const double angle_step =
      (symmetric_cuts_ ? 2.0 : 1.0) * static_cast<double>(EIGEN_PI) / static_cast<double>(num_radial_cuts_);

  ToolPaths tool_paths;
  for (int cut = 0; cut < num_radial_cuts_; ++cut)
  {
    const Eigen::Vector3d direction =
        rotatedInPlane(cut_direction.normalized(), cut_normal, angle_step * static_cast<double>(cut));
    ToolPaths ray = cutRay(mesh, direction, cut_origin);
    tool_paths.insert(tool_paths.end(), std::make_move_iterator(ray.begin()), std::make_move_iterator(ray.end()));
  }
  return tool_paths;
}

}  // namespace noether
