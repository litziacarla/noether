#include <noether_tpp/tool_path_planners/raster/cross_slicer_raster_planner.h>

#include <Eigen/Geometry>
#include <noether_tpp/tool_path_modifiers/join_close_segments_modifier.h>
#include <noether_tpp/tool_path_modifiers/uniform_spacing_modifier.h>
#include <noether_tpp/tool_path_planners/raster/direction_generators/fixed_direction_generator.h>
#include <noether_tpp/tool_path_planners/raster/origin_generators/fixed_origin_generator.h>
#include <noether_tpp/tool_path_planners/raster/plane_slicer_raster_planner.h>

#include <pcl/common/pca.h>
#include <pcl/conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace noether
{
namespace
{
constexpr double kSinglePlaneSpacing = 1.0e6;
constexpr double kCenterTolerance = 1.0e-2;
constexpr double kMinimumLengthFraction = 0.90;
constexpr double kLengthMismatchFraction = 0.20;

Eigen::Vector3d meshNormal(const pcl::PolygonMesh& mesh)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromPCLPointCloud2(mesh.cloud, *cloud);
  if (cloud->size() < 3)
    throw std::runtime_error("CrossSlicerRasterPlanner requires a mesh with at least 3 vertices");

  pcl::PCA<pcl::PointXYZ> pca;
  pca.setInputCloud(cloud);
  return pca.getEigenVectors().col(2).cast<double>().normalized();
}

double polylineLength(const ToolPathSegment& segment)
{
  double length = 0.0;
  for (std::size_t i = 1; i < segment.size(); ++i)
    length += (segment[i].translation() - segment[i - 1].translation()).norm();
  return length;
}

Eigen::Isometry3d interpolatePose(const Eigen::Isometry3d& from, const Eigen::Isometry3d& to, const double distance)
{
  const Eigen::Vector3d delta = to.translation() - from.translation();
  const double span = delta.norm();
  const double t = span > 1e-12 ? std::clamp(distance / span, 0.0, 1.0) : 0.0;
  const Eigen::Vector3d direction = span > 1e-12 ? Eigen::Vector3d(delta / span) : Eigen::Vector3d::Zero();

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = from.translation() + direction * distance;
  pose.linear() = Eigen::Quaterniond(from.linear()).slerp(t, Eigen::Quaterniond(to.linear())).toRotationMatrix();
  return pose;
}

ToolPathSegment clipAroundCenter(const ToolPathSegment& segment, const Eigen::Vector3d& center, const double half_length)
{
  if (segment.size() < 2 || !(half_length > 0.0))
    return {};

  std::size_t center_index = 0;
  double best_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < segment.size(); ++i)
  {
    const double distance = (segment[i].translation() - center).squaredNorm();
    if (distance < best_distance)
    {
      best_distance = distance;
      center_index = i;
    }
  }
  if (best_distance > kCenterTolerance * kCenterTolerance)
    return {};

  std::vector<Eigen::Isometry3d> backward;
  double accumulated = 0.0;
  for (std::size_t i = center_index; i > 0 && accumulated < half_length; --i)
  {
    const double segment_length = (segment[i].translation() - segment[i - 1].translation()).norm();
    if (accumulated + segment_length <= half_length)
    {
      backward.push_back(segment[i - 1]);
      accumulated += segment_length;
    }
    else
    {
      backward.push_back(interpolatePose(segment[i], segment[i - 1], half_length - accumulated));
      break;
    }
  }

  ToolPathSegment clipped;
  clipped.insert(clipped.end(), backward.rbegin(), backward.rend());
  clipped.push_back(segment[center_index]);

  accumulated = 0.0;
  for (std::size_t i = center_index + 1; i < segment.size() && accumulated < half_length; ++i)
  {
    const double segment_length = (segment[i].translation() - segment[i - 1].translation()).norm();
    if (accumulated + segment_length <= half_length)
    {
      clipped.push_back(segment[i]);
      accumulated += segment_length;
    }
    else
    {
      clipped.push_back(interpolatePose(segment[i - 1], segment[i], half_length - accumulated));
      break;
    }
  }

  return clipped.size() >= 2 ? clipped : ToolPathSegment{};
}

ToolPathSegment closestSegment(const ToolPaths& cuts, const Eigen::Vector3d& center)
{
  ToolPathSegment closest;
  double best_distance = std::numeric_limits<double>::infinity();
  for (const ToolPath& path : cuts)
  {
    for (const ToolPathSegment& segment : path)
    {
      for (const ToolPathWaypoint& waypoint : segment)
      {
        const double distance = (waypoint.translation() - center).squaredNorm();
        if (distance < best_distance)
        {
          best_distance = distance;
          closest = segment;
        }
      }
    }
  }
  return closest;
}

ToolPathSegment cutDiagonal(const pcl::PolygonMesh& mesh,
                            const Eigen::Vector3d& center,
                            const Eigen::Vector3d& direction,
                            const double half_length,
                            const double min_hole_size)
{
  auto planner = std::make_unique<PlaneSlicerRasterPlanner>(std::make_unique<FixedDirectionGenerator>(direction),
                                                            std::make_unique<FixedOriginGenerator>(center));
  planner->setLineSpacing(kSinglePlaneSpacing);

  ToolPaths cuts;
  try
  {
    cuts = planner->plan(mesh);
  }
  catch (const std::exception&)
  {
    return {};
  }

  if (min_hole_size > 0.0)
    cuts = JoinCloseSegmentsToolPathModifier(min_hole_size).modify(std::move(cuts));

  return clipAroundCenter(closestSegment(cuts, center), center, half_length);
}

bool isCompleteCross(const ToolPathSegment& first, const ToolPathSegment& second, const double diagonal_length)
{
  if (first.size() < 2 || second.size() < 2)
    return false;

  const double first_length = polylineLength(first);
  const double second_length = polylineLength(second);
  const double minimum_length = diagonal_length * kMinimumLengthFraction;
  if (first_length < minimum_length || second_length < minimum_length)
    return false;

  const double longest = std::max(first_length, second_length);
  return longest > 0.0 && std::abs(first_length - second_length) / longest <= kLengthMismatchFraction;
}
}  // namespace

CrossSlicerRasterPlanner::CrossSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen, OriginGenerator::ConstPtr origin_gen)
  : dir_gen_(std::move(dir_gen)), origin_gen_(std::move(origin_gen))
{
}

void CrossSlicerRasterPlanner::setLineSpacing(const double line_spacing) { line_spacing_ = line_spacing; }

void CrossSlicerRasterPlanner::setCrossSpacing(const double cross_spacing) { cross_spacing_ = cross_spacing; }

void CrossSlicerRasterPlanner::setCrossDimensions(const double width, const double height)
{
  cross_width_ = width;
  cross_height_ = height;
}

void CrossSlicerRasterPlanner::setMinHoleSize(const double min_hole_size) { min_hole_size_ = min_hole_size; }

ToolPaths CrossSlicerRasterPlanner::plan(const pcl::PolygonMesh& mesh) const
{
  if (cross_width_ <= 0.0 || cross_height_ <= 0.0)
    return {};

  if (line_spacing_ <= 0.0 || cross_spacing_ <= 0.0)
    throw std::runtime_error("CrossSlicerRasterPlanner line spacing and cross spacing must be positive");

  const Eigen::Vector3d cut_direction = dir_gen_->generate(mesh).normalized();
  const Eigen::Vector3d mesh_normal = meshNormal(mesh);
  const Eigen::Vector3d cut_normal = cut_direction.cross(mesh_normal);
  if (cut_normal.squaredNorm() < 1e-12)
    throw std::runtime_error("CrossSlicerRasterPlanner cut direction is parallel to the mesh normal");
  const Eigen::Vector3d step = cut_normal.normalized();
  const Eigen::Vector3d cut_origin = origin_gen_->generate(mesh);

  auto center_planner = std::make_unique<PlaneSlicerRasterPlanner>(std::make_unique<FixedDirectionGenerator>(cut_direction),
                                                                   std::make_unique<FixedOriginGenerator>(cut_origin));
  center_planner->setLineSpacing(line_spacing_);
  ToolPaths center_lines = UniformSpacingModifier(cross_spacing_, 1L, true).modify(center_planner->plan(mesh));

  const Eigen::Vector3d first_diagonal = (cross_width_ * cut_direction + cross_height_ * step).normalized();
  const Eigen::Vector3d second_diagonal = (cross_width_ * cut_direction - cross_height_ * step).normalized();
  const double diagonal_length = std::hypot(cross_width_, cross_height_);
  const double half_length = diagonal_length / 2.0;

  ToolPaths crosses;
  for (const ToolPath& line : center_lines)
  {
    for (const ToolPathSegment& segment : line)
    {
      for (const ToolPathWaypoint& center_waypoint : segment)
      {
        const Eigen::Vector3d center = center_waypoint.translation();
        const ToolPathSegment first = cutDiagonal(mesh, center, first_diagonal, half_length, min_hole_size_);
        const ToolPathSegment second = cutDiagonal(mesh, center, second_diagonal, half_length, min_hole_size_);
        if (!isCompleteCross(first, second, diagonal_length))
          continue;

        ToolPath cross;
        cross.push_back(first);
        cross.push_back(second);
        crosses.push_back(std::move(cross));
      }
    }
  }

  return crosses;
}

}  // namespace noether
