#include <noether_tpp/tool_path_planners/raster/spiral_slicer_raster_planner.h>
#include <noether_tpp/tool_path_modifiers/direction_of_travel_orientation_modifier.h>
#include <noether_tpp/utils.h>

#include <pcl/common/common.h>
#include <pcl/common/pca.h>
#include <pcl/conversions.h>
#include <pcl/io/vtk_lib_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <vtkCellLocator.h>
#include <vtkGenericCell.h>
#include <vtkNew.h>
#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

namespace noether
{
namespace
{
constexpr double kEpsilon = 1e-6;
// Near the center the radius is smaller than the point spacing; keep at least eight samples per turn there.
constexpr double kMaxThetaStep = static_cast<double>(EIGEN_PI) / 4.0;

void principalAxes(const pcl::PolygonMesh& mesh, Eigen::Vector3d& centroid, Eigen::Matrix3d& axes)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::fromPCLPointCloud2(mesh.cloud, *cloud);
  if (cloud->size() < 3)
    throw std::runtime_error("SpiralSlicerRasterPlanner requires a mesh with at least 3 vertices");

  pcl::PCA<pcl::PointXYZ> pca;
  pca.setInputCloud(cloud);

  pcl::PointCloud<pcl::PointXYZ> projected;
  pca.project(*cloud, projected);
  pcl::PointXYZ min_point;
  pcl::PointXYZ max_point;
  pcl::getMinMax3D(projected, min_point, max_point);
  const Eigen::Array3f scales = max_point.getArray3fMap() - min_point.getArray3fMap();

  centroid = pca.getMean().head<3>().cast<double>();
  axes = (pca.getEigenVectors().array().rowwise() * scales.transpose()).cast<double>();
  if (axes.col(0).sum() < 0.0)
    axes.col(0) *= -1.0;
  if (axes.col(1).sum() < 0.0)
    axes.col(1) *= -1.0;
  axes.col(2) = axes.col(0).cross(axes.col(1)).normalized() * scales(2);
}

double spiralReach(const Eigen::Matrix3d& axes, const Eigen::Vector3d& centroid, const Eigen::Vector3d& center,
                   const Eigen::Vector3d& x_axis, const Eigen::Vector3d& y_axis)
{
  Eigen::MatrixXi corner_mask(3, 8);
  // clang-format off
  corner_mask <<
      1, -1, 1, -1, 1, -1, 1, -1,
      1, 1, -1, -1, 1, 1, -1, -1,
      1, 1, 1, 1, -1, -1, -1, -1;
  // clang-format on

  Eigen::MatrixXd corners = (axes / 2.0) * corner_mask.cast<double>();
  corners.colwise() += centroid;

  double reach = 0.0;
  for (Eigen::Index col = 0; col < corners.cols(); ++col)
  {
    const Eigen::Vector3d offset = corners.col(col) - center;
    reach = std::max(reach, std::hypot(offset.dot(x_axis), offset.dot(y_axis)));
  }
  return reach;
}

Eigen::Vector3d averageVertexNormal(const pcl::PolygonMesh& mesh)
{
  pcl::PointCloud<pcl::PointNormal> cloud;
  pcl::fromPCLPointCloud2(mesh.cloud, cloud);

  Eigen::Vector3d average = Eigen::Vector3d::Zero();
  for (const pcl::PointNormal& point : cloud)
  {
    const Eigen::Vector3d normal = point.getNormalVector3fMap().cast<double>();
    if (normal.allFinite())
      average += normal;
  }
  if (average.squaredNorm() < kEpsilon)
    return Eigen::Vector3d::UnitZ();
  return average.normalized();
}

bool projectOntoMesh(vtkCellLocator* locator, const Eigen::Vector3d& plane_point, const Eigen::Vector3d& mesh_normal,
                     double ray_length, Eigen::Vector3d& hit, vtkIdType& cell_id)
{
  const double tolerance = 1e-6;
  const double approach = 1e-5;
  double best = std::numeric_limits<double>::max();
  bool found = false;
  vtkNew<vtkGenericCell> cell;

  auto consider = [&](const Eigen::Vector3d& start, const Eigen::Vector3d& end) {
    double t = 0.0;
    double intersection[3];
    double pcoords[3];
    int sub_id = 0;
    vtkIdType candidate_cell = -1;
    if (locator->IntersectWithLine(start.data(), end.data(), tolerance, t, intersection, pcoords, sub_id,
                                   candidate_cell, cell) == 0)
      return;

    const Eigen::Vector3d candidate(intersection[0], intersection[1], intersection[2]);
    const double distance = (candidate - plane_point).norm();
    if (distance < best)
    {
      best = distance;
      hit = candidate;
      cell_id = candidate_cell;
      found = true;
    }
  };

  const Eigen::Vector3d normal = mesh_normal.normalized();
  consider(plane_point - normal * approach, plane_point + normal * ray_length);
  consider(plane_point + normal * approach, plane_point - normal * ray_length);
  return found;
}

Eigen::Vector3d faceNormalAt(const pcl::PolygonMesh& mesh, vtkIdType cell_id, const Eigen::Vector3d& mesh_normal)
{
  if (cell_id < 0 || static_cast<std::size_t>(cell_id) >= mesh.polygons.size())
    return mesh_normal;

  const pcl::Vertices& polygon = mesh.polygons[static_cast<std::size_t>(cell_id)];
  if (polygon.vertices.size() < 3)
    return mesh_normal;

  Eigen::Vector3d normal = getFaceNormal(mesh, polygon).cast<double>();
  if (!normal.allFinite() || normal.squaredNorm() < kEpsilon)
    return mesh_normal;
  if (normal.dot(mesh_normal) < 0.0)
    normal *= -1.0;
  return normal.normalized();
}

Eigen::Isometry3d poseOnSurface(const Eigen::Vector3d& point, const Eigen::Vector3d& normal,
                                const Eigen::Vector3d& travel_hint)
{
  Eigen::Vector3d y = normal.cross(travel_hint);
  if (y.squaredNorm() < kEpsilon)
    y = normal.cross(Eigen::Vector3d::UnitX());
  if (y.squaredNorm() < kEpsilon)
    y = normal.cross(Eigen::Vector3d::UnitY());
  y.normalize();
  const Eigen::Vector3d x = y.cross(normal).normalized();

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = point;
  pose.linear().col(0) = x;
  pose.linear().col(1) = y;
  pose.linear().col(2) = normal.normalized();
  return pose;
}
}  // namespace

SpiralSlicerRasterPlanner::SpiralSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen,
                                                     OriginGenerator::ConstPtr origin_gen)
  : dir_gen_(std::move(dir_gen)), origin_gen_(std::move(origin_gen))
{
}

void SpiralSlicerRasterPlanner::setLineSpacing(const double line_spacing) { line_spacing_ = line_spacing; }

void SpiralSlicerRasterPlanner::setPointSpacing(const double point_spacing) { point_spacing_ = point_spacing; }

void SpiralSlicerRasterPlanner::setMinHoleSize(const double min_hole_size) { min_hole_size_ = min_hole_size; }

void SpiralSlicerRasterPlanner::setCenterOffset(const double delta_x, const double delta_y)
{
  delta_x_ = delta_x;
  delta_y_ = delta_y;
}

ToolPaths SpiralSlicerRasterPlanner::plan(const pcl::PolygonMesh& mesh) const
{
  if (line_spacing_ <= kEpsilon || point_spacing_ <= kEpsilon)
    return {};
  if (!hasNormals(mesh.cloud))
  {
    throw std::runtime_error(
        "SpiralSlicerRasterPlanner requires vertex normals. Use a mesh modifier to generate them before planning.");
  }

  Eigen::Vector3d centroid;
  Eigen::Matrix3d axes;
  principalAxes(mesh, centroid, axes);

  Eigen::Vector3d mesh_normal = axes.col(2).normalized();
  if (mesh_normal.dot(averageVertexNormal(mesh)) < 0.0)
    mesh_normal *= -1.0;

  Eigen::Vector3d x_axis = dir_gen_->generate(mesh);
  x_axis = x_axis - mesh_normal * x_axis.dot(mesh_normal);
  if (x_axis.squaredNorm() < kEpsilon)
    throw std::runtime_error("SpiralSlicerRasterPlanner cut direction is parallel to the mesh normal");
  x_axis.normalize();
  const Eigen::Vector3d y_axis = mesh_normal.cross(x_axis).normalized();

  const Eigen::Vector3d center = origin_gen_->generate(mesh) + delta_x_ * x_axis + delta_y_ * y_axis;
  const double radius_limit = spiralReach(axes, centroid, center, x_axis, y_axis);
  const double pitch = line_spacing_ / (2.0 * static_cast<double>(EIGEN_PI));
  if (pitch <= kEpsilon || radius_limit <= kEpsilon)
    return {};

  vtkSmartPointer<vtkPolyData> mesh_data = vtkSmartPointer<vtkPolyData>::New();
  pcl::io::mesh2vtk(mesh, mesh_data);
  mesh_data->BuildLinks();
  mesh_data->BuildCells();

  vtkNew<vtkCellLocator> cell_locator;
  cell_locator->SetDataSet(mesh_data);
  cell_locator->BuildLocator();

  const double theta_limit = radius_limit / pitch;
  const double ray_length = std::max(axes.colwise().norm().maxCoeff(), radius_limit);
  const double gap_distance = std::max(min_hole_size_, 2.0 * point_spacing_);

  ToolPath spiral;
  ToolPathSegment segment;
  bool has_previous = false;
  Eigen::Vector3d previous_point = Eigen::Vector3d::Zero();

  auto flush = [&]() {
    if (segment.size() > 1)
      spiral.push_back(std::move(segment));
    segment.clear();
    has_previous = false;
  };

  for (double theta = 0.0; theta <= theta_limit + kEpsilon;)
  {
    const double radius = pitch * theta;
    const Eigen::Vector3d plane_point =
        center + (radius * std::cos(theta)) * x_axis + (radius * std::sin(theta)) * y_axis;

    Eigen::Vector3d hit;
    vtkIdType cell_id = -1;
    if (projectOntoMesh(cell_locator, plane_point, mesh_normal, ray_length, hit, cell_id))
    {
      if (has_previous && (hit - previous_point).norm() > gap_distance)
        flush();

      Eigen::Vector3d travel = x_axis;
      if (has_previous && (hit - previous_point).norm() > kEpsilon)
        travel = (hit - previous_point).normalized();

      segment.push_back(poseOnSurface(hit, faceNormalAt(mesh, cell_id, mesh_normal), travel));
      previous_point = hit;
      has_previous = true;
    }
    else if (has_previous)
    {
      flush();
    }

    const double arc_scale = std::sqrt(radius * radius + pitch * pitch);
    theta += std::min(point_spacing_ / arc_scale, kMaxThetaStep);
  }
  flush();

  if (spiral.empty())
    return {};

  ToolPaths tool_paths;
  tool_paths.push_back(std::move(spiral));
  return DirectionOfTravelOrientationModifier().modify(tool_paths);
}

}  // namespace noether
