#pragma once

#include <noether_tpp/core/tool_path_modifier.h>

#include <pcl/PolygonMesh.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace noether
{
/**
 * @ingroup tool_path_modifiers
 * @brief Replaces each waypoint normal with the average of mesh vertex normals inside a radius of that waypoint.
 * @details Run this after waypoint positions are final. The mesh must already carry vertex normals. A non-positive
 * radius leaves the waypoints unchanged. When the radius contains no vertices, the nearest vertex normal is used.
 */
class NormalsFromSearchRadiusModifier : public OneTimeToolPathModifier
{
public:
  NormalsFromSearchRadiusModifier(pcl::PolygonMesh mesh, double search_radius);

  ToolPaths modify(ToolPaths tool_paths) const override;

private:
  pcl::PolygonMesh mesh_;
  double search_radius_;
  pcl::PointCloud<pcl::PointNormal>::Ptr cloud_;
  pcl::KdTreeFLANN<pcl::PointNormal> tree_;
};

}  // namespace noether
