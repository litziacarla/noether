#pragma once

#include <noether_tpp/tool_path_planners/raster/raster_planner.h>

namespace noether
{
/**
 * @ingroup tool_path_planners
 * @brief Two plane-slicer rasters whose cut directions differ by an intersection angle.
 * @details The direction generator defines the reference raster direction. The primary cut is rotated from that
 * direction by half of the complement of the intersection angle, and the secondary cut is the primary cut rotated by
 * the intersection angle. Each family is planned with PlaneSlicerRasterPlanner. Spacing, hole joining, and normal
 * averaging stay in tool path modifiers.
 */
class GridSlicerRasterPlanner : public ToolPathPlanner
{
public:
  GridSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen, OriginGenerator::ConstPtr origin_gen);

  void setLineSpacing(double line_spacing);
  void setIntersectionAngle(double intersection_angle);

  ToolPaths plan(const pcl::PolygonMesh& mesh) const override;

private:
  DirectionGenerator::ConstPtr dir_gen_;
  OriginGenerator::ConstPtr origin_gen_;
  double line_spacing_{0.0};
  double intersection_angle_{EIGEN_PI / 2.0};
};

}  // namespace noether
