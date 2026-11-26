#pragma once

#include <noether_tpp/tool_path_planners/raster/raster_planner.h>

namespace noether
{
/**
 * @ingroup tool_path_planners
 * @brief Projects one Archimedean spiral onto the mesh.
 * @details The spiral is centered on the origin generator. setCenterOffset shifts that center in the plane spanned by
 * the cut direction and the in-plane axis perpendicular to the mesh normal. line_spacing is the radial pitch.
 * point_spacing is the arc distance between samples. A projection gap larger than the minimum hole size starts a new
 * segment. Waypoint normals start as the hit face normal; search-radius averaging and minimum segment length stay in
 * tool path modifiers.
 */
class SpiralSlicerRasterPlanner : public ToolPathPlanner
{
public:
  SpiralSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen, OriginGenerator::ConstPtr origin_gen);

  void setLineSpacing(double line_spacing);
  void setPointSpacing(double point_spacing);
  void setMinHoleSize(double min_hole_size);
  void setCenterOffset(double delta_x, double delta_y);

  ToolPaths plan(const pcl::PolygonMesh& mesh) const override;

private:
  DirectionGenerator::ConstPtr dir_gen_;
  OriginGenerator::ConstPtr origin_gen_;
  double line_spacing_{0.0};
  double point_spacing_{0.0};
  double min_hole_size_{0.0};
  double delta_x_{0.0};
  double delta_y_{0.0};
};

}  // namespace noether
