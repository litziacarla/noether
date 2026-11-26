#pragma once

#include <noether_tpp/tool_path_planners/raster/raster_planner.h>

namespace noether
{
/**
 * @ingroup tool_path_planners
 * @brief Places crosses of a given width and height on a plane-slicer raster.
 * @details Cross centers lie on raster lines separated by the line spacing, and along each line by the cross spacing.
 * Each cross is the pair of diagonals of that rectangle, clipped to the diagonal length. Width or height at or below
 * zero skips planning and returns no tool paths. Point spacing, segment length, and normal averaging stay in tool path
 * modifiers. A positive minimum hole size is applied to each diagonal before it is clipped.
 */
class CrossSlicerRasterPlanner : public ToolPathPlanner
{
public:
  CrossSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen, OriginGenerator::ConstPtr origin_gen);

  void setLineSpacing(double line_spacing);
  void setCrossSpacing(double cross_spacing);
  void setCrossDimensions(double width, double height);
  void setMinHoleSize(double min_hole_size);

  ToolPaths plan(const pcl::PolygonMesh& mesh) const override;

private:
  DirectionGenerator::ConstPtr dir_gen_;
  OriginGenerator::ConstPtr origin_gen_;
  double line_spacing_{0.0};
  double cross_spacing_{0.0};
  double cross_width_{0.0};
  double cross_height_{0.0};
  double min_hole_size_{0.0};
};

}  // namespace noether
