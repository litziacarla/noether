#pragma once

#include <noether_tpp/tool_path_planners/raster/raster_planner.h>

namespace noether
{
/**
 * @ingroup tool_path_planners
 * @brief Cuts rays that start at the origin and leave it at equal angles.
 * @details Each cut is one plane through the origin. Only the half of that cut that travels along the rotated cut
 * direction is kept. Symmetric cuts cover a full turn. Otherwise the cuts cover a half turn. Point spacing, hole
 * joining, minimum segment length, and normal averaging stay in tool path modifiers.
 */
class RadialSlicerRasterPlanner : public ToolPathPlanner
{
public:
  RadialSlicerRasterPlanner(DirectionGenerator::ConstPtr dir_gen, OriginGenerator::ConstPtr origin_gen);

  void setRadialNumCuts(int num_radial_cuts);
  void setCutSymmetry(bool symmetric_cuts);

  ToolPaths plan(const pcl::PolygonMesh& mesh) const override;

private:
  DirectionGenerator::ConstPtr dir_gen_;
  OriginGenerator::ConstPtr origin_gen_;
  int num_radial_cuts_{1};
  bool symmetric_cuts_{true};
};

}  // namespace noether
