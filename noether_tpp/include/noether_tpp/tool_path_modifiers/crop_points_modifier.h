#pragma once

#include <noether_tpp/core/tool_path_modifier.h>
#include <noether_tpp/macros.h>

FWD_DECLARE_YAML_STRUCTS()

namespace noether
{
/**
 * @brief Removes the same number of waypoints from both ends of every tool path segment
 * @details A segment that does not have more than twice that many waypoints is dropped.
 * @ingroup tool_path_modifiers
 */
class CropPointsToolPathModifier : public OneTimeToolPathModifier
{
public:
  /**
   * @brief Constructor
   * @param crop_points Number of waypoints to remove from each end. Zero leaves the paths unchanged.
   */
  explicit CropPointsToolPathModifier(const int crop_points);

  ToolPaths modify(ToolPaths tool_paths) const override;

protected:
  CropPointsToolPathModifier() = default;
  DECLARE_YAML_FRIEND_CLASSES(CropPointsToolPathModifier);

  int crop_points_{0};
};

}  // namespace noether

FWD_DECLARE_YAML_CONVERT(noether::CropPointsToolPathModifier);
