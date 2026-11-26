#pragma once

#include <noether_tpp/core/tool_path_modifier.h>
#include <noether_tpp/macros.h>

FWD_DECLARE_YAML_STRUCTS()

namespace noether
{
/**
 * @brief Removes the same number of rasters from both ends of a tool path list
 * @details When the travel direction changes by more than about 60 degrees, each direction is cropped on its own.
 * A single-direction raster is one group, so both ends of that raster are removed. A grid keeps both cut families
 * and removes the outer lines of each family.
 * @ingroup tool_path_modifiers
 */
class CropLinesToolPathModifier : public OneTimeToolPathModifier
{
public:
  /**
   * @brief Constructor
   * @param crop_lines Number of rasters to remove from each end. Zero leaves the paths unchanged.
   */
  explicit CropLinesToolPathModifier(const int crop_lines);

  ToolPaths modify(ToolPaths tool_paths) const override;

protected:
  CropLinesToolPathModifier() = default;
  DECLARE_YAML_FRIEND_CLASSES(CropLinesToolPathModifier);

  int crop_lines_{0};
};

}  // namespace noether

FWD_DECLARE_YAML_CONVERT(noether::CropLinesToolPathModifier);
