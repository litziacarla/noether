#pragma once

#include <noether_tpp/core/tool_path_modifier.h>

namespace noether
{
/**
 * @ingroup tool_path_modifiers
 * @brief Orders a grid of tool paths without mixing the two cut directions.
 * @details Segments in each tool path are aligned with that path's direction of travel. Paths that share a direction
 * are then ordered along the raster step. A second direction, detected when travel turns by more than about 60
 * degrees, is ordered on its own and kept after the first group.
 */
struct GridRasterOrganizationModifier : ToolPathModifier
{
  using ToolPathModifier::ToolPathModifier;

  ToolPaths modify(ToolPaths tool_paths) const override;
};

}  // namespace noether
