#pragma once

#include <noether_tpp/core/tool_path_modifier.h>

namespace noether
{
/**
 * @ingroup tool_path_modifiers
 * @brief Orders the waypoints of each cross diagonal along that diagonal.
 * @details Each cross stays in the order the planner emitted it. Within a diagonal, waypoints are ordered from the
 * current start toward the current end so a reversed cut is flipped without mixing the two arms.
 */
struct CrossRasterOrganizationModifier : ToolPathModifier
{
  using ToolPathModifier::ToolPathModifier;

  ToolPaths modify(ToolPaths tool_paths) const override;
};

}  // namespace noether
