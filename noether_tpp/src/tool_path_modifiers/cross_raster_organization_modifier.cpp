#include <noether_tpp/tool_path_modifiers/cross_raster_organization_modifier.h>

#include <algorithm>

namespace noether
{
ToolPaths CrossRasterOrganizationModifier::modify(ToolPaths tool_paths) const
{
  for (ToolPath& cross : tool_paths)
  {
    for (ToolPathSegment& diagonal : cross)
    {
      if (diagonal.size() < 2)
        continue;

      const Eigen::Vector3d origin = diagonal.front().translation();
      const Eigen::Vector3d direction = diagonal.back().translation() - origin;
      if (direction.squaredNorm() < 1e-12)
        continue;

      std::sort(diagonal.begin(), diagonal.end(), [&](const ToolPathWaypoint& a, const ToolPathWaypoint& b) {
        return (a.translation() - origin).dot(direction) < (b.translation() - origin).dot(direction);
      });
    }
  }

  return tool_paths;
}

}  // namespace noether
