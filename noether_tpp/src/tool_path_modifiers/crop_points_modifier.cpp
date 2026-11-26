#include <noether_tpp/tool_path_modifiers/crop_points_modifier.h>
#include <noether_tpp/serialization.h>

#include <algorithm>
#include <cstddef>

namespace noether
{
CropPointsToolPathModifier::CropPointsToolPathModifier(const int crop_points)
  : OneTimeToolPathModifier(), crop_points_(std::max(crop_points, 0))
{
}

ToolPaths CropPointsToolPathModifier::modify(ToolPaths tool_paths) const
{
  if (crop_points_ <= 0)
    return tool_paths;

  const auto crop = static_cast<std::size_t>(crop_points_);
  for (ToolPath& tool_path : tool_paths)
  {
    for (ToolPathSegment& segment : tool_path)
    {
      if (segment.size() > crop * 2)
      {
        segment.erase(segment.begin(), segment.begin() + static_cast<std::ptrdiff_t>(crop));
        segment.erase(segment.end() - static_cast<std::ptrdiff_t>(crop), segment.end());
      }
      else
      {
        segment.clear();
      }
    }

    tool_path.erase(std::remove_if(tool_path.begin(), tool_path.end(),
                                   [](const ToolPathSegment& segment) { return segment.empty(); }),
                    tool_path.end());
  }

  return tool_paths;
}

}  // namespace noether

namespace YAML
{
/** @cond */
Node convert<noether::CropPointsToolPathModifier>::encode(const noether::CropPointsToolPathModifier& val)
{
  Node node;
  node["crop_points"] = val.crop_points_;
  return node;
}

bool convert<noether::CropPointsToolPathModifier>::decode(const Node& node, noether::CropPointsToolPathModifier& val)
{
  val.crop_points_ = std::max(getMember<int>(node, "crop_points"), 0);
  return true;
}
/** @endcond */
}  // namespace YAML
