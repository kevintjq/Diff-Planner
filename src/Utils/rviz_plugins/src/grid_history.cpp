#include <array>
#include <cmath>
#include <cstring>
#include <deque>
#include <limits>
#include <unordered_set>

#include <boost/functional/hash.hpp>
#include <pluginlib/class_list_macros.h>
#include <rviz/default_plugin/point_cloud2_display.h>
#include <rviz/default_plugin/point_cloud_common.h>
#include <rviz/properties/bool_property.h>
#include <rviz/properties/float_property.h>
#include <rviz/properties/int_property.h>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace rviz_plugins
{
class GridHistory : public rviz::PointCloud2Display
{
  using Cloud = sensor_msgs::PointCloud2;
  using Cell = std::array<float, 3>;

public:
  GridHistory()
  {
    history_ = new rviz::BoolProperty("Keep History", true,
        "Keep previously observed grid cells, including stale obstacles. Turn off to clear.",
        this, &GridHistory::changeMode);
    limit_ = new rviz::IntProperty("Max Voxels", 300000,
        "Maximum number of unique cells. Oldest cells are discarded first.",
        this, &GridHistory::trim);
    limit_->setMin(1);
    limit_->setMax(1000000);
  }

  void reset() override
  {
    cells_.clear();
    seen_.clear();
    dirty_ = false;
    rviz::PointCloud2Display::reset();
  }

protected:
  void onInitialize() override
  {
    rviz::PointCloud2Display::onInitialize();
    changeMode();
  }

  void processMessage(const Cloud::ConstPtr& cloud) override
  {
    if (!history_->getBool())
      return rviz::PointCloud2Display::processMessage(cloud);

    // The planner publishes fixed-frame cell centres, not a moving LiDAR scan.
    if (cloud->header.frame_id != fixed_frame_.toStdString())
    {
      setStatus(rviz::StatusProperty::Error, "History", "Grid must be in the RViz fixed frame");
      return;
    }
    if (!cloud->width || !cloud->height)
      return;
    if (!validXYZ(*cloud))
    {
      setStatus(rviz::StatusProperty::Error, "History", "Expected a little-endian XYZ float32 grid");
      return;
    }
    for (size_t row = 0; row < cloud->height; ++row)
    {
      const auto* point = cloud->data.data() + row * cloud->row_step;
      for (size_t col = 0; col < cloud->width; ++col, point += cloud->point_step)
      {
        Cell cell;
        std::memcpy(cell.data(), point, 3 * sizeof(float));
        if (!std::isfinite(cell[0]) || !std::isfinite(cell[1]) || !std::isfinite(cell[2]))
          continue;
        // Ignore floating-point drift without tying the grid to RViz's visual box size.
        for (float& v : cell)
          v = std::round(v * 1000.0) / 1000.0;
        if (seen_.insert(cell).second)
        {
          cells_.push_back(cell);
          trim();
          dirty_ = true;
        }
      }
    }
    setStatus(rviz::StatusProperty::Ok, "History", QString::number(cells_.size()) + " voxels");
  }

  void update(float wall_dt, float ros_dt) override
  {
    // Submit at most one snapshot per render tick; reuse RViz's normal coloring and styles.
    if (dirty_ && !cells_.empty())
    {
      Cloud::Ptr snapshot(new Cloud);
      snapshot->header.frame_id = fixed_frame_.toStdString();
      snapshot->height = 1;
      snapshot->is_dense = true;
      sensor_msgs::PointCloud2Modifier modifier(*snapshot);
      modifier.setPointCloud2FieldsByString(1, "xyz");
      modifier.resize(cells_.size());
      auto* out = snapshot->data.data();
      for (const auto& cell : cells_)
      {
        std::memcpy(out, cell.data(), 3 * sizeof(float));
        out += snapshot->point_step;
      }
      rviz::PointCloud2Display::processMessage(snapshot);
      dirty_ = false;
    }
    rviz::PointCloud2Display::update(wall_dt, ros_dt);
  }

private:
  static bool validXYZ(const Cloud& cloud)
  {
    if (cloud.is_bigendian || cloud.point_step < 12 || cloud.fields.size() < 3 ||
        size_t(cloud.width) * cloud.point_step > cloud.row_step ||
        size_t(cloud.height) * cloud.row_step > cloud.data.size())
      return false;
    for (size_t i = 0; i < 3; ++i)
    {
      const auto& f = cloud.fields[i];
      if (f.name != std::string(1, "xyz"[i]) || f.offset != i * sizeof(float) ||
          f.datatype != sensor_msgs::PointField::FLOAT32 || f.count != 1)
        return false;
    }
    return true;
  }

  void trim()
  {
    while (cells_.size() > static_cast<size_t>(limit_->getInt()))
    {
      seen_.erase(cells_.front());
      cells_.pop_front();
      dirty_ = true;
    }
  }

  void changeMode()
  {
    auto* decay = point_cloud_common_->decay_time_property_;
    // Accumulating complete snapshots via the built-in decay timer would duplicate cells.
    decay->setMax(history_->getBool() ? 0.0f : std::numeric_limits<float>::max());
    decay->setHidden(history_->getBool());
    limit_->setHidden(!history_->getBool());
    if (initialized())
      reset();
  }

  rviz::BoolProperty* history_;
  rviz::IntProperty* limit_;
  std::deque<Cell> cells_;
  std::unordered_set<Cell, boost::hash<Cell>> seen_;
  bool dirty_ = false;
};
}  // namespace rviz_plugins

PLUGINLIB_EXPORT_CLASS(rviz_plugins::GridHistory, rviz::Display)
