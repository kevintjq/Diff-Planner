#include <cmath>
#include <deque>
#include <memory>

#include <OgreSceneNode.h>
#include <QPointer>
#include <nav_msgs/Odometry.h>
#include <pluginlib/class_list_macros.h>
#include <rviz/default_plugin/view_controllers/orbit_view_controller.h>
#include <rviz/display.h>
#include <rviz/display_context.h>
#include <rviz/ogre_helpers/axes.h>
#include <rviz/ogre_helpers/billboard_line.h>
#include <rviz/properties/bool_property.h>
#include <rviz/properties/color_property.h>
#include <rviz/properties/float_property.h>
#include <rviz/properties/int_property.h>
#include <rviz/properties/ros_topic_property.h>
#include <rviz/properties/tf_frame_property.h>
#include <rviz/properties/vector_property.h>
#include <rviz/validate_floats.h>
#include <rviz/view_manager.h>

namespace rviz_plugins
{
class OdometryTrail : public rviz::Display
{
public:
  OdometryTrail()
  {
    topic_ = new rviz::RosTopicProperty("Topic", "", "nav_msgs/Odometry",
        "Odometry source for both axes and trail.", this, &OdometryTrail::subscribe);
    raw_ = new rviz::BoolProperty("Use Raw Pose", false,
        "Use pose coordinates directly in the fixed frame, as Diff-Planner does. "
        "Disable to transform the message frame using TF.", this, &OdometryTrail::reset);
    follow_ = new rviz::BoolProperty("Follow UAV", false,
        "Center the Orbit view on the UAV, then follow its position. Pan to offset the view. "
        "Use the fixed frame as Target Frame.", this, [this] { followed_focal_.clear(); });
    follow_yaw_ = new rviz::BoolProperty("Follow Yaw", true,
        "Rotate with the UAV heading while Follow UAV is enabled. Drag to adjust the viewing angle.",
        this);
    show_axes_ = new rviz::BoolProperty("Show Axes", true, "Show the current pose.", this);
    length_ = new rviz::FloatProperty("Axes Length", 0.5, "Length in metres.", this);
    radius_ = new rviz::FloatProperty("Axes Radius", 0.065, "Radius in metres.", this);
    show_path_ = new rviz::BoolProperty("Show Path", true, "Show the stored trail.", this);
    color_ = new rviz::ColorProperty("Color", QColor(29, 108, 212), "Trail color.", this);
    width_ = new rviz::FloatProperty("Line Width", 0.05, "Width in metres.", this);
    keep_ = new rviz::IntProperty("Keep", 3000, "Maximum number of trail samples.", this);
    keep_->setMin(2);
    keep_->setMax(10000);
    for (auto* size : {length_, radius_, width_})
      size->setMin(0.001);
    rviz::Property* controls[] = {show_axes_, length_, radius_, show_path_, color_, width_, keep_};
    for (auto* property : controls)
      property->connect(this, &OdometryTrail::refresh);
  }

  void setTopic(const QString& topic, const QString&) override { topic_->setValue(topic); }

  void reset() override
  {
    rviz::Display::reset();
    points_.clear();
    if (line_)
      line_->clear();
    axes_.reset();
    followed_focal_.clear();
  }

private:
  void onInitialize() override
  {
    line_.reset(new rviz::BillboardLine(scene_manager_, scene_node_));
    line_->setMaxPointsPerLine(10000);
  }

  void onEnable() override { subscribe(); }
  void onDisable() override
  {
    sub_.shutdown();
    reset();
  }
  void fixedFrameChanged() override { reset(); }

  void update(float, float) override
  {
    if (!follow_->getBool() || !axes_)
      return;

    auto* view = dynamic_cast<rviz::OrbitViewController*>(context_->getViewManager()->getCurrent());
    if (!view || view->getClassId() != "rviz/Orbit")
    {
      followed_focal_.clear();
      return;
    }
    auto* target = dynamic_cast<rviz::TfFrameProperty*>(view->subProp("Target Frame"));
    auto* focal = dynamic_cast<rviz::VectorProperty*>(view->subProp("Focal Point"));
    if (!target || target->getFrame() != fixed_frame_ || !focal)
    {
      followed_focal_.clear();
      return;
    }

    const auto& position = axes_->getPosition();
    auto heading = axes_->getOrientation().xAxis();
    heading.z = 0;
    if (followed_focal_ != focal)
    {
      followed_focal_ = focal;
      focal->setVector(position);
    }
    else
    {
      auto offset = focal->getVector() - last_follow_position_;
      // The signed turn of the horizontal body X axis stays continuous across +/- pi.
      float turn = 0;
      if (follow_yaw_->getBool() && !heading.isZeroLength() && !last_heading_.isZeroLength())
        turn = std::atan2(last_heading_.crossProduct(heading).z, last_heading_.dotProduct(heading));
      if (turn != 0)
      {
        // Orbit::yaw subtracts its argument; inverted views reverse that convention.
        const bool inverted = view->subProp("Invert Z Axis")->getValue().toBool();
        view->yaw(inverted ? turn : -turn);
        offset = Ogre::Quaternion(Ogre::Radian(turn), Ogre::Vector3::UNIT_Z) * offset;
      }
      if (position != last_follow_position_ || turn != 0)
        focal->setVector(position + offset);
    }
    last_follow_position_ = position;
    last_heading_ = heading;
  }

  void subscribe()
  {
    if (!initialized() || !isEnabled())
      return;
    sub_.shutdown();
    reset();
    if (topic_->getTopic().isEmpty())
      return;
    try
    {
      sub_ = update_nh_.subscribe(topic_->getTopicStd(), 5, &OdometryTrail::receive, this);
      setStatus(rviz::StatusProperty::Warn, "Topic", "Waiting for odometry");
    }
    catch (const ros::Exception& e)
    {
      setStatus(rviz::StatusProperty::Error, "Topic", e.what());
    }
  }

  void receive(const nav_msgs::Odometry::ConstPtr& msg)
  {
    const auto& pose = msg->pose.pose;
    const auto& p = pose.position;
    const auto& q = pose.orientation;
    Ogre::Vector3 position(p.x, p.y, p.z);
    Ogre::Quaternion orientation(q.w, q.x, q.y, q.z);
    if (!rviz::validateFloats(pose) || orientation.Norm() < 1e-8)
    {
      setStatus(rviz::StatusProperty::Error, "Topic", "Invalid odometry pose");
      return;
    }
    if (!raw_->getBool() &&
        !context_->getFrameManager()->transform(msg->header, pose, position, orientation))
    {
      setStatus(rviz::StatusProperty::Error, "Topic", "No transform to the fixed frame");
      return;
    }
    if (msg->header.stamp < last_stamp_ || msg->header.frame_id != frame_)
      reset();
    last_stamp_ = msg->header.stamp;
    frame_ = msg->header.frame_id;
    if (!axes_)
    {
      axes_.reset(new rviz::Axes(scene_manager_, scene_node_, length_->getFloat(), radius_->getFloat()));
      axes_->getSceneNode()->setVisible(show_axes_->getBool());
    }
    orientation.normalise();
    axes_->setPosition(position);
    axes_->setOrientation(orientation);
    // Sample by distance so a stationary vehicle does not consume the whole history.
    if (points_.empty() || points_.back().distance(position) >= 0.03f)
    {
      points_.push_back(position);
      redrawPath();
    }
    setStatus(rviz::StatusProperty::Ok, "Topic", QString::fromStdString(frame_));
    queueRender();
  }

  void refresh()
  {
    if (!initialized())
      return;
    if (axes_)
    {
      axes_->set(length_->getFloat(), radius_->getFloat());
      axes_->getSceneNode()->setVisible(show_axes_->getBool());
    }
    if (line_)
      redrawPath();
    queueRender();
  }

  void redrawPath()
  {
    while (points_.size() > static_cast<size_t>(keep_->getInt()))
      points_.pop_front();
    line_->clear();
    if (!show_path_->getBool() || points_.size() < 2)
      return;
    line_->setLineWidth(width_->getFloat());
    auto color = color_->getOgreColor();
    color.a = 0.85f;
    for (const auto& point : points_)
      line_->addPoint(point, color);
  }

  rviz::RosTopicProperty* topic_;
  rviz::BoolProperty *raw_, *follow_, *follow_yaw_, *show_axes_, *show_path_;
  QPointer<rviz::VectorProperty> followed_focal_;
  Ogre::Vector3 last_follow_position_;
  Ogre::Vector3 last_heading_;
  rviz::FloatProperty *length_, *radius_, *width_;
  rviz::ColorProperty* color_;
  rviz::IntProperty* keep_;
  std::unique_ptr<rviz::Axes> axes_;
  std::unique_ptr<rviz::BillboardLine> line_;
  std::deque<Ogre::Vector3> points_;
  ros::Time last_stamp_;
  std::string frame_;
  ros::Subscriber sub_;
};
}  // namespace rviz_plugins

PLUGINLIB_EXPORT_CLASS(rviz_plugins::OdometryTrail, rviz::Display)
