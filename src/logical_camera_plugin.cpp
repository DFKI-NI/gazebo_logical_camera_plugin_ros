/*
 * Copyright (c) 2018, Federico Nardi
 * Copyright (c) 2022, Amos Smith (DFKI GmbH) and contributors
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *    * Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *
 *    * Redistributions in binary form must reproduce the above copyright
 *      notice, this list of conditions and the following disclaimer in the
 *      documentation and/or other materials provided with the distribution.
 *
 *    * Neither the name of the the copyright holder nor the names of its
 *      contributors may be used to endorse or promote products derived from
 *      this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <gazebo_logical_camera_plugin_ros/logical_camera_plugin.h>

#include <algorithm>
#include <cmath>
#include <set>
#include <sstream>
#include <vector>

using namespace gazebo;
using namespace ignition;
using namespace std;
using namespace ros;

GZ_REGISTER_SENSOR_PLUGIN(LogicalCameraPlugin);

namespace {

// One reported object as an oriented box in the camera frame (the logical image gives the model pose relative to the
// camera; the visual bounding box is in the model's own frame).
struct Seen {
  size_t index;   // into the logical image models
  ignition::math::Pose3d pose;   // model in the camera frame
  ignition::math::Vector3d lo, hi;   // local bounds
  bool occluder;   // models named in occlusion_ignore never hide objects
};

ignition::math::Vector3d ToLocal(const Seen &box, const ignition::math::Vector3d &p_cam)
{
  return box.pose.Rot().RotateVectorReverse(p_cam - box.pose.Pos());
}

// Slab test in the box frame: does the segment from the camera (the origin) to `target` (camera frame) cross the box
// before reaching the target?
bool SegmentCrossesBox(const ignition::math::Vector3d &target, const Seen &box)
{
  const ignition::math::Vector3d o = ToLocal(box, ignition::math::Vector3d(0, 0, 0));
  const ignition::math::Vector3d t = ToLocal(box, target);
  const ignition::math::Vector3d d = t - o;
  double t0 = 0.0, t1 = 1.0 - 1e-3;
  for (int k = 0; k < 3; ++k) {
    if (std::fabs(d[k]) < 1e-9) {
      if (o[k] < box.lo[k] || o[k] > box.hi[k]) return false;
    } else {
      double a = (box.lo[k] - o[k]) / d[k], b = (box.hi[k] - o[k]) / d[k];
      if (a > b) std::swap(a, b);
      t0 = std::max(t0, a); t1 = std::min(t1, b);
      if (t0 > t1) return false;
    }
  }
  return true;
}

bool BoxContains(const Seen &box, const ignition::math::Vector3d &p_cam)
{
  const ignition::math::Vector3d p = ToLocal(box, p_cam);
  for (int k = 0; k < 3; ++k)
    if (p[k] < box.lo[k] || p[k] > box.hi[k]) return false;
  return true;
}

// An object is hidden when fewer than min_visible of its sample points (centre and the corners pulled 20 % to the centre)
// can be seen from the camera without the segment crossing another object's box (a detector does not find an object that is
// mostly covered). A sample inside the other box (an object lying in
// an open crate) is not blocked by that box.
bool Hidden(const Seen &me, const std::vector<Seen> &all, double min_visible)
{
  const ignition::math::Vector3d c = (me.lo + me.hi) * 0.5;
  std::vector<ignition::math::Vector3d> samples{c};
  for (int i = 0; i < 8; ++i) {
    ignition::math::Vector3d corner((i & 1) ? me.hi.X() : me.lo.X(), (i & 2) ? me.hi.Y() : me.lo.Y(), (i & 4) ? me.hi.Z() : me.lo.Z());
    samples.push_back(c + (corner - c) * 0.8);
  }
  int visible = 0;
  for (const auto &local : samples) {
    const ignition::math::Vector3d s = me.pose.Rot().RotateVector(local) + me.pose.Pos();   // camera frame
    bool blocked = false;
    for (const auto &other : all) {
      if (other.index == me.index || !other.occluder || BoxContains(other, s)) continue;
      if (SegmentCrossesBox(s, other)) { blocked = true; break; }
    }
    if (!blocked) ++visible;
  }
  return static_cast<double>(visible) / static_cast<double>(samples.size()) < min_visible;
}

}  // namespace

void LogicalCameraPlugin::Load(sensors::SensorPtr _sensor, sdf::ElementPtr _sdf){
    // Get the parent sensor.
    this->parentSensor = std::dynamic_pointer_cast<sensors::LogicalCameraSensor>(_sensor);

    // Make sure the parent sensor is valid.
    if (!this->parentSensor){
        gzerr << "LogicalCameraPlugin requires a LogicalCameraSensor.\n";
        return;
    }

    // Connect to the sensor update event.
    this->updateConnection = this->parentSensor->ConnectUpdated(std::bind(&LogicalCameraPlugin::OnUpdate, this));
    // The logical camera sensor updates in the non-rendering sensor thread; the bounding boxes are computed from the
    // rendering scene, so that part runs after the prerender phase in the rendering thread.
    this->postRenderConnection = event::Events::ConnectPostRender(std::bind(&LogicalCameraPlugin::OnPostRender, this));

    // Make sure the parent sensor is active.
    this->parentSensor->SetActive(true);

    ROS_INFO("LogicalCameraPlugin correctly loaded!!!");
    ROS_INFO("_near:=%g",this->parentSensor->Near());
    ROS_INFO("_far:=%g",this->parentSensor->Far());
    ROS_INFO("_horizontalFOV:=%g",this->parentSensor->HorizontalFOV());
    ROS_INFO("_aspect_ratio:=%g",this->parentSensor->AspectRatio());

    if (!_sdf->HasElement("frameName"))
      this->frameID = "rgb_logical_frame";
    else
      this->frameID = _sdf->GetElement("frameName")->Get<std::string>();

    std::string camera_name;

    if (!_sdf->HasElement("cameraName"))
      camera_name = "eef_main_cam";
    else
      camera_name = _sdf->GetElement("cameraName")->Get<std::string>();

    std::string topic_name;

    if (!_sdf->HasElement("imageTopicName"))
      topic_name = "rgb/logical_image";
    else
      topic_name = _sdf->GetElement("imageTopicName")->Get<std::string>();

    this->cameraName = camera_name;
    nh = new ros::NodeHandle();

    image_pub = nh->advertise<object_pose_msgs::ObjectList>(camera_name + "/" + topic_name, 1, true);
}

void LogicalCameraPlugin::OnUpdate(){
    std::lock_guard<std::mutex> lock(this->imageMutex);
    this->latestImage = this->parentSensor->Image();
    this->newImage = true;
}

void LogicalCameraPlugin::OnPostRender(){

    msgs::LogicalCameraImage logical_image;
    {
      std::lock_guard<std::mutex> lock(this->imageMutex);
      if (!this->newImage)
        return;
      logical_image = this->latestImage;
      this->newImage = false;
    }

    object_pose_msgs::ObjectList msg;

    gazebo::rendering::ScenePtr scene = gazebo::rendering::get_scene();
    if (!scene || !scene->Initialized())
      return;

    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = this->frameID;

    int number_of_models = logical_image.model_size();

    // Occlusion (off by default; the parameter <camera>/occlusion switches it on at runtime): an object that
    // other reported objects cover (unless <camera>/occlusion_min_visible, default 0.3, of its sample points stay visible) is
    // not reported, as a real camera would not see it.
    bool occlusion = false;
    double min_visible = 0.3;   // fraction of an object's sample points that must be seen
    std::string ignore;   // comma separated name parts of models that never hide anything (tables, the room): from the parameter, none by default
    // parameters live next to the image topic (<camera>/occlusion ...), resolved in the node's namespace: one camera, one setting
    nh->getParamCached(this->cameraName + "/occlusion", occlusion);
    nh->getParamCached(this->cameraName + "/occlusion_min_visible", min_visible);
    nh->getParamCached(this->cameraName + "/occlusion_ignore", ignore);
    std::vector<Seen> seen;
    std::set<size_t> hidden;
    if (occlusion) {
      for (int i = 0; i < number_of_models; i++) {
        rendering::VisualPtr v = scene->GetVisual(logical_image.model(i).name());
        if (!v) continue;
        const auto &mp = logical_image.model(i).pose();
        const auto bb = v->BoundingBox();
        std::string nm = logical_image.model(i).name();
        bool occluder = true;
        std::stringstream parts(ignore);
        for (std::string part; std::getline(parts, part, ',');)
          if (!part.empty() && nm.find(part) != std::string::npos) occluder = false;
        seen.push_back({static_cast<size_t>(i),
                        ignition::math::Pose3d(mp.position().x(), mp.position().y(), mp.position().z(), mp.orientation().w(),
                                               mp.orientation().x(), mp.orientation().y(), mp.orientation().z()),
                        ignition::math::Vector3d(bb.Min().X(), bb.Min().Y(), bb.Min().Z()),
                        ignition::math::Vector3d(bb.Max().X(), bb.Max().Y(), bb.Max().Z()), occluder});
      }
      for (const auto &me : seen)
        if (me.occluder && Hidden(me, seen, min_visible)) hidden.insert(me.index);
      if (!hidden.empty())
        ROS_INFO_THROTTLE(5, "logical camera occlusion: %zu of %zu objects hidden", hidden.size(), seen.size());
    }

    for(int i=0; i < number_of_models; i++){
        if (hidden.count(static_cast<size_t>(i))) continue;

        object_pose_msgs::ObjectPose object_msg;

        rendering::VisualPtr visual = scene->GetVisual(logical_image.model(i).name());

        if (!visual)
          continue;

        std::cmatch m;

        // A scene copy for another robot prefixes its model names with "<robot>__" (e.g. mobipick2__klt_1):
        // the object is the same class and instance as in the original scene, so drop the prefix.
        std::string model_name = logical_image.model(i).name();
        const size_t copy_sep = model_name.rfind("__");
        if (copy_sep != std::string::npos)
          model_name = model_name.substr(copy_sep + 2);

        //Extract object class id and instance id, assumes class_id format (i.e. box_1)
        if(std::regex_search(model_name.c_str(), m, std::regex("(.+)_([0-9]+)")))
        {
          object_msg.class_id = m[1];
          object_msg.instance_id = std::stoi(m[2]);
        }else{
          continue;
        }

        auto bounding_box = visual->BoundingBox();

        object_msg.pose.position.x = logical_image.model(i).pose().position().x();
        object_msg.pose.position.y = logical_image.model(i).pose().position().y();
        object_msg.pose.position.z = logical_image.model(i).pose().position().z();

        object_msg.pose.orientation.x = logical_image.model(i).pose().orientation().x();
        object_msg.pose.orientation.y = logical_image.model(i).pose().orientation().y();
        object_msg.pose.orientation.z = logical_image.model(i).pose().orientation().z();
        object_msg.pose.orientation.w = logical_image.model(i).pose().orientation().w();

        object_msg.size.x = bounding_box.XLength();
        object_msg.size.y = bounding_box.YLength();
        object_msg.size.z = bounding_box.ZLength();

        object_msg.min.x = bounding_box.Min().X();
        object_msg.min.y = bounding_box.Min().Y();
        object_msg.min.z = bounding_box.Min().Z();

        object_msg.max.x = bounding_box.Max().X();
        object_msg.max.y = bounding_box.Max().Y();
        object_msg.max.z = bounding_box.Max().Z();

        msg.objects.push_back(object_msg);
    }

    this->image_pub.publish(msg);
}
