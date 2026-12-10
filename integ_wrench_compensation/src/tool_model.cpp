#include "integ_wrench_compensation/tool_dynamics.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <tinyxml2.h>

namespace integ_wrench_compensation
{
namespace
{
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Transform = Eigen::Isometry3d;
using Json = detail::Json;
Vec vec(const detail::Vector3 & x) {return {x[0], x[1], x[2]};}
Mat rotation(const Vec & v)
{
  return (Eigen::AngleAxisd(v.z(), Vec::UnitZ()) * Eigen::AngleAxisd(v.y(), Vec::UnitY()) *
         Eigen::AngleAxisd(v.x(), Vec::UnitX())).toRotationMatrix();
}
Vec xml_vector(const char * text)
{
  if (!text) {return Vec::Zero();}
  std::istringstream in(text);
  Vec v; std::string extra;
  if (!(in >> v.x() >> v.y() >> v.z()) || in >> extra || !v.allFinite()) {
    throw std::runtime_error("INVALID_URDF_VECTOR");
  }
  return v;
}
double scalar(const tinyxml2::XMLElement * e, const char * key)
{
  double x{};
  if (!e || e->QueryDoubleAttribute(key, &x) != tinyxml2::XML_SUCCESS || !std::isfinite(x)) {
    throw std::runtime_error(std::string("MISSING_OR_INVALID_INERTIAL:") + key);
  }
  return x;
}
double positive(const Json & cfg, const char * key)
{
  const double x = cfg.at(key).as_number(key);
  if (!(x > 0)) {throw std::runtime_error(std::string("POSITIVE_PARAMETER_REQUIRED:") + key);}
  return x;
}
std::vector<std::string> strings(const Json & j)
{
  if (j.type != Json::Type::Array || j.array.empty() || j.array.size() > 64) {
    throw std::runtime_error("EXPECTED_1_TO_64_NAMES");
  }
  std::vector<std::string> out;
  std::set<std::string> unique;
  for (const auto & value : j.array) {
    const auto name = value.as_string("name");
    if (name.empty() || !unique.insert(name).second) {throw std::runtime_error("BAD_OR_DUPLICATE_NAME");}
    out.push_back(name);
  }
  return out;
}
Transform fixed(const detail::UrdfJoint & j)
{
  Transform t = Transform::Identity();
  t.linear() = rotation(vec(j.rpy)); t.translation() = vec(j.xyz); return t;
}
RigidTool aggregate(const std::string & xml, const std::vector<detail::UrdfJoint> & joints,
  const std::string & sensor, const std::vector<std::string> & selected)
{
  // Walk only the rigid component of the sensor, in both directions. This
  // handles inertial lumping on an ancestor link without crossing a joint.
  std::map<std::string, Transform> transforms{{sensor, Transform::Identity()}};
  for (std::size_t pass = 0; pass < joints.size(); ++pass) {
    bool changed = false;
    for (const auto & j : joints) {
      if (j.type != "fixed") {continue;}
      const auto p = transforms.find(j.parent), c = transforms.find(j.child);
      if (p != transforms.end() && c == transforms.end()) {
        transforms.emplace(j.child, p->second * fixed(j)); changed = true;
      } else if (c != transforms.end() && p == transforms.end()) {
        transforms.emplace(j.parent, c->second * fixed(j).inverse()); changed = true;
      }
    }
    if (!changed) {break;}
  }
  tinyxml2::XMLDocument document;
  if (document.Parse(xml.c_str()) != tinyxml2::XML_SUCCESS || !document.FirstChildElement("robot")) {
    throw std::runtime_error("INVALID_URDF_XML");
  }
  std::map<std::string, const tinyxml2::XMLElement *> links;
  for (auto l = document.FirstChildElement("robot")->FirstChildElement("link"); l; l = l->NextSiblingElement("link")) {
    if (!l->Attribute("name") || !links.emplace(l->Attribute("name"), l).second) {
      throw std::runtime_error("BAD_OR_DUPLICATE_URDF_LINK");
    }
  }
  RigidTool total;
  Mat about_sensor = Mat::Zero();
  for (const auto & name : selected) {
    if (!links.count(name) || !transforms.count(name)) {throw std::runtime_error("LOAD_NOT_FIXED_TO_SENSOR:" + name);}
    const auto inertial = links.at(name)->FirstChildElement("inertial");
    if (!inertial) {throw std::runtime_error("LOAD_INERTIAL_MISSING:" + name);}
    const double m = scalar(inertial->FirstChildElement("mass"), "value");
    if (!(m > 0)) {throw std::runtime_error("LOAD_MASS_NOT_POSITIVE");}
    const auto origin = inertial->FirstChildElement("origin");
    const Vec c = transforms.at(name) * xml_vector(origin ? origin->Attribute("xyz") : nullptr);
    const Mat r = transforms.at(name).linear() * rotation(xml_vector(origin ? origin->Attribute("rpy") : nullptr));
    const auto i = inertial->FirstChildElement("inertia");
    const double xx=scalar(i,"ixx"), yy=scalar(i,"iyy"), zz=scalar(i,"izz");
    const double xy=scalar(i,"ixy"), xz=scalar(i,"ixz"), yz=scalar(i,"iyz");
    Mat tensor; tensor << xx,xy,xz,xy,yy,yz,xz,yz,zz;
    const Eigen::SelfAdjointEigenSolver<Mat> eigen(tensor);
    const auto d = eigen.eigenvalues();
    if (eigen.info()!=Eigen::Success || !(d[0]>0) || d[2] > d[0]+d[1]+1e-12*d[2]) {
      throw std::runtime_error("NONPHYSICAL_INERTIA:" + name);
    }
    total.mass += m; total.com += m*c;
    about_sensor += r*tensor*r.transpose() + m*(c.squaredNorm()*Mat::Identity()-c*c.transpose());
  }
  total.com /= total.mass;
  total.inertia = about_sensor-total.mass*(total.com.squaredNorm()*Mat::Identity()-total.com*total.com.transpose());
  if (!total.com.allFinite() || !total.inertia.allFinite()) {throw std::runtime_error("LOAD_AGGREGATION_NONFINITE");}
  return total;
}
}  // namespace

ToolDynamics::ToolDynamics(const std::string & urdf, const std::string & bytes,
  const std::string & sensor, double mass, const detail::Vector3 & com)
{
  const auto cfg = detail::parse_json(bytes);
  if (cfg.at("schema_version").as_number("schema_version") != 1 ||
    !cfg.at("preview_only").as_bool("preview_only")) {throw std::runtime_error("DYNAMICS_PREVIEW_ONLY");}
  if (!cfg.at("load_scope_confirmed").as_bool("load_scope_confirmed")) {
    throw std::runtime_error("LOAD_SCOPE_UNCONFIRMED");
  }
  if (cfg.at("model_sha256").as_string("model_sha256") != detail::model_digest(urdf) ||
    cfg.at("sensor_frame").as_string("sensor_frame") != sensor) {throw std::runtime_error("DYNAMICS_MODEL_OR_SENSOR_MISMATCH");}
  if (cfg.at("root_motion").as_string("root_motion") != "stationary") {
    throw std::runtime_error("MOVING_ROOT_REQUIRES_EXTERNAL_SPATIAL_STATE");
  }
  const auto joints = detail::parse_urdf_joints(urdf);
  tool_ = aggregate(urdf, joints, sensor, strings(cfg.at("load_links")));
  if (std::abs(tool_.mass-mass) > positive(cfg,"mass_tolerance_kg") ||
    (tool_.com-vec(com)).norm() > positive(cfg,"com_tolerance_m")) {
    throw std::runtime_error("URDF_LOAD_CALIBRATION_MISMATCH");
  }
  names_ = strings(cfg.at("joint_names"));
  std::map<std::string, const detail::UrdfJoint *> parents;
  for (const auto & j : joints) {
    if (!parents.emplace(j.child,&j).second) {throw std::runtime_error("URDF_MULTIPLE_PARENTS");}
  }
  std::set<std::string> visited, used;
  std::string link = sensor;
  while (parents.count(link)) {
    if (!visited.insert(link).second) {throw std::runtime_error("URDF_CYCLE");}
    const auto & j = *parents.at(link);
    Step step; step.rotation=rotation(vec(j.rpy)); step.translation=vec(j.xyz); step.axis=vec(j.axis);
    if (j.type != "fixed") {
      const auto index=std::find(names_.begin(),names_.end(),j.name);
      if (index==names_.end() || !used.insert(j.name).second) {throw std::runtime_error("MOTION_JOINT_MISSING:"+j.name);}
      if (j.type!="revolute" && j.type!="continuous" && j.type!="prismatic") {
        throw std::runtime_error("UNSUPPORTED_MOTION_JOINT");
      }
      if (!(step.axis.norm()>0) || !step.axis.allFinite()) {throw std::runtime_error("BAD_JOINT_AXIS");}
      step.axis.normalize(); step.index=static_cast<int>(index-names_.begin()); step.prismatic=j.type=="prismatic";
    }
    if (steps_.size()>=256) {throw std::runtime_error("MOTION_CHAIN_TOO_LARGE");}
    steps_.push_back(step); link=j.parent;
  }
  if (link!=cfg.at("root_frame").as_string("root_frame") || used.size()!=names_.size()) {
    throw std::runtime_error("ROOT_OR_MOTION_JOINT_SET_MISMATCH");
  }
  std::reverse(steps_.begin(),steps_.end());
  gravity_=vec(cfg.at("gravity_root_m_s2").as_vector3("gravity_root_m_s2"));
  // The retained bias backend uses root -Z gravity. Other gravity vectors need
  // a matching static backend contract, not a silent mixed-frame correction.
  if ((gravity_-Vec(0,0,-9.80665)).norm()>1e-10) {throw std::runtime_error("STATIC_GRAVITY_CONVENTION_MISMATCH");}
  const auto source=cfg.at("acceleration_source").as_string("acceleration_source");
  if (source!="feedback" && source!="velocity_backward_3point") {throw std::runtime_error("BAD_ACCELERATION_SOURCE");}
  feedback_acceleration_=source=="feedback";
  min_dt_=positive(cfg,"min_sample_dt_s"); max_dt_=positive(cfg,"max_sample_dt_s");
  if (min_dt_>max_dt_) {throw std::runtime_error("BAD_SAMPLE_INTERVAL");}
  max_com_acceleration_=positive(cfg,"max_com_acceleration_m_s2");
  max_omega_=positive(cfg,"max_angular_speed_rad_s"); max_alpha_=positive(cfg,"max_angular_acceleration_rad_s2");
  const auto limits=[&](const char * key, State & out) {
      const auto & a=cfg.at(key);
      if (a.type!=Json::Type::Array || a.array.size()!=names_.size()) {throw std::runtime_error(std::string("BAD_LIMIT_SIZE:")+key);}
      for (std::size_t i=0;i<names_.size();++i) {
        out[i]=a.array[i].as_number(key);
        if (!(out[i]>0)) {throw std::runtime_error(std::string("BAD_LIMIT:")+key);}
      }
    };
  limits("max_joint_speed",speed_limit_); limits("max_joint_acceleration",acceleration_limit_);
  limits("preparation_max_joint_speed",stationary_speed_);
  limits("preparation_max_joint_acceleration",stationary_acceleration_);
  id_="sha256:"+detail::sha256_hex(bytes);
}
}  // namespace integ_wrench_compensation
