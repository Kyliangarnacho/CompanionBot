#include "companionbot_perception/person_geometry.hpp"
#include <image_geometry/pinhole_camera_model.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace companionbot::perception {
namespace {
double median(std::vector<double> v) {
  const auto n = v.size()/2;
  std::nth_element(v.begin(), v.begin()+n, v.end());
  return v[n];
}
bool finite_box(const companionbot_interfaces::msg::PersonDetection& d) {
  return std::isfinite(d.x_min) && std::isfinite(d.x_max) &&
    std::isfinite(d.y_min) && std::isfinite(d.y_max) &&
    d.x_max > d.x_min && d.y_max > d.y_min;
}
}

bool ambiguous_overlap(const companionbot_interfaces::msg::PersonDetection& a,
                       const companionbot_interfaces::msg::PersonDetection& b) {
  if (!finite_box(a) || !finite_box(b)) return true;
  const double area = std::max(0.0, std::min(a.x_max,b.x_max)-std::max(a.x_min,b.x_min))*
    std::max(0.0, std::min(a.y_max,b.y_max)-std::max(a.y_min,b.y_min));
  return area > 0.20*std::min((a.x_max-a.x_min)*(a.y_max-a.y_min),
                            (b.x_max-b.x_min)*(b.y_max-b.y_min));
}

companionbot_interfaces::msg::PersonObservation associate_depth(
    const companionbot_interfaces::msg::PersonDetection& d,
    const sensor_msgs::msg::Image& depth, const sensor_msgs::msg::CameraInfo& camera) {
  companionbot_interfaces::msg::PersonObservation out;
  out.track_id=d.track_id; out.confidence=d.confidence;
  out.anchor="visible_torso_surface";
  out.position.x=out.position.y=out.position.z=std::numeric_limits<double>::quiet_NaN();
  out.velocity_odom.x=out.velocity_odom.y=out.velocity_odom.z=std::numeric_limits<double>::quiet_NaN();
  out.position_covariance.fill(std::numeric_limits<double>::quiet_NaN());
  out.velocity_covariance_xy.fill(std::numeric_limits<double>::quiet_NaN());
  const auto fail=[&out](const char* why) {out.reason=why; return out;};
  if (d.track_id<0 || !finite_box(d) || !std::isfinite(d.confidence) ||
      d.confidence<0.25 || d.confidence>1.0 || d.x_min<0 || d.y_min<0 ||
      d.x_max>depth.width || d.y_max>depth.height ||
      d.x_max-d.x_min<8 || d.y_max-d.y_min<16) return fail("invalid_detection");
  const bool u16=depth.encoding=="16UC1", f32=depth.encoding=="32FC1";
  const unsigned bytes=u16?2:4;
  if ((!u16&&!f32) || depth.is_bigendian || !depth.width || !depth.height ||
      depth.width>1920 || depth.height>1080 ||
      depth.step<depth.width*bytes || depth.data.size()<static_cast<size_t>(depth.step)*depth.height)
    return fail("invalid_depth_layout");
  if (camera.width!=depth.width || camera.height!=depth.height ||
      camera.header.frame_id!=depth.header.frame_id ||
      (camera.distortion_model!="plumb_bob" && camera.distortion_model!="rational_polynomial") ||
      !std::all_of(camera.k.begin(),camera.k.end(),[](double x){return std::isfinite(x);}) ||
      !std::all_of(camera.p.begin(),camera.p.end(),[](double x){return std::isfinite(x);}) ||
      !std::all_of(camera.d.begin(),camera.d.end(),[](double x){return std::isfinite(x);}) ||
      camera.k[0]<=0 || camera.k[4]<=0 || camera.p[0]<=0 || camera.p[5]<=0 ||
      camera.binning_x>1 || camera.binning_y>1 || camera.roi.width || camera.roi.height ||
      camera.p[3]!=0 || camera.p[7]!=0 || camera.p[8]!=0 || camera.p[9]!=0 || camera.p[10]!=1 || camera.p[11]!=0 ||
      camera.k[6]!=0 || camera.k[7]!=0 || camera.k[8]!=1 ||
      !(camera.d.empty() || camera.d.size()==4 || camera.d.size()==5 || camera.d.size()==8 ||
        camera.d.size()==12 || camera.d.size()==14)) return fail("invalid_camera_info");
  // Depth is axial Z in this optical frame. A non-identity rectification R
  // requires an explicitly different depth geometry contract, never a silent
  // application of rotated rays with the original axial depths.
  for(size_t i=0;i<9;++i) if(!std::isfinite(camera.r[i]) ||
      std::abs(camera.r[i]-(i%4==0?1.0:0.0))>1e-9) return fail("unsupported_rectification");
  // Inner torso avoids box edges. Reject multimodal depth rather than selecting
  // the nearest obstacle or silently assigning the background to a person.
  const double w=d.x_max-d.x_min, h=d.y_max-d.y_min;
  const int x0=static_cast<int>(std::ceil(d.x_min+0.30*w));
  const int x1=static_cast<int>(std::floor(d.x_min+0.70*w));
  const int y0=static_cast<int>(std::ceil(d.y_min+0.20*h));
  const int y1=static_cast<int>(std::floor(d.y_min+0.65*h));
  std::vector<double> values;
  unsigned total=0;
  for(int y=y0;y<=y1;y+=2) for(int x=x0;x<=x1;x+=2) {
    ++total; double z;
    const auto* p=depth.data.data()+static_cast<size_t>(y)*depth.step+x*bytes;
    if(u16){uint16_t mm;std::memcpy(&mm,p,2);z=mm*0.001;}
    else {float m;std::memcpy(&m,p,4);z=m;}
    if(std::isfinite(z) && z>=0.20 && z<=8.0) values.push_back(z);
  }
  out.valid_depth_fraction=total?static_cast<double>(values.size())/total:0.0;
  if(values.size()<12 || out.valid_depth_fraction<0.65) return fail("insufficient_valid_depth");
  const double z=median(values);
  std::vector<double> residuals; residuals.reserve(values.size());
  for(double v:values) residuals.push_back(std::abs(v-z));
  out.depth_m=z; out.depth_mad_m=median(residuals);
  const double gate=std::max(0.08,0.03*z);
  out.foreground_fraction=static_cast<double>(std::count_if(residuals.begin(),residuals.end(),
    [gate](double r){return r<=gate;}))/values.size();
  if(out.foreground_fraction<0.80 || out.depth_mad_m>0.10) return fail("ambiguous_depth_boundary");
  image_geometry::PinholeCameraModel model; model.fromCameraInfo(camera);
  const cv::Point2d pixel((d.x_min+d.x_max)*0.5,d.y_min+0.425*h);
  const auto ray=model.projectPixelTo3dRay(model.rectifyPoint(pixel));
  if(!std::isfinite(ray.x)||!std::isfinite(ray.y)||!std::isfinite(ray.z)||ray.z<=0)
    return fail("invalid_projection");
  out.position.x=z*ray.x/ray.z;out.position.y=z*ray.y/ray.z;out.position.z=z;
  // Engineering uncertainty floors include box/surface support ambiguity;
  // these are deliberately not a calibrated D435 noise model.
  const double sz=std::max(0.025,1.4826*out.depth_mad_m);
  const double su=std::max(2.0,0.08*w), sv=std::max(2.0,0.08*h);
  const double rx=ray.x/ray.z, ry=ray.y/ray.z, vz=sz*sz;
  out.position_covariance={std::pow(z*su/model.fx(),2)+rx*rx*vz,rx*ry*vz,rx*vz,
    rx*ry*vz,std::pow(z*sv/model.fy(),2)+ry*ry*vz,ry*vz,rx*vz,ry*vz,vz};
  out.position_valid=true;out.reason="ok";return out;
}
}  // namespace companionbot::perception
