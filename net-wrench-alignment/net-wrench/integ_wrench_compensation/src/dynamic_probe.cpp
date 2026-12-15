// Offline numeric probe only: stdin/stdout, no rclcpp init or ROS publication.
#include <iostream>
#include <iomanip>
#include <stdexcept>
#include <ctime>
#include <chrono>
#include "integ_wrench_compensation/tool_dynamics.hpp"
namespace iw=integ_wrench_compensation;
int main(int argc,char ** argv)
{
  try {
    if (argc!=4 && !(argc==5 && std::string(argv[4])=="--benchmark")) {throw std::runtime_error("usage: wrench_dynamic_probe model.urdf calibration.json dynamic.json");}
    const auto cal_bytes=iw::detail::read_file(argv[2]);
    const auto cal=iw::detail::parse_json(cal_bytes);
    const auto bytes=iw::detail::read_file(argv[3]);
    const auto cfg=iw::detail::parse_json(bytes);
    const auto xml=iw::detail::read_file(argv[1]);
    if (cfg.at("calibration_sha256").as_string("calibration_sha256")!=iw::detail::sha256_hex(cal_bytes) ||
      cal.at("runtime_urdf_sha256").as_string("runtime_urdf_sha256")!=iw::detail::model_digest(xml)) {
      throw std::runtime_error("MODEL_OR_CALIBRATION_ID_MISMATCH");
    }
    iw::ToolDynamics model(xml,bytes,cal.at("sensor_frame").as_string("sensor_frame"),
      cal.at("mass_kg").as_number("mass_kg"),cal.at("center_of_mass_sensor_m").as_vector3("center_of_mass_sensor_m"));
    std::cout<<std::setprecision(17);
    const auto & tool=model.tool();
    std::cout<<"{\"mass\":"<<tool.mass<<",\"com\":["<<tool.com.x()<<','<<tool.com.y()<<','<<tool.com.z()<<"],\"inertia\":[";
    for (int i=0;i<9;++i) {if (i) {std::cout<<',';} std::cout<<tool.inertia(i/3,i%3);}
    std::cout<<"]}\n";
    if (argc==5) {
      iw::ToolMotionSample s;
      const auto n=model.joint_names().size();
      s.position.assign(n,0.0); s.velocity.assign(n,0.0); s.acceleration.assign(n,0.0);
      s.generation=1; s.stamp_ns=1000000000;
      const auto dt=static_cast<std::int64_t>(0.5e9*(cfg.at("min_sample_dt_s").as_number("dt")+
        cfg.at("max_sample_dt_s").as_number("dt")));
      constexpr int iterations=200000;
      int accepted=0; double checksum=0; std::string why;
      iw::ToolMotionResult result;
      const auto cpu=std::clock(); const auto wall=std::chrono::steady_clock::now();
      for (int i=0;i<iterations;++i) {
        s.counter=static_cast<std::uint64_t>(i+1); s.stamp_ns+=dt;
        if (model.update(s,result,why)) {++accepted; checksum+=result.gravity[2];}
        else if (why!="DYNAMIC_PRIMING") {throw std::runtime_error(why);}
      }
      const double cpu_s=static_cast<double>(std::clock()-cpu)/CLOCKS_PER_SEC;
      const double wall_s=std::chrono::duration<double>(std::chrono::steady_clock::now()-wall).count();
      std::cout<<"{\"iterations\":"<<iterations<<",\"accepted\":"<<accepted
        <<",\"cpu_us_per_update\":"<<cpu_s*1e6/iterations<<",\"wall_s\":"<<wall_s
        <<",\"checksum\":"<<checksum<<"}\n";
      return 0;
    }
    std::string line;
    while (std::getline(std::cin,line)) {
      const auto j=iw::detail::parse_json(line);
      iw::ToolMotionSample s;
      s.stamp_ns=static_cast<std::int64_t>(j.at("stamp_ns").as_number("stamp_ns"));
      s.counter=static_cast<std::uint64_t>(j.at("counter").as_number("counter"));
      s.generation=static_cast<std::uint64_t>(j.at("generation").as_number("generation"));
      const auto read=[&](const char * key,std::vector<double> & out) {
          const auto & a=j.at(key);
          if (a.type!=iw::detail::Json::Type::Array) {throw std::runtime_error("EXPECTED_ARRAY");}
          for (const auto & x:a.array) {out.push_back(x.as_number(key));}
        };
      read("q",s.position); read("qd",s.velocity);
      if (j.find("qdd")) {read("qdd",s.acceleration);}
      iw::ToolMotionResult r; std::string why;
      const bool valid=model.update(s,r,why);
      std::cout<<"{\"valid\":"<<(valid ? "true":"false")<<",\"reason\":\""<<why<<"\",\"stationary\":"
        <<(r.stationary ? "true":"false")<<",\"inertial\":[";
      for (int i=0;i<6;++i) {if (i) {std::cout<<',';} std::cout<<r.inertia[static_cast<std::size_t>(i)];}
      std::cout<<"],\"gravity\":[";
      for (int i=0;i<6;++i) {if (i) {std::cout<<',';} std::cout<<r.gravity[static_cast<std::size_t>(i)];}
      std::cout<<"]}\n";
    }
    return 0;
  } catch (const std::exception & e) {std::cerr<<e.what()<<'\n'; return 1;}
}
