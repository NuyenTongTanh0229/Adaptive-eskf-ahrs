#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include "imu_reader.hpp"
#include "vqf.hpp"
extern "C" {
#include "fusion.h"
#include "options_file.h"
}
#undef N
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

using Clock=std::chrono::steady_clock;
using Vector=geometry_msgs::msg::Vector3Stamped;
constexpr double pi=3.14159265358979323846;
constexpr double gravity_si=9.81; // Same conversion as the dataset comparison.

class FusionCompare final:public rclcpp::Node {
public:
 FusionCompare():Node("inhouse_fusion_compare") {
  const auto port=declare_parameter<std::string>("port","/dev/ttyACM0");
  const auto baud=declare_parameter<int>("baudrate",460800);
  const auto config=declare_parameter<std::string>("config",ERF_DEFAULT_CONFIG);
  requested_rate_=declare_parameter<double>("sample_rate_hz",0.0);
  publish_rate_=declare_parameter<double>("publish_rate_hz",100.0);
  if(requested_rate_<0 || publish_rate_<=0) throw std::runtime_error("Invalid sample/publish rate");
  options_default(&options_);char error[256];
  if(options_load_file(config.c_str(),&options_,error,sizeof(error)))throw std::runtime_error(error);
  if(options_.frame!=FUSION_FRAME_ENU || options_.dof!=FUSION_DOF_9)throw std::runtime_error("Realtime comparison requires ENU/9D config");
  auto qos=rclcpp::SensorDataQoS();
  for(int i=0;i<3;++i) {
   const std::string name= i==0?"proposed":i==1?"vqf":"mcu";
   imu_[i]=create_publisher<sensor_msgs::msg::Imu>("/imu/"+name,qos);
   angles_[i]=create_publisher<Vector>("/imu/"+name+"/rpy_deg",qos);
  }
  raw_=create_publisher<sensor_msgs::msg::Imu>("/imu/data_raw",qos);
  mag_=create_publisher<sensor_msgs::msg::MagneticField>("/imu/mag",qos);
  bias_[0]=create_publisher<Vector>("/imu/proposed/bias_deg_s",qos);
  bias_[1]=create_publisher<Vector>("/imu/vqf/bias_deg_s",qos);
  stats_=create_publisher<Vector>("/imu/comparison/stream_stats",qos);
  state_[0]=create_publisher<Vector>("/imu/proposed/status",qos);
  state_[1]=create_publisher<Vector>("/imu/vqf/status",qos);
  difference_=create_publisher<std_msgs::msg::Float64>("/imu/comparison/angular_difference_deg",qos);
  reader_=std::make_unique<IMUReader>(port,baud);
  RCLCPP_INFO(get_logger(),"USB %s @ %ld; current Proposed config: %s",port.c_str(),static_cast<long>(baud),config.c_str());
  RCLCPP_WARN(get_logger(),"Legacy packet has no device time/sequence/mag freshness; estimate fixed accepted-stream dt; MCU firmware quaternion is separate, not ground truth.");
  thread_=std::thread([this]{try {run();} catch(const std::exception &e){RCLCPP_ERROR(get_logger(),"Stream stopped: %s",e.what());running_=false;rclcpp::shutdown();}});
 }
 ~FusionCompare(){running_=false;if(thread_.joinable())thread_.join();}
private:
 void vector(const rclcpp::Publisher<Vector>::SharedPtr &p,const rclcpp::Time &stamp,double x,double y,double z) {
  Vector m;m.header.stamp=stamp;m.header.frame_id="imu_link";m.vector.x=x;m.vector.y=y;m.vector.z=z;p->publish(m);
 }
 void quaternion(int index,const rclcpp::Time &stamp,const double q[4],const ImuData &d) {
  sensor_msgs::msg::Imu m;m.header.stamp=stamp;m.header.frame_id="imu_link";
  m.orientation.w=q[0];m.orientation.x=q[1];m.orientation.y=q[2];m.orientation.z=q[3];
  m.angular_velocity.x=d.gyro[0];m.angular_velocity.y=d.gyro[1];m.angular_velocity.z=d.gyro[2];
  m.linear_acceleration.x=d.accel[0]*gravity_si;m.linear_acceleration.y=d.accel[1]*gravity_si;m.linear_acceleration.z=d.accel[2]*gravity_si;
  imu_[index]->publish(m);
  const double norm=std::sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
  if(!(norm>0))return;
  const double w=q[0]/norm,x=q[1]/norm,y=q[2]/norm,z=q[3]/norm;
  vector(angles_[index],stamp,180/pi*std::atan2(2*(w*x+y*z),1-2*(x*x+y*y)),
         180/pi*std::asin(std::clamp(2*(w*y-z*x),-1.,1.)),
         180/pi*std::atan2(2*(w*z+x*y),1-2*(y*y+z*z)));
 }
 void run() {
  std::vector<ImuData> startup;
  auto start=Clock::now(),last_change=start;std::vector<double> mag_intervals;
  std::array<float,3> previous{};bool have_previous=false;
  while(running_&&rclcpp::ok()&&std::chrono::duration<double>(Clock::now()-start).count()<3.0) {
   auto frames=reader_->readFrames();auto now=Clock::now();
   for(const auto &d:frames) {
    startup.push_back(d);
    if(!have_previous||d.mag!=previous) {
     const double elapsed=std::chrono::duration<double>(now-last_change).count();
     if(have_previous&&elapsed>.02&&elapsed<1.)mag_intervals.push_back(elapsed);
     last_change=now;previous=d.mag;have_previous=true;
    }
   }
   std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
  const auto elapsed=std::chrono::duration<double>(Clock::now()-start).count();
  if(startup.size()<100)throw std::runtime_error("Insufficient valid52byte packets in3seconds");
  const double measured=startup.size()/elapsed;
  rate_=requested_rate_>0?requested_rate_:measured;
  if(rate_<10||rate_>4000)throw std::runtime_error("Invalid accepted-stream rate");
  dt_=1/rate_;mag_dt_=.1;
  if(!mag_intervals.empty()){std::sort(mag_intervals.begin(),mag_intervals.end());mag_dt_=mag_intervals[mag_intervals.size()/2];}
  vqf_=std::make_unique<VQF>(dt_,dt_,mag_dt_);
  if(fusion_context_init(&context_,&options_))throw std::runtime_error("Proposed init failed");
  RCLCPP_INFO(get_logger(),"Both filters: accepted rate %.3fHz, dt %.6fs, mag period %.4fs; publishing %.1fHz. Keep still for bias initialization.",rate_,dt_,mag_dt_,publish_rate_);
  have_mag_=false;
  for(const auto &d:startup)process(d,false);
  auto last_rx=Clock::now(),window=last_rx;size_t count=0,mag_changes=0;
  while(running_&&rclcpp::ok()) {
   auto frames=reader_->readFrames();auto now=Clock::now();
   if(!frames.empty()) {
    const double gap=std::chrono::duration<double>(now-last_rx).count();
    if(gap>1.0){fusion_context_reset(&context_);vqf_=std::make_unique<VQF>(dt_,dt_,mag_dt_);have_mag_=false;RCLCPP_WARN(get_logger(),"USB gap %.2fs: reset both estimators",gap);}
    last_rx=now;
   }
   for(const auto &d:frames){++count;if(!have_mag_||d.mag!=previous_mag_)++mag_changes;process(d,true);}
   const double interval=std::chrono::duration<double>(now-window).count();
   if(interval>=5.) {
    const double observed=count/interval;
    vector(stats_,this->now(),observed,mag_changes/interval,rate_);
    RCLCPP_INFO(get_logger(),"RX %.1fHz, mag changes %.1fHz, fixed model rate %.1fHz; samples %zu",observed,mag_changes/interval,rate_,samples_);
    if(std::abs(observed-rate_)>.1*rate_)RCLCPP_WARN(get_logger(),"Stream rate differs >10%%; restart comparison after transport stabilizes");
    count=mag_changes=0;window=now;
   }
   std::this_thread::sleep_for(std::chrono::microseconds(500));
  }
 }
 void process(const ImuData &d,bool publish) {
  fusion_sample_t sample{};sample.dt_s=dt_;
  sample.mag_fresh=!have_mag_||d.mag!=previous_mag_;
  double gyro[3],acc[3],mag[3];
  for(int j=0;j<3;++j){sample.accel_g[j]=d.accel[j];sample.gyro_rad_s[j]=d.gyro[j];sample.mag_body[j]=d.mag[j];gyro[j]=d.gyro[j];acc[j]=d.accel[j]*gravity_si;mag[j]=d.mag[j];}
  fusion_result_t result{};
  if(!fusion_process(&context_,&sample,&result))throw std::runtime_error("Proposed rejected live sample");
  vqf_->updateGyr(gyro);vqf_->updateAcc(acc);if(sample.mag_fresh)vqf_->updateMag(mag);
  previous_mag_=d.mag;have_mag_=true;++samples_;
  const auto clock_now=Clock::now();
  if(!publish||std::chrono::duration<double>(clock_now-last_publish_).count()<1/publish_rate_)return;
  last_publish_=clock_now;auto stamp=this->now();
  double proposed[4],vq[4],vb[3];
  for(int j=0;j<4;++j)proposed[j]=result.quaternion[j];
  vqf_->getQuat9D(vq);vqf_->getBiasEstimate(vb);
  quaternion(0,stamp,proposed,d);quaternion(1,stamp,vq,d);quaternion(2,stamp,d.quaternion.data(),d);
  sensor_msgs::msg::Imu raw;raw.header.stamp=stamp;raw.header.frame_id="imu_link";raw.orientation.w=1;raw.orientation_covariance[0]=-1;
  raw.angular_velocity.x=gyro[0];raw.angular_velocity.y=gyro[1];raw.angular_velocity.z=gyro[2];
  raw.linear_acceleration.x=acc[0];raw.linear_acceleration.y=acc[1];raw.linear_acceleration.z=acc[2];raw_->publish(raw);
  sensor_msgs::msg::MagneticField field;field.header=raw.header;
  field.magnetic_field.x=mag[0]*1.5e-7;field.magnetic_field.y=mag[1]*1.5e-7;field.magnetic_field.z=mag[2]*1.5e-7;mag_->publish(field);
  vector(bias_[0],stamp,result.gyro_bias[0]*180/pi,result.gyro_bias[1]*180/pi,result.gyro_bias[2]*180/pi);
  vector(bias_[1],stamp,vb[0]*180/pi,vb[1]*180/pi,vb[2]*180/pi);
  vector(state_[0],stamp,result.rest_detected,result.heading_used,result.gyro_bias_initialized);
  vector(state_[1],stamp,vqf_->getRestDetected(),vqf_->getMagDistDetected(),sample.mag_fresh);
  double dot=0,n1=0,n2=0;for(int j=0;j<4;++j){dot+=proposed[j]*vq[j];n1+=proposed[j]*proposed[j];n2+=vq[j]*vq[j];}
  std_msgs::msg::Float64 difference;difference.data=2*180/pi*std::acos(std::clamp(std::abs(dot)/std::sqrt(n1*n2),0.,1.));difference_->publish(difference);
 }
 std::atomic<bool> running_{true};std::thread thread_;
 std::unique_ptr<IMUReader> reader_;fusion_options_t options_{};fusion_context_t context_{};std::unique_ptr<VQF> vqf_;
 double requested_rate_=0,publish_rate_=100,rate_=500,dt_=.002,mag_dt_=.1;
 size_t samples_=0;bool have_mag_=false;std::array<float,3> previous_mag_{};Clock::time_point last_publish_{};
 rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_[3],raw_;
 rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_;
 rclcpp::Publisher<Vector>::SharedPtr angles_[3],bias_[2],state_[2],stats_;
 rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr difference_;
};
int main(int argc,char **argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<FusionCompare>());}catch(const std::exception &e){std::cerr<<e.what()<<std::endl;rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
