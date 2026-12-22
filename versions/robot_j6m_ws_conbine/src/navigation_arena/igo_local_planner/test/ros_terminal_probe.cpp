// Reproduce a cached ordinary Hybrid path with the real ROS local planner.
// Run only with the loopback-isolated Python fixture runner.
#include <igo_local_planner/ros_planner.h>
#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <XmlRpcValue.h>
#include <cmath>
#include <cstdlib>
int main(int argc,char** argv) {
  if(!std::getenv("IGO_TERMINAL_ISOLATED")) return 2;
  ros::init(argc,argv,"terminal_probe");ros::NodeHandle nh,p("~");
  ros::AsyncSpinner spinner(3);spinner.start();
  tf2_ros::Buffer tf;tf2_ros::TransformListener listener(tf);
  costmap_2d::Costmap2DROS map("local_costmap",tf);
  igo_local_planner::IGOLocalPlannerROS planner;planner.initialize("IGOLocalPlannerROS",&tf,&map);
  XmlRpc::XmlRpcValue values;p.getParam("reference",values);
  std::vector<geometry_msgs::PoseStamped> reference;
  for(int i=0;i<values.size();++i) {
    geometry_msgs::PoseStamped q;q.header.frame_id="camera_init";q.header.seq=0x40000001u;
    q.pose.position.x=double(values[i][0]);q.pose.position.y=double(values[i][1]);
    const double yaw=double(values[i][2]);q.pose.orientation.z=std::sin(yaw/2);q.pose.orientation.w=std::cos(yaw/2);
    reference.push_back(q);
  }
  auto pub=nh.advertise<geometry_msgs::Twist>("/test_cmd_vel",1);
  auto done=nh.advertise<std_msgs::Bool>("/test_done",1,true);
  ros::Duration(.5).sleep();if(!planner.setPlan(reference)) return 3;
  ros::Rate rate(20);unsigned cycle=0;
  while(ros::ok()) {
    if(cycle++%5==0) planner.setPlan(reference);
    geometry_msgs::Twist command;planner.computeVelocityCommands(command);pub.publish(command);
    std_msgs::Bool result;result.data=planner.isGoalReached();done.publish(result);
    rate.sleep();
  }
  return 0;
}
