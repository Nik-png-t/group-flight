#include 	<ros/ros.h>
#include 	<geometry_msgs/PoseStamped.h>
#include	<group_flight_controller.hpp>

int main(int argc, char **argv){
    ros::init(argc, argv, "group_flight_controller_node");
	ros::NodeHandle          n;
	ros::Rate 				 rate(30);
	const std::string        b = "";
    int                      status = 1;
	// Тут нужно создать экземпляр класса системы управления БЛА
	GroupFlight group_flight(n, b);
    // цикл управления аппаратами
	while(ros::ok() && status)
	{
        status = group_flight.update();
		ros::spinOnce();
        rate.sleep();
	}
}