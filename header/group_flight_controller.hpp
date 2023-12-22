#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <fstream>
#include <cmath>

using namespace std;

// this class controll one iris from group
class Controller{
        ros::Subscriber                                 positionSub;
        ros::Publisher                                  positionPub;
        ros::NodeHandle                                 n;
        string                                          name;
        geometry_msgs::Point                            start_position;
    public:
        geometry_msgs::Point                            position;
        Controller(ros::NodeHandle node, const string &name_, double x_start=0, double y_start=0, double z_start=0);
        void rosNodeInit();
        void positionCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);
        void position_publish(geometry_msgs::PoseStamped msg);

};

// this class controll and mapping out for group iris
class GroupFlight{
        double                                          max_distance_between_iris;
        string                                          name;
        int                                             number_of_iris, number_of_position, 
                                                        position_number;
        ros::NodeHandle                                 n;
        vector<geometry_msgs::Point>                    points;
        vector<geometry_msgs::Point>                    iris_nearby_list;
        vector<Controller*>                             uav_controllers;
        void                                            which_iris_is_nearby();
    public:
        ~GroupFlight();
        GroupFlight(ros::NodeHandle n, const string &name);
        void creation_of_control_action(int name);
        void creation_of_control_action_test(int name);
        bool update();
        bool check_change_position();
        void open_data(string name);
};