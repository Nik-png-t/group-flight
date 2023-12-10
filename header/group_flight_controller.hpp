#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <iostream>
#include <fstream>

using namespace std;

// this class controll one iris from group
class Controller{
        ros::Subscriber                                 positionSub;
        ros::Publisher                                  positionPub;
        ros::NodeHandle                                 n;
        string                                          name;
    public:
        geometry_msgs::Point                            position;
        Controller(ros::NodeHandle node, const string &name_);
        void rosNodeInit();
        void positionCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);
        void position_publish(const geometry_msgs::PoseStamped::ConstPtr& msg);

};

// this class controll and mapping out for group iris
class GroupFlight{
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
        bool update();
        bool check_change_position();
        void open_data(string name);
};