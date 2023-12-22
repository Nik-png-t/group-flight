#include <header/group_flight_controller.hpp>


bool is_nearby(geometry_msgs::Point point, geometry_msgs::Point point2, double distance=0.5){
    if (point.x + distance> point2.x and point.x-distance < point2.x and\
        point.y + distance> point2.y and point.y-distance < point2.y and\
        point.z + distance> point2.z and point.z-distance < point2.z)return true;
    return false;
}

Controller::Controller(ros::NodeHandle node, const string &name_, double x_start, double y_start, double z_start){
    n = node;
    name = name_;
    start_position.x = x_start;
    start_position.y = y_start;
    start_position.z = z_start;

    rosNodeInit();
}

void Controller::rosNodeInit(){
    positionSub = n.subscribe<geometry_msgs::PoseStamped>(name+ "mavros/local_position/pose", 10, &Controller::positionCallback, this);
    positionPub = n.advertise<geometry_msgs::PoseStamped>(name+"vehicle/desPose", 10, this);
}

void Controller::positionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    position = msg->pose.position;
    position.x += start_position.x;
    position.y += start_position.y;
    position.z += start_position.z;
}

void Controller::position_publish(geometry_msgs::PoseStamped msg){
    positionPub.publish(msg);
}



GroupFlight::GroupFlight(ros::NodeHandle n, const string &name) : n(n), name(name){
    // parameters
    number_of_iris = 5;
    max_distance_between_iris = 1;
    cout << "Number of iris: " << number_of_iris << endl;
    open_data("data.txt");
    cout << "Data is open!" << endl;
    number_of_position = points.size()/number_of_iris;
    position_number = 0;
    cout << "Number of position: " << number_of_position << endl;
    cout << "Position number is: " << position_number+1 << endl;
    // iris init
    for (int i = 0; i < number_of_iris; i++){
        string name = "uav" + to_string(i) + "/";
        uav_controllers.push_back(new Controller(n, name, i, 0, 0));
    }
    

    
}

GroupFlight::~GroupFlight(){
    for (int i = 0; i < number_of_iris; i++){
        delete uav_controllers[i];
    }
}

bool GroupFlight::update(){
    which_iris_is_nearby();
    for (int i = 0; i < number_of_iris; i++){
        creation_of_control_action(i);
    }
    return check_change_position();
};

void GroupFlight::creation_of_control_action(int name){
    vector<int> iris_nearby;
    for (int i = 0; i < iris_nearby_list.size(); i++){
        if (iris_nearby_list[i].x == name){
            iris_nearby.push_back(iris_nearby_list[i].y);
        }
        if (iris_nearby_list[i].y == name){
            iris_nearby.push_back(iris_nearby_list[i].x);
        }
        
    }

    // мы должны образовать вектора с начальной точкой и конечной и знать координаты этих точек
    geometry_msgs::PoseStamped msg;
    double distance;
    double position_action[3], distance_between_iris[3][2], action_potention_field[3] = {0, 0, 0}, control_action[3]; 
    double r[3];
    for (int j = 0; j < 3 ; j++){
        distance_between_iris[j][0] =  max_distance_between_iris*2;
        distance_between_iris[j][1] = -max_distance_between_iris*2;
    }
    for (int i = 0; i < iris_nearby.size(); i++){
        r[0] = (*uav_controllers[name]).position.x - (*uav_controllers[iris_nearby[i]]).position.x;
        r[1] = (*uav_controllers[name]).position.y - (*uav_controllers[iris_nearby[i]]).position.y;
        r[2] = (*uav_controllers[name]).position.z - (*uav_controllers[iris_nearby[i]]).position.z;
        for (int j = 0; j < 3; j++){
            if (distance_between_iris[j][0] > r[j] && r[j] > 0){
                distance_between_iris[j][0] = r[j];
            }
            else if (distance_between_iris[j][1] < r[j] && r[j] < 0){
                distance_between_iris[j][1] = r[j];
            }
        }
    }               
    action_potention_field[0] = -1/(distance_between_iris[0][0] + distance_between_iris[0][1]);
    action_potention_field[1] = -1/(distance_between_iris[1][0] + distance_between_iris[1][1]);
    action_potention_field[2] = -1/(distance_between_iris[2][0] + distance_between_iris[2][1]); // 1/pow(distance_between_iris[2], 2) *
    if (isnan(action_potention_field[0]) or isinf(action_potention_field[0])){
        action_potention_field[0] = 0;
    }
    if (isnan(action_potention_field[1]) or isinf(action_potention_field[1])){
        action_potention_field[1] = 0;
    }
    if (isnan(action_potention_field[2]) or isinf(action_potention_field[2])){
        action_potention_field[2] = 0;
    }
    position_action[0] = points[number_of_iris*position_number+name].x - (*uav_controllers[name]).position.x;
    position_action[1] = points[number_of_iris*position_number+name].y - (*uav_controllers[name]).position.y;
    position_action[2] = points[number_of_iris*position_number+name].z - (*uav_controllers[name]).position.z;

    control_action[0] = (action_potention_field[0] + position_action[0])/abs(position_action[0]);
    control_action[1] = (action_potention_field[1] + position_action[1])/abs(position_action[1]);
    control_action[2] = (action_potention_field[2] + position_action[2])/abs(position_action[2]);

    control_action[0] = abs(control_action[0])>1 ? (control_action[0] > 0 ? 1: -1) : control_action[0];
    control_action[1] = abs(control_action[1])>1 ? (control_action[1] > 0 ? 1: -1) : control_action[1];
    control_action[2] = abs(control_action[2])>1 ? (control_action[2] > 0 ? 1: -1) : control_action[2];
    cout << "Action potention field: " << action_potention_field[0] << " " << action_potention_field[1] << " " << action_potention_field[2] << endl;
    control_action[0] = ((abs(position_action[0])>1)?control_action[0]: abs(position_action[0])*control_action[0]/abs(control_action[0]));
    control_action[1] = ((abs(position_action[1])>1)?control_action[1]: abs(position_action[1])*control_action[1]/abs(control_action[1]));
    control_action[2] = ((abs(position_action[2])>1)?control_action[2]: abs(position_action[2])*control_action[2]/abs(control_action[2]));
    msg.pose.position.x = (*uav_controllers[name]).position.x + control_action[0];
    msg.pose.position.y = (*uav_controllers[name]).position.y + control_action[1];
    msg.pose.position.z = (*uav_controllers[name]).position.z + control_action[2];
    cout << "Control action for " << name << " is : " << control_action[0] << " " << control_action[1] << " " << control_action[2] << endl;
    cout << "Final control action for " << name << " is : " << msg.pose.position.x << " " << msg.pose.position.y << " " << msg.pose.position.z << endl;
    (*uav_controllers[name]).position_publish(msg);

}

bool GroupFlight::check_change_position(){
    // если нужная позиция достигнута то меняем на следующую или садим аппараты
    for (int i = 0; i < number_of_iris; i++) {
        if (!is_nearby((*uav_controllers[i]).position, points[number_of_iris*position_number+i], 0.2)){
            //cout << "Error: " << i << endl;
            return 1;
        }
    }
    if (position_number == number_of_position){
        return 0;
    }
    position_number++;
    cout << "Number of position changed to: " << position_number << endl;
    return 1;

}

void GroupFlight::which_iris_is_nearby(){
    iris_nearby_list.clear();
    for (int i = number_of_iris-1; i > -1; --i){
        for (int j = 0; j < i; j++){
            if (is_nearby((*uav_controllers[j]).position, (*uav_controllers[i]).position, max_distance_between_iris)){
                geometry_msgs::Point part;
                part.x = i;
                part.y = j;
                iris_nearby_list.push_back(part);
            }
        }
    }
}

void GroupFlight::open_data(string name){
    fstream file("../input_data/"+name); 
    string line;
    geometry_msgs::Point point;
    
    while (getline(file, line)){
        char *b = new char[line.length() + 1];
        strcpy(b, line.c_str());
        
        char * a = strtok(b, " ");
        vector<double> x;
        for (int i = 0; i < 20; i++){
            if (char(*a) == '|'){
                point.x = x[0];
                point.y = x[1];
                point.z = x[2];
                points.push_back(point);
                x.clear();
                a = strtok(NULL, " ");
                continue;
            }
            
            x.push_back(atof(a));
            a = strtok(NULL, " ");
            
        }
        delete [] b;
        
    }
    file.close(); // закрываем файл
    for (int i = 0; i < points.size(); i++){
        cout << points[i].x << " " << points[i].y << " " << points[i].z << endl;
    }
    for (int i = 0; i < number_of_iris; i++){
        point.x = i;
        point.y = 0;
        point.z = 0;
        points.push_back(point);
    } // посадка 
    
};



