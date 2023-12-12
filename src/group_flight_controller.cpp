#include <header/group_flight_controller.hpp>


bool is_nearby(geometry_msgs::Point point, geometry_msgs::Point point2, double distance=0.5){
    if (point.x + distance> point2.x and point.x-distance < point2.x and\
        point.y + distance> point2.y and point.y-distance < point2.y and\
        point.z + distance> point2.z and point.z-distance < point2.z)return true;
    return false;
}

Controller::Controller(ros::NodeHandle node, const string &name_){
    n = node;
    name = name_;

    rosNodeInit();
}

void Controller::rosNodeInit(){
    positionSub = n.subscribe<geometry_msgs::PoseStamped>(name+ "mavros/local_position/pose", 10, &Controller::positionCallback, this);
    positionPub = n.advertise<geometry_msgs::PoseStamped>(name+"vehicle/desPose", 10, this);
}

void Controller::positionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    position = msg->pose.position;
}

void Controller::position_publish(geometry_msgs::PoseStamped msg){
    positionPub.publish(msg);
}



GroupFlight::GroupFlight(ros::NodeHandle n, const string &name) : n(n), name(name){
    // parameters
    number_of_iris = 5;
    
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
        uav_controllers.push_back(new Controller(n, name));
    }
    

    
}

GroupFlight::~GroupFlight(){
    for (int i = 0; i < number_of_iris; i++){
        delete uav_controllers[i];
    }
}

bool GroupFlight::update(){
    // if last point return 0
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
        //cout << iris_nearby_list[i].x << " " << iris_nearby_list[i].y << endl;
    }
    //cout << endl; 

    // do some control action
    geometry_msgs::PoseStamped control_action;
    double position_action[3], distance_between_iris[3], action_potention_field[3] = {0, 0, 0}; 
    for (int i = 0; i < iris_nearby.size(); i++){
        distance_between_iris[0] = (*uav_controllers[name]).position.x - (*uav_controllers[iris_nearby[i]]).position.x;
        distance_between_iris[1] = (*uav_controllers[name]).position.y - (*uav_controllers[iris_nearby[i]]).position.y;
        distance_between_iris[2] = (*uav_controllers[name]).position.z - (*uav_controllers[iris_nearby[i]]).position.z;
        action_potention_field[0] += 1/pow(distance_between_iris[0], 2) * distance_between_iris[0];
        action_potention_field[1] += 1/pow(distance_between_iris[1], 2) * distance_between_iris[1];
        action_potention_field[2] += 1/pow(distance_between_iris[2], 2) * distance_between_iris[2];
        }
    position_action[0] = (*uav_controllers[name]).position.x - points[number_of_iris*position_number+name].x;
    position_action[1] = (*uav_controllers[name]).position.y - points[number_of_iris*position_number+name].y;
    position_action[2] = (*uav_controllers[name]).position.z - points[number_of_iris*position_number+name].z;
    cout << points[name].x << " " << points[name].y << " " << points[name].z << endl;
    control_action.pose.position.x = (name +1) ;
    control_action.pose.position.y = (name+1 ) ;
    control_action.pose.position.z = (name +1) ;
    cout << control_action.pose.position.x << " " << control_action.pose.position.y << endl;
    (*uav_controllers[name]).position_publish(control_action);

}

bool GroupFlight::check_change_position(){
    // если нужная позиция достигнута то меняем на следующую или садим аппараты
    for (int i = 0; i < number_of_iris; i++) {
        if (!is_nearby((*uav_controllers[i]).position, points[number_of_iris*position_number+i], 0.1)){
            return 1;
        }
    }
    if (position_number == number_of_position){
        return 0;
    }
    position_number+=1;
    return 1;

}

void GroupFlight::which_iris_is_nearby(){
    iris_nearby_list.clear();
    for (int i = number_of_iris-1; i > -1; --i){
        for (int j = 0; j < i; j++){
            if (is_nearby((*uav_controllers[j]).position, (*uav_controllers[i]).position)){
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



