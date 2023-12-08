#include <header/group_flight_controller.hpp>


Controller::Controller(ros::NodeHandle node, const string &name_){
    n = node;
    name = name_;
}

void Controller::rosNodeInit(){
    positionSub = n.subscribe<geometry_msgs::PoseStamped>(name+ "mavros/local_position/pose", 10, &Controller::positionCallback, this);
    positionPub = n.advertise<geometry_msgs::PoseStamped>(name+"vehicle/desPose", 10, this);
}

void Controller::positionCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    position = msg->pose.position;
}

void Controller::position_publish(const geometry_msgs::PoseStamped::ConstPtr& msg){
    positionPub.publish(msg);
}



GroupFlight::GroupFlight(ros::NodeHandle n, const string &name) : n(n), name(name){
    // parameters
    number_of_iris = 5;
    cout << "Number of iris: " << number_of_iris << endl;
    open_data("data.txt");
    cout << "Data is open!" << endl;
    // iris init
    Controller uav0 = Controller(n, "uav0/");
    Controller uav1 = Controller(n, "uav1/");
    Controller uav2 = Controller(n, "uav2/");
    Controller uav3 = Controller(n, "uav3/");
    Controller uav4 = Controller(n, "uav4/");

    
}

int GroupFlight::update(){
    // if last point return 0
    return 1;
};

void GroupFlight::open_data(string name){
    fstream file("../input_data/"+name); 
    string line;
    int coord = 0;
    geometry_msgs::Point point;
    while (getline(file, line)){
        char *b = new char[str.length() + 1];
    strcpy(b, str.c_str());
    
    char * a;
    a = strtok(b, " ");
    vector<double> x;
    for (int i = 0; i < 19; i++){
        cout << a;
        if (a == "|"){
            // do somefing
            x.clear();
        }
        x.push_back(atof(a));
        a = strtok(NULL, " ");
        
    }
    delete [] b;
        cout << line << endl;
        for (int i  = 0; i < line.size(); i++){
            if (char(line[i]) == ' ' or char(line[i]) == '|'){continue;}
            if (coord == 0){
                if (line[i+1] == ' '){
                    coord += 1;
                }
                point.x = atof(&line[i]);
                cout << line[i] << " ";
            }
            else if (coord == 1){
                if (line[i+1] == ' '){
                    coord += 1;
                }
                point.y = atof(&line[i]);
                cout << line[i] << " ";
            }
            else {
                point.z = atof(&line[i]);
                points.push_back(point);
                if (line[i+1] == ' '){
                    coord = 0;
                }
                cout << line[i] << endl;
            }
        }
    }
    for (int i = 0; i < points.size(); i++){
        cout << points[i].x << " " << points[i].y << " " << points[i].z << endl;
    }
    file.close(); // закрываем файл
};



