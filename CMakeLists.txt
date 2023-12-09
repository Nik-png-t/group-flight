cmake_minimum_required(VERSION 3.0.2)
project(building_map)
set(CMAKE_CXX_STANDARD 17)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD_REQUIRED ON)



# находим необходимые пакеты для сборки
# компоненты ROS
find_package(catkin REQUIRED COMPONENTS
  visualization_msgs
  sensor_msgs
  cv_bridge
  roscpp
  std_msgs
  image_transport
  )

include_directories(
  header
  input_data
  ${catkin_INCLUDE_DIRS}
)

# добавляем библиотеки для сборки
# библиотека постройки карты
add_library(group_flight_lib STATIC src/group_flight_controller.cpp)

# добавляем исполняемые файлы
# нода для запуска построение карты
add_executable(group_flight_controller_node src/group_flight_controller_node.cpp)

# libraris link for building a map system
target_link_libraries(group_flight_controller_node  group_flight_lib ${catkin_LIBRARIES})