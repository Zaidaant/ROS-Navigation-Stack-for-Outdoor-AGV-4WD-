# Menentukan versi minimum CMake yang dibutuhkan
cmake_minimum_required(VERSION 3.0.2)

# Mendefinisikan nama project/paket
project(agv4wd_project)

# Mencari paket-paket catkin yang dibutuhkan
# Kita akan butuh ini nanti saat membuat node C++ atau Python
find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
)

# Fungsi paling penting dari catkin
# Mendeklarasikan paket ini ke sistem build
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES ${PROJECT_NAME}
#  CATKIN_DEPENDS rospy std_msgs
#  DEPENDS system_lib
)

# Menentukan direktori untuk file header C++
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Bagian untuk C++ executables (dikosongkan untuk sekarang)
# add_executable(${PROJECT_NAME}_node src/agv4wd_project_node.cpp)
# target_link_libraries(${PROJECT_NAME}_node ${catkin_LIBRARIES})


###################################
## INSTALL - BAGIAN PALING PENTING UNTUK MASALAH ANDA ##
###################################

# Perintah ini memberitahu CMake/Catkin untuk meng-install
# direktori launch, urdf, dan rviz agar bisa ditemukan oleh ROS
install(DIRECTORY launch urdf rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
