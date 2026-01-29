#include <grasp.hpp>
#include <iostream>

int main() {
  // Initial parameters:
  double l1 = 0.10;
  double l2 = 0.20;
  double r = 5.0;
  double tau_step = 0.005;

  unsigned int num_contact_points = 2;
  unsigned int num_joints_per_finger = 2;
  double min_torque = -0.1;
  double max_torque = 0.1;
  double static_friction_coefficient = 1.0;
  double object_mass = 1.0 / 9.80665;

  // Transformation matrices of the finger contact points with respect to the base of the hand frame
  std::vector<Eigen::MatrixXd> base_hand_T_contact_point = {
    (Eigen::MatrixXd(4, 4) <<
    0,   1,   0,   0,
    0,   0,   1,  -r,
    1,   0,   0,   0,
    0,   0,   0,   1).finished(),
    (Eigen::MatrixXd(4, 4) <<
    1,   0,   0,   0,
    0,   0,  -1,   r,
    0,   1,   0,   0,
    0,   0,   0,   1).finished()
  };

  // Transformation matrix of the object with respect to the base of the hand frame
  Eigen::MatrixXd base_hand_T_object = (Eigen::MatrixXd(4, 4) <<
  1, 0, 0, 0,
  0, 1, 0, 0,
  0, 0, 1, 0,
  0, 0, 0, 1).finished();

  // Jacobians
  std::vector<Eigen::MatrixXd> jacobians;
  Eigen::MatrixXd J1(3,2);
  J1 << 0, 0,
        l1, 0,
        l2, l2;

  Eigen::MatrixXd J2(3,2);
  J2 << 0, 0,
        l1, 0,
        -l2, -l2;
  jacobians.push_back(J1);
  jacobians.push_back(J2);


  // OPTION 1. Using the previous values
  // Grasp grasp( num_contact_points,
  //   num_joints_per_finger,
  //   min_torque,
  //   max_torque,
  //   base_hand_T_contact_point,
  //   base_hand_T_object,
  //   jacobians,
  //   static_friction_coefficient,
  //   object_mass);

  // OPTION 2. Using some of the previous values and the yaml located in grasp_configuration
  // std::string yaml_file = "test1.yaml";
  // Grasp grasp( num_contact_points,
  //   num_joints_per_finger,
  //   base_hand_T_object,
  //   static_friction_coefficient,
  //   object_mass, yaml_file);

  // OPTION 3. Using some of the previous values and the yaml located in grasp_configuration_all
    Grasp grasp("test_m");
    grasp.optimizationAlgorithm();



    // bool result = grasp.calculateSolutions();
    // if(result){
    //   grasp.optimize(0);
    // }





    return 0;
}
