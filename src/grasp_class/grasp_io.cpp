#include <algorithm>
#include <cmath>
// #include <grasp.h>
#include "grasp.hpp"
#include <iostream>
#include <limits>

#include <cmath>
#include <iomanip>
#include <iostream>
#include <fstream>

#include <ratio>
#include <yaml-cpp/yaml.h>
#include <filesystem>



/*! \brief  Constructor
*   \param[in] num_contact_points Number of contact points involved in the grasping, one contact point per finger is considered
*   \param[in] num_joints_per_finger  Number of joints per finger
    \param[in] min_torque Minimum torque for all the joints of all the fingers, assuming all joints have the same minimum torque
    \param[in] max_torque Maximum torque for all the joints of all the fingers, assuming all joints have the same maximum torque
    \param[in] base_hand_T_contact_point Transformation matrices of the finger contact points with respect to the base of the hand frame
    \param[in] base_hand_T_object  Transformation matrix of the object with respect to the base of the hand frame
    \param[in] jacobians Jacobian matrices for each finger
    \param[in] static_friction_coefficient Static Friction Coefficient between the fingers and the object it is assumed to be the same for all contact points
    \param[in] object_mass Object mass
*   \return
*/
Grasp::Grasp(unsigned int num_contact_points,
  unsigned int num_joints_per_finger,
  double min_torque,
  double max_torque,
  const std::vector<Eigen::MatrixXd>& base_hand_T_contact_point,
  const Eigen::MatrixXd& base_hand_T_object,
  const std::vector<Eigen::MatrixXd>& jacobians,
  const std::vector<Eigen::VectorXd>& initial_torques,
  double static_friction_coefficient,
  double object_mass,
  std::string filename):
    num_contact_points(num_contact_points),
    num_joints_per_finger(num_joints_per_finger),
    tau_min(min_torque),
    tau_max(max_torque),
    mu(static_friction_coefficient),
    object_mass(object_mass),
    base_hand_T_contact_point(base_hand_T_contact_point),
    base_hand_T_object(base_hand_T_object),
    jacobians(jacobians),
    initial_torques(initial_torques)
  {
      getConfDirectory(filename);
      setUp();
};

/*! \brief  Constructor with yaml file
*   \param[in] num_contact_points Number of contact points involved in the grasping, one contact point per finger is considered
*   \param[in] num_joints_per_finger  Number of joints per finger
    \param[in] base_hand_T_object  Transformation matrix of the object with respect to the base of the hand frame
    \param[in] static_friction_coefficient Static Friction Coefficient between the fingers and the object it is assumed to be the same for all contact points
    \param[in] object_mass Object mass
    \param[in] filename Yaml file name that contains the min_torque, max_torque, base_hand_T_contact_point and jacobians, either the whole directory or only the filename with or without the extension (.yaml) assuming it is located on the conf folder
*   \return
*/
Grasp::Grasp(unsigned int num_contact_points,
  unsigned int num_joints_per_finger,
  const Eigen::MatrixXd& base_hand_T_object,
  double static_friction_coefficient,
  double object_mass,
  std::string filename):
  num_contact_points(num_contact_points),
  num_joints_per_finger(num_joints_per_finger),
  mu(static_friction_coefficient),
  object_mass(object_mass),
  base_hand_T_object(base_hand_T_object){

    getConfDirectory(filename, "grasp_configuration");
    //  Read the configuration file
    if(readConfigurationFile(directory_configuration_file)){
        std::cout << "Grasp: Configuration file has been succesfully read" << std::endl;
    }
    setUp();
  }


  Grasp::Grasp(std::string filename){
    getConfDirectory(filename, "grasp_configuration_all");
    //  Read the configuration file
    if(readConfigurationFile(directory_configuration_file)){
        std::cout << "Grasp: Configuration file has been succesfully read" << std::endl;
    }
    setUp();
  }


  Grasp::Grasp(){
  }

/*! \brief  Destructor
*   \return
*/
Grasp::~Grasp(){}




/*! \brief  Set Up that initializes the necessary variables needed to execute an optimization of the grasp
*   \param[in] num_contact_points Number of contact points involved in the grasping, one contact point per finger is considered
*   \param[in] num_joints_per_finger  Number of joints per finger
    \param[in] min_torque Minimum torque for all the joints of all the fingers, assuming all joints have the same minimum torque
    \param[in] max_torque Maximum torque for all the joints of all the fingers, assuming all joints have the same maximum torque
    \param[in] base_hand_T_contact_point Transformation matrices of the finger contact points with respect to the base of the hand frame
    \param[in] base_hand_T_object  Transformation matrix of the object with respect to the base of the hand frame
    \param[in] jacobians Jacobian matrices for each finger
    \param[in] static_friction_coefficient Static Friction Coefficient between the fingers and the object it is assumed to be the same for all contact points
    \param[in] object_mass Object mass
*   \return
*/
void Grasp::setUp(unsigned int num_contact_points_,
  unsigned int num_joints_per_finger_,
  double min_torque_,
  double max_torque_,
  const std::vector<Eigen::MatrixXd>& base_hand_T_contact_point_,  // Transformation matrices of the finger contact points with respect to the base of the hand frame
  const Eigen::MatrixXd& base_hand_T_object_,                     // Transformation matrix of the object with respect to the base of the hand frame
  const std::vector<Eigen::MatrixXd>& jacobians_,
  const std::vector<Eigen::VectorXd>& initial_torques_,
  double static_friction_coefficient_,
  double object_mass_){

  // // PAS 0: Check that the sizes match
  // if (base_hand_T_contact_point_.size() != num_contact_points_) {
  //   throw std::runtime_error("Input Error: The number of transformation matrices between the contact points wrt the base hand (base_hand_T_contact_point) is not equal to the num_contact_points");
  // }
  // if (jacobians_.size() != num_contact_points_) {
  //   throw std::runtime_error("Input Error: The number of Jacobian matrices (jacobians) is not equal to the num_contact_points");
  // }

  base_hand_T_contact_point.clear();
  jacobians.clear();
  initial_torques.clear();

  num_contact_points = num_contact_points_;
  num_joints_per_finger = num_joints_per_finger_;
  tau_min = min_torque_;
  tau_max = max_torque_;
  base_hand_T_contact_point = std::move(base_hand_T_contact_point_);
  base_hand_T_object = std::move(base_hand_T_object_);
  jacobians = std::move(jacobians_);
  initial_torques = std::move(initial_torques_);
  mu = static_friction_coefficient_;
  object_mass = object_mass_;

  setUp();
}


/*! \brief  Set Up that initializes the necessary variables needed to execute an optimization of the grasp
*   \return
*/
void Grasp::setUp(){
  Eigen::Vector3d position;
  Eigen::Matrix3d rotation;
  jacobian_tras_pseudoinv.clear();
  positions.clear();
  rotations.clear();
  cpi_R_bh.clear();
  contact_point_T_base_hand.clear();
  adjoint_contact_point_T_base_hand.clear();
  // Eigen::MatrixXd object_T_base_hand = base_hand_T_object.inverse(); // Transformation matrix of the base of the hand with respect to the object frame

  printVariables();
  // PAS 0: Check that the sizes match
  if (base_hand_T_contact_point.size() != num_contact_points) {
    throw std::runtime_error("Input Error: The number of transformation matrices between the contact points wrt the base hand (base_hand_T_contact_point) is not equal to the num_contact_points");
  }
  if (jacobians.size() != num_contact_points) {
    throw std::runtime_error("Input Error: The number of Jacobian matrices (jacobians) is not equal to the num_contact_points");
  }
  if (initial_torques.size() != num_contact_points) {
    throw std::runtime_error("Input Error: The number of initial torques (initial_torques) is not equal to the num_contact_points");
  }

  // PAS 1: Check that the given initial torques are within range
  if (!checkTorquesInRange(initial_torques)){
    throw std::runtime_error( "Initial torques out of range [" + std::to_string(tau_min) + ", " + std::to_string(tau_max) + "]");
  }

  // PAS 2: Store the pseudoinverse of the transposed jacobians
  for (Eigen::MatrixXd jaqui:jacobians){
    jacobian_tras_pseudoinv.push_back(pseudoInverse(jaqui.transpose()));
  }
  for (size_t i = 0; i < jacobian_tras_pseudoinv.size(); ++i) {
      std::cout << "jacobian_tras_pseudoinv " << i << ":\n" << jacobian_tras_pseudoinv[i] << "\n\n";
  }

  // PAS 3: Store the positions and rotations of the contact points with respect to the base of the hand
  for (const auto& hand_T_contact : base_hand_T_contact_point) {
      // object_T_contact_point = object_T_base_hand * hand_T_contact;

      position = hand_T_contact.block<3,1>(0,3);
      rotation = hand_T_contact.block<3,3>(0,0);

      positions.push_back(position);
      rotations.push_back(rotation); //bh_R_cpi
      cpi_R_bh.push_back(rotation.inverse());
      contact_point_T_base_hand.push_back(hand_T_contact.inverse());
  }

  std::cout << "A" << std::endl;

  adjoint_contact_point_T_base_hand = computeAdjoints(contact_point_T_base_hand);

  std::cout << "A" << std::endl;
  std::cout << "Positions w.r.t Base Hand:" << std::endl;
  for (const auto& pos : positions) {
      std::cout << pos.transpose() << std::endl;
  }

  std::cout << "Rotations w.r.t Base Hand:" << std::endl;
  for (const auto& rot : rotations) {
      std::cout << rot << std::endl << std::endl;
  }

  // std::cout << "contact_point_R_base_hand:" << std::endl;
  // for (const auto& inv_rot : cpi_R_bh) {
  //     std::cout << inv_rot << std::endl << std::endl;
  // }

  std::cout << "contact_point_T_base_hand:" << std::endl;
  for (const auto& inv_rot : contact_point_T_base_hand) {
      std::cout << inv_rot << std::endl << std::endl;
  }

  std::cout << "adjoint_contact_point_T_base_hand:" << std::endl;
  for (const auto& adj : adjoint_contact_point_T_base_hand) {
      std::cout << adj << std::endl << std::endl;
  }

  // PAS 4: Compute and store the grasp matrix
  G = computeGraspMatrix();

  std::cout << "G :" << std::endl;
  std::cout << G << std::endl;
  std::cout << "--------------------------" << std::endl;



}



/* Related to reading a YAML file*/

/*! \brief  Obtain the directory of the /conf folder
    \param[in] yaml_conf_file string that can either contain the absolute path of the grasp conf file or the file name (with or without extension) that is located in the conf/grasp_configuration folder.
    \param[in] folder_name This will only be used when the yaml_conf_file is not the absolute path. It should either be grasp_configuration or grasp_configuration_all.
*   \return
*/
void Grasp::getConfDirectory(std::string yaml_conf_file, std::string folder_name){

  // The param yaml_conf_file can either be the filename or the path to the configuration file
  // Check if yaml_conf_file has a "/".
  bool is_a_file_path = (yaml_conf_file.find('/') != std::string::npos);
  // If so the yaml_conf_file is a path.
  //! REMINDER: The location does not matter, it can be outside the /conf directory
  if(is_a_file_path){
      // Path of the configuration file. Example: ../conf/grasp_configuration/V4R284.yaml
      std::filesystem::path path_conf_file = yaml_conf_file;
      // Absolute path of the configuration file. Example: ~/..../conf/grasp_configuration/V4R284.yaml
      std::filesystem::path directory = std::filesystem::absolute(path_conf_file);
      // Save absolute path of the configuration file as a string into the class variable: directory_configuration_file
      directory_configuration_file = directory;
      // Remove the filename to the absolute path to obtain the directory of the conf folder (that contains the yaml_conf_file)
      directory.remove_filename(); //Example: ~/..../conf/grasp_configuration/
      // If it is not in the conf/grasp_configuration folder
      if (directory.string().find("conf/grasp_configuration") != std::string::npos){
        // Remove the folder where the configuration file is stored. One parent_path removes last / and the other removes the /grasp_configuration
        directory = directory.parent_path().parent_path(); //Example: ~/..../conf;
        // Save the absolute path of te conf file as a string into the class variable: directory_conf_folder.
        directory_conf_folder = directory;  //Example: ~/..../conf;
      }
      else{
        // Save the absolute path of te conf file as a string into the class variable: directory_conf_folder.
        directory_conf_folder = directory;  //Example: ~/..../conf;
        directory_conf_folder += '/';       //Example: ~/..../conf/;
      }

      std::cout << "directory: " << directory << std::endl;
       // Extract the filename (without the .yaml) to obtain the hand name and save it as a string into the class variable: file_name
       file_name = path_conf_file.stem(); //Example: V4R284
  }
  // Otherwise it is the filename
  //! WARNING: The folder names DO matter (conf and grasp_configuration folders)
  else{

      // Obtain the path of the grasp.cpp file. Example: /home/users/marina.pujol/Documents/colcon_ws/a_ros2/src/grasp_optimization/src/grasp.cpp
      std::filesystem::path currentPath(__FILE__);
      // Obtain the path of the src folder of the  package. Example: /home/users/marina.pujol/Documents/colcon_ws/a_ros2/src/grasp_optimization/src
      while (currentPath.filename() != "src" && currentPath.has_parent_path()) {
          currentPath = currentPath.parent_path();
      }
      // Path of the folder over src: Example: /home/users/marina.pujol/Documents/colcon_ws/a_ros2/src/grasp_optimization
      currentPath = currentPath.parent_path();
      // Move towards the conf folder
      currentPath /= "conf/";
      

      // Move towards the conf folder
      // currentPath /= "../conf/";
      // Write the path to the conf and the conf/grasp_optimization path
      std::string conf_folder = currentPath;
      std::string configuration_files_folder = conf_folder + folder_name + "/";
      std::string configuration_file_path;
      // Absolute path of the configuration file. Example: ~/..../conf/configuration_files/
      std::filesystem::path directory = std::filesystem::absolute(conf_folder);
      // Save the absolute path as a string into the class variable: directory_conf_folder.
      directory_conf_folder = directory / "grasp_result";
      bool has_extension = (yaml_conf_file.find('.') != std::string::npos);
      // If the yaml_conf_file does not have an extension (.yaml) we need to add it
      if(has_extension){
          configuration_file_path = configuration_files_folder + yaml_conf_file;
          // Search for the dot
          size_t lastDotPos = yaml_conf_file.find_last_of('.');
          if (lastDotPos != std::string::npos) {
              // Remove the last part after the dot
              file_name = yaml_conf_file.substr(0, lastDotPos);
          }
      }
      else{
          configuration_file_path = configuration_files_folder + yaml_conf_file + ".yaml";
          file_name = yaml_conf_file;
      }
      // Absolute path of the configuration file. Example: ~/..../conf/configuration_files/V4R284.yaml
      directory = std::filesystem::absolute(configuration_file_path);
      // Save absolute path of the configuration file as a string into the class variable: directory_configuration_file
      directory_configuration_file = directory;
  }
  std::cout << "Yaml file name is: " << file_name << '\n'
            << "The yaml files are located in the folder: " << directory_conf_folder << std::endl
            << "The configuration folder is located at " << directory_configuration_file << std::endl;
}



/*! \brief  Read the grasp configuration YAML file and store its values
    \param[in] filename  Absolute directory of the grasp configuration YAML file.
*   \return
*/
bool Grasp::readConfigurationFile(const std::string &filename) {

  YAML::Node config;
  try {
      config = YAML::LoadFile(filename);
  } catch (const YAML::BadFile &e) {
      std::cerr << "Error loading the file: " << filename << "\n";
      return false;
  }

  try {
     // There are two types of yaml files. The ones that have all the initial parameters defined (located in grasp_configuration_all) and the ones that have only certain parameters defined
     if (filename.find("grasp_configuration_all") != std::string::npos) {
      // Num contact points
      if(config["num_contact_points"])
        num_contact_points = config["num_contact_points"].as<int>();
      else{
        std::cerr << "No 'num_contact_points' found in the YAML file..\n";
      }
      // Num joints per finger
      if(config["num_joints_per_finger"])
        num_joints_per_finger = config["num_joints_per_finger"].as<int>();
      else{
        std::cerr << "No 'num_joints_per_finger' found in the YAML file..\n";
      }
      // Static Friction Coefficient
      if(config["static_friction_coefficient"])
        mu = config["static_friction_coefficient"].as<double>();
      else{
        mu = 0.5;
        std::cerr << "No 'static_friction_coefficient' found in the YAML file..\n";
      }
      // Object mass
      if(config["object_mass"])
        object_mass = config["object_mass"].as<double>();
      else{
        object_mass = 0.35;
        std::cerr << "No 'object_mass' found in the YAML file..\n";
      }
      //Transformation matrices for the object. From the base hand to the contact point
      if(config["base_hand_T_object"]) {
        Eigen::MatrixXd mat(4, 4);
        for (size_t i = 0; i < 4; ++i) {
          for (size_t j = 0; j < 4; ++j) {
            mat(i, j) = config["base_hand_T_object"][i][j].as<double>();
          }
        }
        base_hand_T_object = mat;
      } else {
          std::cerr << "No  'base_hand_T_object' found in the YAML file.\n";
      }
    }
    // Min torque
    if(config["min_torque"])
      tau_min = config["min_torque"].as<double>();
    else{
      tau_min = -0.7;
      std::cerr << "No 'min_torque' found in the YAML file..\n";
    }
    // Max torque
    if(config["max_torque"])
      tau_max = config["max_torque"].as<double>();
    else{
      tau_max = 0.7;
      std::cerr << "No 'max_torque' found in the YAML file..\n";
    }

    base_hand_T_contact_point.clear();
    jacobians.clear();

    // Transformation matrices for each contact point. From the base hand to the contact point
    // base_hand_T_contact_point
    if(config["base_hand_T_contact_point"]) {
      for (const auto &node : config["base_hand_T_contact_point"]) {
        Eigen::MatrixXd mat(4, 4);
        for (size_t i = 0; i < 4; ++i) {
          for (size_t j = 0; j < 4; ++j) {
            mat(i, j) = node[i][j].as<double>();
          }
        }
        base_hand_T_contact_point.push_back(mat);
      }
    } else {
        std::cerr << "No  'base_hand_T_contact_point' found in the YAML file.\n";
    }

    // Jacobian matrices for each finger
    if(config["jacobians"]) {
      for (const auto &node : config["jacobians"]) {
        Eigen::MatrixXd mat(6, num_joints_per_finger);
        for (size_t i = 0; i < 6; ++i) {
          for (size_t j = 0; j < num_joints_per_finger; ++j) {
            // std::cout << "i: " << i << "j: " << j <<" -> " << node[i][j].as<double>()<<std::endl;
            mat(i, j) = node[i][j].as<double>();
          }
        }
        jacobians.push_back(mat);
      }
    } else {
        std::cerr << "No 'jacobians' found in the YAML file.\n";
    }

    // std::cout << "Jacobians:" << std::endl;
    // for (size_t i = 0; i < jacobians.size(); ++i) {
    //     std::cout << "Jacobian " << i << ":\n" << jacobians[i] << std::endl;
    // }
    initial_torques.clear();
    // Initial torques for each finger
    if (config["torques"]) {
        for (const auto &node : config["torques"]) {
            Eigen::VectorXd vec(num_joints_per_finger);
            for (size_t j = 0; j < num_joints_per_finger; ++j) {
                vec(j) = node[j].as<double>();
            }
            initial_torques.push_back(vec);
        }
    } else {
        std::cerr << "No 'torques' found in the YAML file.\n";
    }
    // std::cout << "Initial Torques:" << std::endl;
    // for (size_t i = 0; i < initial_torques.size(); ++i) {
    //     std::cout << "Finger " << i << ":\n" << initial_torques[i].transpose() << std::endl;
    // }



  }catch(const YAML::ParserException& ex) {
    std::cout << ex.what() << std::endl;
    return  false;
  }

  return true;


}



/*! \brief  Writes in a YAML file all the possible torques combinations that guarantee an stable grasp
*   \return
*/
void Grasp::saveToYAML() const {
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "torque_solutions" << YAML::Value << YAML::BeginSeq;

  for (const auto& solution : torque_solutions) {
      out << YAML::Flow << YAML::BeginSeq;
      for (double val : solution) {
          out << val;
      }
      out << YAML::EndSeq;
  }

  out << YAML::EndSeq;
  out << YAML::EndMap;

  std::string full_path = directory_conf_folder + "/" + file_name;
  std::ofstream fout(full_path);
  if (!fout) {
      std::cerr << "Error opening file for writing: " << full_path << std::endl;
      return;
  }
  fout << out.c_str();
  fout.close();

  std::cout << "YAML file saved to: " << full_path << std::endl;
}



void Grasp::printVariables() const {
  std::cout << "----------------------------------------------------------------------" << std::endl;
  std::cout << "Input variables: " << std::endl;

  std::cout << "Number of contact points: " << num_contact_points << std::endl;
  std::cout << "Number of joints per finger: " << num_joints_per_finger << std::endl;
  std::cout << "Minimum torque (tau_min): " << tau_min << std::endl;
  std::cout << "Maximum torque (tau_max): " << tau_max << std::endl;

  std::cout << "base_hand_T_contact_point matrices:" << std::endl;
  for (size_t i = 0; i < base_hand_T_contact_point.size(); ++i) {
      std::cout << "Matrix " << i << ":\n" << base_hand_T_contact_point[i] << std::endl;
  }

  std::cout << "base_hand_T_object matrix:\n" << base_hand_T_object << std::endl;

  std::cout << "Jacobians:" << std::endl;
  for (size_t i = 0; i < jacobians.size(); ++i) {
      std::cout << "Jacobian " << i << ":\n" << jacobians[i] << std::endl;
  }

  std::cout << "Initial Torques:" << std::endl;
  for (size_t i = 0; i < initial_torques.size(); ++i) {
      std::cout << "Finger " << i << ":\n" << initial_torques[i].transpose() << std::endl;
  }
  std::cout << "Static Friction coefficient (mu): " << mu << std::endl;
  std::cout << "Object mass: " << object_mass << std::endl;
  std::cout << "----------------------------------------------------------------------" << std::endl;

}


std::ostream& operator<<(std::ostream& os, NormType n) { switch (n) { case L1: os << "L1"; break; case L2: os << "L2"; break; case LINFINITY: os << "LINFINITY"; break; } return os; }




// void Grasp::saveAllLogsToCSV(const std::vector<Grasp::IterationLog>& logs,   const std::string& full_path)
// {
//   std::cout << "A" << std::endl;
//     if (logs.empty())
//         return;
//     std::cout << "B" << std::endl;
//     std::ofstream file(full_path);
//     std::cout << "C" << std::endl;
//     if (!file.is_open())
//         throw std::runtime_error("No s'ha pogut obrir el fitxer: " + full_path);

//         std::cout << "D" << std::endl;
//     const size_t num_fingers = logs.size();
//     std::cout << "E" << std::endl;
//     // Escriure capçalera
//     for (size_t f = 0; f < num_contact_points; ++f)
//     {
//         file << "F" << f << "_x,"
//              << "F" << f << "_y,"
//              << "F" << f << "_z";

//         for (int t = 0; t < logs[0].torques[f].size(); ++t)
//             file << ",T" << f << "_" << t;
//     }
//     file << "\n";

//     std::cout << "F" << std::endl;
//     std::cout << logs[0].forces.size();
//     // Escriure totes les iteracions
//     for (const auto& log : logs)
//     {
//       std::cout << "a" << std::endl;
//         for (size_t f = 0; f < num_contact_points; ++f)
//         {
//           std::cout << "b" << std::endl;
//             const Eigen::Vector3d& force = log.forces[f];
//             const Eigen::VectorXd& torque = log.torques[f];

//             file << force.x() << "," << force.y() << "," << force.z();

//             for (int t = 0; t < torque.size(); ++t)
//                 file << "," << torque(t);
//         }
//         file << "\n";
//     }
//     std::cout << "G" << std::endl;
//     file.close();
// }





// void Grasp::saveAllLogsToCSV(  const std::vector<IterationLog>& iteration_logs, const std::string& full_path)
// {
//   std::ofstream file(full_path);

//   if (!file.is_open())
//       throw std::runtime_error("No s'ha pogut obrir el fitxer CSV: " + full_path);

//   // Header genèric (joints dinàmics)
//   file << "iter,finger,fx,fy,fz,joint,tau\n";

//   for (size_t iter = 0; iter < iteration_logs.size(); ++iter)
//   {
//       const auto& forces_iter  = iteration_logs[iter].forces;
//       const auto& torques_iter = iteration_logs[iter].torques;

//       const size_t n_fingers = std::min(forces_iter.size(), torques_iter.size());

//       for (size_t finger = 0; finger < n_fingers; ++finger)
//       {
//           const auto& f = forces_iter[finger];
//           const auto& t = torques_iter[finger];

//           // Si no hi ha torques, escrivim igualment la força
//           if (t.size() == 0)
//           {
//               file << iter << "," << finger << ","
//                    << f.x() << "," << f.y() << "," << f.z()
//                    << ",-1,NaN\n";
//               continue;
//           }

//           for (int j = 0; j < t.size(); ++j)
//           {
//               file << iter << "," << finger << ","
//                    << f.x() << "," << f.y() << "," << f.z() << ","
//                    << j << "," << t(j) << "\n";
//           }
//       }
//   }

//   file.close();
// }


// void Grasp::saveAllLogsToCSV(const std::vector<IterationLog>& iteration_logs,  const std::string& full_path)
// {
//     std::ofstream file(full_path);
//     if (!file.is_open())
//     {
//         std::cerr << "Error: no s'ha pogut obrir el fitxer CSV: " << full_path << std::endl;
//         return;
//     }

//     // Escriure capçalera opcional
//     file << "log_index,force_index,fx,fy,fz,torques...\n";

//     for (size_t log_i = 0; log_i < iteration_logs.size(); ++log_i)
//     {
//         const IterationLog& log = iteration_logs[log_i];

//         size_t num_forces = log.forces.size();
//         size_t num_torques = log.torques.size();

//         // Comprovació de coherència: forces i torques han de tenir la mateixa mida
//         size_t max_entries = std::max(num_forces, num_torques);

//         for (size_t i = 0; i < max_entries; ++i)
//         {
//             file << log_i << "," << i << ",";

//             // Forces
//             if (i < num_forces)
//             {
//                 const Eigen::Vector3d& f = log.forces[i];
//                 file << f.x() << "," << f.y() << "," << f.z() << ",";
//             }
//             else
//             {
//                 // Si no hi ha força, omplim amb zeros
//                 file << "0,0,0,";
//             }

//             // Torques
//             if (i < num_torques)
//             {
//                 const Eigen::VectorXd& tq = log.torques[i];
//                 for (int k = 0; k < tq.size(); ++k)
//                 {
//                     file << tq[k];
//                     if (k < tq.size() - 1) file << ",";
//                 }
//             }

//             file << "\n";
//         }
//     }

//     file.close();
//     std::cout << "CSV guardat correctament a: " << full_path << std::endl;
// }




void Grasp::saveAllLogsToCSV(const std::vector<IterationLog>& iteration_logs,
                             const std::string& full_path)
{
    std::ofstream file(full_path);
    if (!file.is_open())
    {
        std::cerr << "Error: no s'ha pogut obrir el fitxer CSV: " << full_path << std::endl;
        return;
    }

    // ---------------------------------------------------------
    // 1) Calcular el nombre màxim de torques trobats
    // ---------------------------------------------------------
    int max_torque_dim = 0;

    for (const auto& log : iteration_logs)
    {
        for (const auto& tq : log.torques)
        {
            if (tq.size() > max_torque_dim)
                max_torque_dim = tq.size();
        }
    }

    // ---------------------------------------------------------
    // 2) Escriure capçalera
    // ---------------------------------------------------------
    file << "log_index,force_index,fx,fy,fz";

    for (int i = 0; i < max_torque_dim; ++i)
        file << ",torque_" << i;

    file << "\n";

    // ---------------------------------------------------------
    // 3) Escriure dades
    // ---------------------------------------------------------
    for (size_t log_i = 0; log_i < iteration_logs.size(); ++log_i)
    {
        const IterationLog& log = iteration_logs[log_i];

        size_t num_forces = log.forces.size();
        size_t num_torques = log.torques.size();
        size_t max_entries = std::max(num_forces, num_torques);

        for (size_t i = 0; i < max_entries; ++i)
        {
            file << log_i << "," << i << ",";

            // Forces
            if (i < num_forces)
            {
                const Eigen::Vector3d& f = log.forces[i];
                file << f.x() << "," << f.y() << "," << f.z();
            }
            else
            {
                file << "0,0,0";
            }

            // Torques
            if (i < num_torques)
            {
                const Eigen::VectorXd& tq = log.torques[i];
                for (int k = 0; k < max_torque_dim; ++k)
                {
                    file << ",";
                    if (k < tq.size())
                        file << tq[k];
                    else
                        file << "0";  // Omplim amb zeros si falten dimensions
                }
            }
            else
            {
                // No hi ha torques → omplir amb zeros
                for (int k = 0; k < max_torque_dim; ++k)
                    file << ",0";
            }

            file << "\n";
        }
    }

    file.close();
    std::cout << "CSV guardat correctament a: " << full_path << std::endl;
}
