#ifndef GRASP_H
#define GRASP_H

#include <Eigen/Dense>
#include <vector>
#include "yaml-cpp/yaml.h"
#include <iostream>

enum NormType { L1, L2, LINFINITY };  // Tipus de norma a optimitzar (L1, L2, Linf)
std::ostream& operator<<(std::ostream& os, NormType n);
    
class Grasp {
    public:

        Grasp(unsigned int num_contact_points,
            unsigned int num_joints_per_finger,
            double min_torque,
            double max_torque,
            const std::vector<Eigen::MatrixXd>& base_hand_T_contact_point,
            const Eigen::MatrixXd& base_hand_T_object,
            const std::vector<Eigen::MatrixXd>& jacobians,
            const std::vector<Eigen::VectorXd>& initial_torques,
            double static_friction_coefficient,
            double object_mass,
            std::string filename = "default");

        Grasp(unsigned int num_contact_points,
            unsigned int num_joints_per_finger,
            const Eigen::MatrixXd& base_hand_T_object,
            double static_friction_coefficient,
            double object_mass,
            std::string filename);

        Grasp(std::string filename);

        Grasp();

        virtual ~Grasp();

        // Set up inputs
        void setUp(unsigned int num_contact_points_,
            unsigned int num_joints_per_finger_,
            double min_torque_,
            double max_torque_,
            const std::vector<Eigen::MatrixXd>& base_hand_T_contact_point_,
            const Eigen::MatrixXd& base_hand_T_object_,
            const std::vector<Eigen::MatrixXd>& jacobians_,
            const std::vector<Eigen::VectorXd>& initial_torques_,
            double static_friction_coefficient_,
            double object_mass_);

        void setUp();

        
        bool calculateSolutions(const double tau_step = 0.05); /**< Finds all torque combinations that fulfill the constraints  */
        bool calculateValid(const std::vector<std::vector<double>> &torques);   /**< Checks wether a set of torques configuration guarantees an stable grasp */
    
        std::pair<std::vector<double>, double> optimize(unsigned int selector = 0); /**< Returns the most optimal torque depending on the objective function chosen  */

        /* NEW TEST*/
        NormType normType;
    void optimizeTorques(const Eigen::VectorXd &initialWrenches,   const Eigen::VectorXd &initialTorques,   NormType normType = L2,  bool verbose = false);


    void optimizationAlgorithm(NormType normType = L2, bool verbose = true);
    void optimizationAlgorithm(const  std::vector<Eigen::VectorXd> &init_torques , NormType normType = L2, bool verbose = true);
    private:
        static constexpr double g = -9.80665; /**< Gravity vector [m/s²]*/

        unsigned int num_contact_points;        /**<  Number of contact points involved in the grasping, one contact point per finger is considered */
        unsigned int num_joints_per_finger;     /**<  Number of joints per finger */
        double tau_min;                         /**<  Minimum torque for all the joints of all the fingers, assuming all joints have the same minimum torque */
        double tau_max;                         /**<  Maximum torque for all the joints of all the fingers, assuming all joints have the same maximum torque */
        double mu;                              /**<  Static Friction Coefficient */
        double object_mass;                     /**<  Object mass */
        double f_obj_initial;
        double f_obj_prev;                      /**<  Objective funciton value previous*/
        double f_obj_curr;                      /**<  Objective funciton value current*/
        // Positions, orientations and transformation matrices
        std::vector<Eigen::Vector3d> positions;                   /**<  Contact points positions wrt cog of the object*/
        std::vector<Eigen::Matrix3d> rotations;                   /**<  Rotation matrices for each contact point. From the contact point to the cog of the object*/
        std::vector<Eigen::Matrix3d> cpi_R_bh;                    /**<  Rotation matrices for each contact point. From the contact point to the base of the finger*/
        std::vector<Eigen::MatrixXd> base_hand_T_contact_point;   /**< Transformation matrices for each contact point. From the base hand to the contact point*/
        std::vector<Eigen::MatrixXd> contact_point_T_base_hand;
        std::vector<Eigen::MatrixXd> adjoint_contact_point_T_base_hand;
        Eigen::MatrixXd base_hand_T_object;                       /**< Transformation matrices for the object. From the base hand to the contact point*/

        // Jacobians
        std::vector<Eigen::MatrixXd> jacobians;                   /**< Jacobian matrices for each finger*/
        std::vector<Eigen::MatrixXd> jacobian_tras_pseudoinv;     /**< The pseudoinverse of the transposed Jacobian for each finger*/

        // Grasp matrices
        Eigen::VectorXd G0_W;                   /**< Grasp matrix of the object times [0,0,-w,0,0,0] */
        Eigen::MatrixXd G;                      /**< Grasp matrix of all the contact points*/

        std::vector<Eigen::Vector3d> friction_force_direction_all;  /**< Friction force director vectors for all contact points */


        std::vector<Eigen::VectorXd> initial_torques; /**< Initial set of torques (divided by fingers) */
        std::vector<std::vector<double>> torque_solutions; /**< All the set of torques that guarantee an stable grasp*/

        // Related to yaml files location:
        std::string directory_conf_folder;        /**<  String containing the absolute path to the conf folder */
        std::string file_name;                    /**<  String containing the yaml file name. Will be used for both reading the configuration file and writting the results */
        std::string directory_configuration_file; /**<  String containing the absolute path to the configuration file. */

        /* Methods */
        // Related to jacobian and grasping matrices
        Eigen::MatrixXd pseudoInverse(const Eigen::MatrixXd &mat, double tolerance = 1e-6) const;  /**<  Compute the pseudoinverse of a matrix through SVD */
        Eigen::MatrixXd computeGraspMatrix() const; /**<  Compute the grasp matrix including all contact points */
        Eigen::MatrixXd computeGraspMatrix(const std::vector<Eigen::Vector3d> & positions, std::vector<Eigen::Matrix3d> & rotations) const; /**<  Compute the grasp matrix including all contact points */
        Eigen::MatrixXd computeGraspMatrix(const Eigen::Vector3d &position, const Eigen::Matrix3d &rotation_matrix) const; /**< Computes the Grasp Matrix of a contact point. */

        // Related to friction force direction
        Eigen::Vector3d computeRelativeMotion() const;                          /**< Computes the relative motion of the object */
        std::vector<Eigen::Vector3d> computeFrictionForcesDirection() const;    /**< Computes the friction force direction of each contact point */

        // Related to reading and writting yaml files:
        void getConfDirectory(std::string yaml_conf_file, std::string folder_name = "grasp_configuration"); /**< Obtain the directory of the /conf folder  */
        bool readConfigurationFile(const std::string &filename); /**< Read the grasp configuration YAML file and store its values*/
        void saveToYAML() const;

        // print variables
        void printVariables() const;

        
        // Related to torques
        void calculateWrenches(const std::vector<Eigen::VectorXd> &taus, std::vector<Eigen::VectorXd> &wrenches); /**< Calculate the wrenches given a set of torques using the jacobian pseudoinverse */
        bool checkTorquesInRange(const std::vector<Eigen::VectorXd>& taus); /** Check that the torques are within range [tau_min, tau_max] */



        struct IterationLog
        {
            std::vector<Eigen::Vector3d> forces;   // per dit
            std::vector<Eigen::VectorXd> torques;  // per dit
        };
        std::vector<IterationLog> log_forces_torques_block1;
        
        
        struct force_torque_finger_i
        {
            Eigen::Vector3d forces;   // per dit
            Eigen::VectorXd torques;  // per dit
        };
        std::vector<force_torque_finger_i> forces_torques_hand;



        Eigen::Matrix3d skew(const Eigen::Vector3d& p);
        Eigen::MatrixXd adjointFromTransform(const Eigen::MatrixXd& T);
        std::vector<Eigen::MatrixXd> computeAdjoints(const std::vector<Eigen::MatrixXd>& transforms);
bool block1(std::vector<Eigen::Vector3d>& forces, std::vector<IterationLog>& log, int max_iters = 100,  double step_scale = 0.9);
bool block1(std::vector<Eigen::Vector3d>& forces, std::vector<force_torque_finger_i>& log, int max_iters = 100,  double step_scale = 0.9);
bool block2(const std::vector<force_torque_finger_i> &forces_torques_hand);
        std::vector<Eigen::VectorXd> computeTorques(const std::vector<Eigen::Vector3d>& forces);
        bool checkTorquesInRange(const Eigen::VectorXd& taus);
        Eigen::VectorXd computeTorques(const Eigen::Vector3d& forces, int index_finger);
        bool projectForceToCone(Eigen::Vector3d& f, double step_scale);
        
        void saveAllLogsToCSV( const std::vector<IterationLog>& iteration_logs,  const std::string& full_path);

        static Eigen::VectorXd computeTorquesFromWrench(const std::vector<Eigen::MatrixXd>& jacobians, const Eigen::VectorXd& wrench);
        static bool isValidWrench(const Eigen::VectorXd &wrench);
        static bool isValidTorque(const Eigen::VectorXd &torques, double tau_min, double tau_max);
        double computeCost(const std::vector<Eigen::VectorXd> &tau, NormType normType);


};

#endif
