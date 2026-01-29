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

/*! \brief  Compute the pseudoinversa of a matrix through SVD
*   \param[in] mat Matrix input
*   \param[in] tolerance Tolerance
*   \return Pseudoinverse matrix
*/
Eigen::MatrixXd Grasp::pseudoInverse(const Eigen::MatrixXd &mat,  double tolerance) const {
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(mat, Eigen::ComputeThinU | Eigen::ComputeThinV);
  double tol = tolerance * std::max(mat.cols(), mat.rows()) * svd.singularValues().array().abs()(0);
  Eigen::MatrixXd singularValuesInv = svd.singularValues();
  for (long i = 0; i < singularValuesInv.size(); ++i) {
    if (singularValuesInv(i) > tol)
      singularValuesInv(i) = 1.0 / singularValuesInv(i);
    else
      singularValuesInv(i) = 0;
  }
  return svd.matrixV() * singularValuesInv.asDiagonal() *  svd.matrixU().transpose();
}


/* Related to grasp matrices*/


/*! \brief  Calculates the Grasp Matrix of all contact points.
*   \return Grasp Matrix of all the contact point (size 6, 3 * num_contact_points)
*/
Eigen::MatrixXd Grasp::computeGraspMatrix() const{
  Eigen::MatrixXd grasp_matrix_all(6,3*num_contact_points);
  for (unsigned int i = 0; i < num_contact_points; i++) {
    Eigen::MatrixXd grasp_matrix = computeGraspMatrix(positions[i], rotations[i]);
      grasp_matrix_all.block(0, 3 * i, 6, 3) = grasp_matrix;
  }
  return grasp_matrix_all;
}

/*! \brief  Calculates the Grasp Matrix of all contact points.
*   \param[in] positions Vector with the positions [x,y,z] of the contact points with respect to the frame of the object.
*   \param[in] rotations Rotation matrices of the contact points with respect to the frame of the object.
*   \return Grasp Matrix of all the contact point (size 6, 3 * num_contact_points)
*/
Eigen::MatrixXd Grasp::computeGraspMatrix(const std::vector<Eigen::Vector3d> & positions, std::vector<Eigen::Matrix3d> & rotations) const{
  Eigen::MatrixXd grasp_matrix_all(6,3*num_contact_points);
  for (unsigned int i = 0; i < num_contact_points; i++) {
    Eigen::MatrixXd grasp_matrix = computeGraspMatrix(positions[i], rotations[i]);
      grasp_matrix_all.block(0, 3 * i, 6, 3) = grasp_matrix;
  }
  return grasp_matrix_all;
}

/*! \brief  Calculates the Grasp Matrix of a contact point.
*   \param[in] position Position [x,y,z] of the contact point with respect to the frame of the object of the object .
*   \param[in] rotation_matrix Rotation matrix of the contact point with respect to the frame of the object of the object.
*   \return Grasp Matrix of the contact point (size 6, 4)
*/
Eigen::MatrixXd Grasp::computeGraspMatrix(const Eigen::Vector3d& position, const Eigen::Matrix3d& rotation_matrix)  const{
  // o_R_i: Rotation matrix of i with respect to o.
  //Grasp matrix = G * mat_g = [o_R_i 0; ^p*o_R_i o_R_i]* mat_g
  Eigen::Matrix3d p_skew_symmetric;
  Eigen::MatrixXd mat_g(6, 4);
  Eigen::MatrixXd G(6, 6);
  Eigen::MatrixXd grasp_matrix(6,4);

  p_skew_symmetric << 0, -position.z(), position.y(),
                      position.z(), 0, -position.x(),
                      -position.y(), position.x(), 0;

  mat_g << 1, 0, 0, 0,
          0, 1, 0, 0,
          0, 0, 1, 0,
          0, 0, 0, 0,
          0, 0, 0, 0,
          0, 0, 0, 1;

  G.block<3, 3>(0, 0) = rotation_matrix;                       // Bloc superior esquerre
  G.block<3, 3>(0, 3) = Eigen::Matrix3d::Zero();               // Bloc superior dret
  G.block<3, 3>(3, 0) = p_skew_symmetric * rotation_matrix;   // Bloc inferior esquerre
  G.block<3, 3>(3, 3) = rotation_matrix;                      // Bloc inferior dret

  grasp_matrix = G * mat_g;

  return grasp_matrix.leftCols(3);;
}



bool Grasp::checkTorquesInRange(const std::vector<Eigen::VectorXd>& taus){
    for (size_t i = 0; i < taus.size(); ++i) {
        const auto& vec = taus[i];
        for (int j = 0; j < vec.size(); ++j) {
            double tau = vec[j];
            if (tau < tau_min || tau > tau_max) {
                // throw std::runtime_error( "Torque out of range tau[" + std::to_string(i) + "][" + std::to_string(j) + "]: " + std::to_string(tau) + " not within range [" + std::to_string(tau_min) + ", " + std::to_string(tau_max) + "]");
                return false;
            }
        }
    }
    return true;
}

bool Grasp::checkTorquesInRange(const Eigen::VectorXd& taus){
  for (int j = 0; j < taus.size(); ++j) {
      double tau = taus[j];
      if (tau < tau_min || tau > tau_max) {
          // throw std::runtime_error( "Torque out of range tau[" + std::to_string(i) + "][" + std::to_string(j) + "]: " + std::to_string(tau) + " not within range [" + std::to_string(tau_min) + ", " + std::to_string(tau_max) + "]");
          return false;
      }
  }
  return true;
}



Eigen::Matrix3d Grasp::skew(const Eigen::Vector3d& p) {
    Eigen::Matrix3d S;
    S <<     0, -p.z(),  p.y(),
          p.z(),     0, -p.x(),
         -p.y(),  p.x(),     0;
    return S;
}

Eigen::MatrixXd Grasp::adjointFromTransform(const Eigen::MatrixXd& T) {
    Eigen::Matrix3d R = T.block<3,3>(0,0);
    Eigen::Vector3d p = T.block<3,1>(0,3);

    // Eigen::MatrixXd Ad;
    Eigen::Matrix<double, 6, 6> Ad;
    Ad.setZero();
    Ad.block<3,3>(0,0) = R;
    Ad.block<3,3>(3,3) = R;
    Ad.block<3,3>(3,0) = skew(p) * R;
    return Ad;
}

std::vector<Eigen::MatrixXd> Grasp::computeAdjoints(const std::vector<Eigen::MatrixXd>& transforms)
{
    std::vector<Eigen::MatrixXd> adjoints;
    adjoints.reserve(transforms.size());
    for (const auto& T : transforms) {
      std::cout << T << std::endl << std::endl;
        adjoints.push_back(adjointFromTransform(T));
    }
    return adjoints;
}
