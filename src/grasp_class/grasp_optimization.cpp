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

#include <cmath>
#include <iostream>
#include <random>
#include <limits>
#include <thread>
#include <mutex>
/* Related to the optimization process */

/*! \brief  Checks wether a set of torques configuration guarantees an stable grasp
*   \param[in] torques Set of torques to be tested
*   \return
*/
// bool calculateValid(const std::vector<std::vector<double>> &torques, const std::vector<Eigen::Matrix3d> &cpi_R_bh, const std::vector<MatrixXd> &jacobians, const double &mu, const double &object_mass, Eigen::MatrixXd& grasp_matrix, std::vector<Eigen::Vector3d> friction_force_direction_all)
bool Grasp::calculateValid(const std::vector<std::vector<double>> &torques)
{

  auto inici = std::chrono::high_resolution_clock::now();


    std::vector<Eigen::Vector3d> forces_active; // fx1,fy1,fz1, fx2, fy2, fz2 ....
    size_t num_contact_points = cpi_R_bh.size();
    size_t num_joints = torques.size();
    double w = object_mass * g;


    for (size_t i = 0; i < num_contact_points; ++i) {
      // Each column contains the torques of a finger
      Eigen::VectorXd tau_i(num_joints);
      for (size_t j = 0; j < num_joints; ++j) {
        tau_i(j) = torques[j][i];
      }

      Eigen::VectorXd forces_moments_wrt_base_hand = jacobian_tras_pseudoinv[i] * tau_i;
      Eigen::Vector3d forces_wrt_base_hand = forces_moments_wrt_base_hand.head(3);

      // Compute active forces wrt contact points
      Eigen::Vector3d f = cpi_R_bh[i] * forces_wrt_base_hand;
      forces_active.push_back(f);

    }

    // TODO comentar print
    std::cout << "-----------------------------------------------------------------------------------------------------------------" << std::endl;
    // std::cout << "Torques: ";
    for (size_t i = 0; i < num_contact_points; ++i) {
        // Each column contains the torques of a finger
        Eigen::VectorXd tau_i(num_joints);
        std::cout << "Torques " << i << ": ";
        for (size_t j = 0; j < num_joints; ++j) {
            tau_i(j) = torques[j][i];
            std::cout <<  torques[j][i] << ", ";
        }
      std::cout << std::endl;
    }
    std::cout << std::endl;
    for (size_t i = 0; i < num_contact_points; ++i) {
        // Each column contains the torques of a finger
        Eigen::VectorXd tau_i(num_joints);
        for (size_t j = 0; j < num_joints; ++j) {
            tau_i(j) = torques[j][i];
        }

        Eigen::VectorXd forces_moments_wrt_base_hand = jacobian_tras_pseudoinv[i] * tau_i;
        Eigen::Vector3d forces_wrt_base_hand = forces_moments_wrt_base_hand.head(3);
        std::cout << "forces_actives wrt base " << i << ": \n"<< forces_wrt_base_hand << std::endl;


    }
    std::cout << std::endl;
    for (size_t i = 0; i < num_contact_points; ++i) {
        // Each column contains the torques of a finger
        Eigen::VectorXd tau_i(num_joints);
        for (size_t j = 0; j < num_joints; ++j) {
            tau_i(j) = torques[j][i];
        }
        Eigen::VectorXd forces_moments_wrt_base_hand = jacobian_tras_pseudoinv[i] * tau_i;
        Eigen::Vector3d forces_wrt_base_hand = forces_moments_wrt_base_hand.head(3);
  
        // Compute active forces wrt contact points
        Eigen::Vector3d f = cpi_R_bh[i] * forces_wrt_base_hand;
        std::cout << "forces_actives wrt cp " << i << ": \n"<< f << std::endl;
    }
    // FI TODO comentar print


    // Calculate alphas
    // a1 = sqrt((f1(0)*f1(0) + f1(1)*f1(1)) / (mu*mu * f1(2)*f1(2)));
    for (size_t i = 0; i < num_contact_points; ++i) {
        if(forces_active[i](2)<=1e-6){
            std::cout << "false: Fz"<<i<<" <0" << std::endl;
            auto fi = std::chrono::high_resolution_clock::now();
            std::chrono::duration<double, std::micro> durada = fi - inici;
          
            // std::cout << "Temps d'execució 0.1: " << durada.count() << " ms" << std::endl;
            std::cout << "Exit 1" << std::endl;
            return false;
        }
        double alpha_i = sqrt((forces_active[i](0)*forces_active[i](0)+forces_active[i](1)*forces_active[i](0))/(mu*mu*forces_active[i](2)*forces_active[i](2)));
        // std::cout << "alpha"<<i <<": " << alpha_i << std::endl;
        if(alpha_i>1){
            // std::cout << "false: a"<<i<<" >1" << std::endl;
            auto fi = std::chrono::high_resolution_clock::now();
            std::chrono::duration<double, std::micro> durada = fi - inici;
          
            // std::cout << "Temps d'execució 0.2: " << durada.count() << " ms" << std::endl;
            std::cout << "Exit 2" << std::endl;
            return false;
        }

    }

    // Check that equilibrium constraints and ff equations are accomplished
    Eigen::MatrixXd constants_beta_mat(6,num_contact_points);
    Eigen::VectorXd forces_vector(3 * num_contact_points);

    for (size_t i = 0; i < num_contact_points; ++i) {
        forces_vector.segment<3>(3 * i) = forces_active[i];
    }
    // std::cout << "grasp_matrix: "<<grasp_matrix << std::endl;
    // std::cout << "forces_vector: "<<forces_vector << std::endl;
    Eigen::VectorXd constants_vect = G * forces_vector;
    constants_vect += Eigen::VectorXd((Eigen::VectorXd(6) << 0, 0, w, 0, 0, 0).finished());
    // std::cout << "constants_vect: "<<constants_vect << std::endl;

    for (int i = 0; i < num_contact_points; i++) {
        for (int j = 0; j < 6; j++) {
        constants_beta_mat(j,i) = G(j,3*i) * mu * forces_active[i](2) * friction_force_direction_all[i](0) + G(j,3*i+1) * mu * forces_active[i](2)*friction_force_direction_all[i](1);
        }
    }

    // std::cout << "constants_beta_mat: "<<constants_beta_mat << std::endl;


    // Calcular num de eqs independents
    Eigen::FullPivLU<Eigen::MatrixXd> lu_decomp(constants_beta_mat);
    int rank = lu_decomp.rank();
    double tolerance = 1e-6;
    Eigen::VectorXd X;

    // Calcular betas
    // std::cout << "rank: "<<rank << std::endl;

    // eqs indepe q incognites
    if (rank == num_contact_points) {
        X = constants_beta_mat.colPivHouseholderQr().solve(constants_vect);
    std::cout << "BETAS: "<<X << std::endl;

        double error = (constants_beta_mat * X - constants_vect).norm();


        if (error < tolerance) {
            bool betas_interval = true;
            for (int i = 0; i < X.size(); ++i) {
                if  (X(i) > -tolerance|| X(i) < -1.0 -tolerance) {
                    betas_interval = false;
                    break;
                }
            }
            // std::cout << "RESULT: "<<betas_interval << std::endl;
            if(betas_interval){
              
              std::cout << "Solució torques: ";
              for (size_t i = 0; i < num_contact_points; ++i) {
                  for (size_t j = 0; j < num_joints; ++j) {
                      std::cout <<  torques[j][i] << ", ";
                  }
              }

            }
            auto fi = std::chrono::high_resolution_clock::now();
            std::chrono::duration<double, std::micro> durada = fi - inici;
          
            // std::cout << "Temps d'execució 1: " << durada.count() << " ms" << std::endl;

            std::cout << "Exit 3" << std::endl;
            return betas_interval;
        } else {
          auto fi = std::chrono::high_resolution_clock::now();
          std::chrono::duration<double, std::micro> durada = fi - inici;
        
          // std::cout << "Temps d'execució 2: " << durada.count() << " ms" << std::endl;
          std::cout << "Exit 4" << std::endl;

            return false;
        }
    } else {
        // Sol de mínims quadrats.
        // TODO fer que iteri amb els punts no coneguts blablabla
        X = constants_beta_mat.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(constants_vect);
        // std::cout << "BETAS: "<<X << std::endl;
        double error = (constants_beta_mat * X - constants_vect).norm();
        if (error < tolerance) {
            bool betas_interval = true;
            for (int i = 0; i < X.size(); ++i) {
                if (X(i) > -tolerance|| X(i) < -1.0 -tolerance) {
                    betas_interval = false;
                    break;
                }
            }
            if(!betas_interval){
                std::cout << "Eppppppppp tinc rang: "<< rank << " i incognites: " << num_contact_points << "No he trobat solucio amb el metode dels minims quadrats que compleixi que totes les betes estiguin entre 0 i q (queda per implementar quan prova numerus a lo loko)" << std::endl;
            }
          // std::cout << "RESULT: "<<betas_interval << std::endl;
          auto fi = std::chrono::high_resolution_clock::now();
          std::chrono::duration<double, std::micro> durada = fi - inici;
        
          // std::cout << "Temps d'execució 3: " << durada.count() << " ms" << std::endl;
          std::cout << "Exit 5" << std::endl;

            return betas_interval;
        } else {
          auto fi = std::chrono::high_resolution_clock::now();
          std::chrono::duration<double, std::micro> durada = fi - inici;
          std::cout << "Exit 6" << std::endl;
        
          // std::cout << "Temps d'execució 4: " << durada.count() << " ms" << std::endl;
            return false;
        }
    }


    return true;
}





/*! \brief  Finds all torque combinations that fulfill the constraints
*   \param[in] tau_step  Torque step to discretize the torques
*   \return true if 1 or more solutions has been found, false otherwise
*/
bool Grasp::calculateSolutions(const double tau_step){

  torque_solutions.clear();

  // PAS 1: Define all possible tau combinations
  std::vector<double> tau_values;
  for (double val = tau_min; val <= tau_max; val += tau_step) {
      tau_values.push_back(val);
  }

  int total_elements = num_joints_per_finger * num_contact_points;
  size_t num_combinations = std::pow(tau_values.size(), total_elements);


  #pragma omp parallel for
  for (size_t i = 0; i < num_combinations; ++i) {
      size_t idx = i;
      std::vector<std::vector<double>> torques_mat(num_joints_per_finger, std::vector<double>(num_contact_points, 0.0));

      for (int row = 0; row < num_joints_per_finger; ++row) {
          for (int col = 0; col < num_contact_points; ++col) {
              size_t value_index = idx % tau_values.size();
              torques_mat[row][col] = tau_values[value_index];
              idx /= tau_values.size();
          }
      }

      // PAS 2: Calculate if this combination is valid, if so store taus and objective function
      if (calculateValid(torques_mat)) {
        // std::cout << "cv: torques: ";
        #pragma omp critical
        {
          std::vector<double> torques_result;
          double f_obj = 0.0;

          // std::cout << "Torques: ";
          for (size_t i = 0; i < num_contact_points; ++i) {
            for (size_t j = 0; j < num_joints_per_finger; ++j) {
              torques_result.push_back(torques_mat[j][i]);
            }
          }
          torque_solutions.push_back(torques_result);
        }
      }
  }

  // PAS 3: Imprimir resultats
  if (torque_solutions.empty()) {
    std::cout << "Optimització fallida. Cap solució compleix amb les constraints" << std::endl;
    return false; // Cap solucio
  }
  std::cout << "Resultats trobats:" << std::endl;
  for (const auto &fila : torque_solutions) {
    for (const auto &valor : fila) {
      std::cout << valor << ", ";
    }
    std::cout << std::endl;
  }
  saveToYAML();
  return true;

}


/*! \brief  Finds the most optimal solution from the set of torque_solutions found
*   \param[in] selector  To choose what is the objective function
*   \return Vector containing the optimal torques and the objective function result
*/
std::pair<std::vector<double>, double> Grasp::optimize(unsigned int selector) {
    using Vec = std::vector<double>;
    std::function<double(const Vec&)> calc_obj;
    std::function<double(double)> post_proc;
    std::string obj_name;

    // Depending on the selector the name of the objective funciton is stored and also a function to compute the values
    switch (selector) {
        case 0:
            obj_name = "L1 norm (sum of |torques|)";
            calc_obj = [](auto const& sol) {
                double s = 0;
                for (double v : sol) {
                  s += std::abs(v);
                }
                return s;
            };
            post_proc = [](double v) { return v; };
            break;

        case 1:
            obj_name = "L2 norm (Euclidean)";
            // compute sum of squares; we'll sqrt only at the end
            calc_obj = [](auto const& sol) {
                double s2 = 0;
                for (double v : sol) {
                  s2 += v * v;
                }
                return s2;
            };
            post_proc = [](double s2) { return std::sqrt(s2); };
            break;

        case 2:
            obj_name = "L∞ norm (max |torque|)";
            calc_obj = [](auto const& sol) {
                double m = 0;
                for (double v : sol) {
                    double a = std::abs(v);
                    if (a > m) m = a;
                }
                return m;
            };
            post_proc = [](double v) { return v; };
            break;

        case 3:
            obj_name = "Sum of squares (L2 squared)";
            calc_obj = [](auto const& sol) {
                double s2 = 0;
                for (double v : sol) s2 += v * v;
                return s2;
            };
            post_proc = [](double v) { return v; };
            break;

        default:
            std::cerr << "Invalid selector for optimize(): " << selector << "\n";
            return {{}, 0.0};
    }

    // 2) Loop iterating the torque_solutions to compute the most optimal one depending on the objective function
    Vec best_sol;
    double best_raw = 0.0;
    bool first = true;

    for (auto const& sol : torque_solutions) {
        double raw = calc_obj(sol);
        if (first || raw < best_raw) {
            best_raw = raw;
            best_sol = sol;
            first = false;
        }
    }

    // 3) Final processing
    double best_obj = post_proc(best_raw);

    // 4) Print
    std::cout << "Objective type: " << obj_name << "\n";
    std::cout << "Optimal Torques: ";
    for (double v : best_sol) std::cout << v << "\t";
    std::cout << "\nObjective value: " << best_obj << "\n";

    return { best_sol, best_obj };
}



/* Principi del fi de l'enigma */

void Grasp::optimizationAlgorithm(NormType normType, bool verbose){
    optimizationAlgorithm(initial_torques, normType, verbose);
}

void Grasp::optimizationAlgorithm(const  std::vector<Eigen::VectorXd> &init_torques , NormType normType, bool verbose){
    std::vector<Eigen::VectorXd> initial_wrenches;
    std::vector<Eigen::Vector3d> initial_forces;
    double f_obj_prev;
    std::cout << std::endl << std::endl << "---------------- OPTIMIZATION PROCESS -----------------------:" << std::endl<< std::endl;
    calculateWrenches(init_torques, initial_wrenches);
    initial_forces.resize(initial_wrenches.size()); 
    for (std::size_t i = 0; i < initial_wrenches.size(); ++i) { 
        initial_forces[i] = initial_wrenches[i].head<3>(); 
    }
    f_obj_prev = computeCost(init_torques, normType);
    if(verbose){
        std::cout << "Initial Torques:" << std::endl;
        for (size_t i = 0; i < init_torques.size(); ++i) {
            std::cout << "Finger " << i << ": " << init_torques[i].transpose() << std::endl;
        }    
        // std::cout << "Initial Wrenches (Aprox using Jacobian pseudoinverse):" << std::endl;
        // for (size_t i = 0; i < initial_wrenches.size(); ++i) {
        //     std::cout << "Finger " << i << ":\n" << initial_wrenches[i].transpose() << std::endl;
        // }
        std::cout << "The desired optimization function is: " << normType << " and the initial cost is " << f_obj_prev << std::endl;
        std::cout << "Initial Wrenches (Aprox using Jacobian pseudoinverse):\n";
        // Separator helper 
        auto sep = []() {
            std::cout << std::string(80, '-') << "\n";
        };
        sep();
        // Header
        std::cout << std::left  << std::setw(8)  << "Finger" << std::setw(12) << "fx" << std::setw(12) << "fy" << std::setw(12) << "fz" << std::setw(12) << "mx" << std::setw(12) << "my" << std::setw(12) << "mz" << "\n";
        sep();
        // Rows
        for (size_t i = 0; i < initial_wrenches.size(); ++i) {
            const auto& w = initial_wrenches[i];
            std::cout << std::left
                    << std::setw(8)  << i
                    << std::setw(12) << w(0)
                    << std::setw(12) << w(1)
                    << std::setw(12) << w(2)
                    << std::setw(12) << w(3)
                    << std::setw(12) << w(4)
                    << std::setw(12) << w(5)
                    << "\n";
        }
        sep();

        std::cout << "Initial Forces:" << std::endl;
        for (size_t i = 0; i < initial_forces.size(); ++i) {
            std::cout << "Finger " << i << ": " << initial_forces[i].transpose() << std::endl;
        }    
    }

    // /* Save all iterations block 1 to csv*/
    // std::cout << "--- BLOCK 1 ---" << std::endl;
    // block1(initial_forces, log_forces_torques_block1);
    // std::cout << "--- SAVE LOG ---" << std::endl;
    // std::string full_path = directory_conf_folder + "/" + file_name;
    // std::cout << full_path << std::endl;
    // saveAllLogsToCSV(log_forces_torques_block1, full_path);





    unsigned int n = num_contact_points;
    int max_iters = 50;
    double step_scale = 0.1;
    // 1. Generar forces inicials com a aproximació (per exemple, força Z = 1.0 i X,Y = 0)
    std::vector<Eigen::Vector3d> current_forces(n, Eigen::Vector3d::Zero());

    // 2. Aplicar block1 per garantir torques vàlids
    std::cout << "--- BLOCK 1 ---" << std::endl;
    block1(initial_forces, forces_torques_hand);

    // Actualitzar forces resultants del block1
    for (unsigned i = 0; i < n; ++i) {
        current_forces[i] = forces_torques_hand[i].forces;
    }

    std::cout << "------" << std::endl;
    // 3. Avaluar amb block2 i cost inicial
    double bestCost = f_obj_prev;
    std::vector<Eigen::VectorXd> best_torques;
    // if (block2(forces_torques_hand)) {
    //     // Obtenir vector de torques per cada dit
    //     std::vector<Eigen::VectorXd> torques_list;
    //     for (const auto &ft : forces_torques_hand) {
    //         torques_list.push_back(ft.torques);
    //     }
    //     double cost = computeCost(torques_list, normType);
    //     bestCost = cost;
    //     best_torques = torques_list;
    //     if (verbose) {
    //         std::cout << "Cost inicial: " << bestCost << std::endl;
    //     }
    // }

    // 4. Muntar RRT per explorar altres configuracions
    std::vector<std::vector<Eigen::Vector3d>> tree_forces;
    tree_forces.push_back(current_forces);

    int N_iter = 1000;
    for (int iter = 0; iter < N_iter; ++iter) {
        // 4.1 Mostrejar punt aleatori (dins d'alguna regió viable)
        std::vector<Eigen::Vector3d> rand_forces(n);
        for (unsigned i = 0; i < n; ++i) {
            // Exemple: components X,Y aleatòries dins [-mu*Fz, mu*Fz], Z fixa
            double Fz = current_forces[i].z();
            double maxF = mu * Fz;
            double rx = ((double)rand()/RAND_MAX - 0.5) * 2 * maxF;
            double ry = ((double)rand()/RAND_MAX - 0.5) * 2 * maxF;
            rand_forces[i] = Eigen::Vector3d(rx, ry, Fz); // Z = Fz per simetria (no canvia)
        }
        // 4.2 Trobar forces més properes en l'arbre
        int best_idx = 0;
        double best_dist = std::numeric_limits<double>::infinity();
        for (unsigned j = 0; j < tree_forces.size(); ++j) {
            // calcular distància euclidiana total entre tree_forces[j] i rand_forces
            double dist2 = 0;
            for (unsigned i = 0; i < n; ++i) {
                dist2 += (tree_forces[j][i] - rand_forces[i]).squaredNorm();
            }
            if (dist2 < best_dist) {
                best_dist = dist2;
                best_idx = j;
            }
        }
        // 4.3 Estendre un pas cap al punt aleatori des del node més proper
        std::vector<Eigen::Vector3d> new_forces(n);
        // Calcular direcció i normalitzar-la
        Eigen::VectorXd diff = Eigen::VectorXd::Zero(3*n);
        for (unsigned i = 0; i < n; ++i) {
            Eigen::Vector3d d = rand_forces[i] - tree_forces[best_idx][i];
            diff.segment<3>(3*i) = d;
        }
        double length = diff.norm();
        if (length < 1e-6) {
            continue; // punt gairebé igual, saltem
        }
        Eigen::VectorXd step = (step_scale / length) * diff;
        // Crear nou vector de forces sumant el pas
        Eigen::VectorXd flat_near(3*n), flat_new(3*n);
        for (unsigned i = 0; i < n; ++i) {
            flat_near.segment<3>(3*i) = tree_forces[best_idx][i];
        }
        flat_new = flat_near + step;
        for (unsigned i = 0; i < n; ++i) {
            new_forces[i] = flat_new.segment<3>(3*i);
            // Assegurem Fz positiu i tal com estava
            new_forces[i].z() = tree_forces[best_idx][i].z();
        }

        // 4.4 Aplicar block1 i block2 sobre la nova configuració
        std::vector<force_torque_finger_i> temp_log;
        // temp_log.reserve(n);
        // // Omplim estructura temporal perquè block1 pugui escriure
        // for (unsigned i = 0; i < n; ++i) {
        //     force_torque_finger_i ft;
        //     ft.forces = new_forces[i];
        //     ft.torques = Eigen::VectorXd::Zero(num_joints_per_finger);
        //     temp_log.push_back(ft);
        // }

        // Cridem block1 per ajustar torques v\u00e0lids
        block1(new_forces, temp_log);
        // Actualitzar new_forces segons block1
        for (unsigned i = 0; i < n; ++i) {
            new_forces[i] = temp_log[i].forces;
        }
        std::cout << "A" << std::endl;
        
        // Verificar equilibri i fricció
        if (block2(temp_log)) {
            std::cout << "B1" << std::endl;
            // Calcular cost
            std::vector<Eigen::VectorXd> torques_list;
            for (const auto &ft : temp_log) {
                torques_list.push_back(ft.torques);
            }
            double cost = computeCost(torques_list, normType);
            if (cost < bestCost) {
                bestCost = cost;
                best_torques = torques_list;
                if (verbose) {
                    std::cout << "Nova millor solucio (iter=" << iter << "): cost=" 
                              << bestCost << std::endl;
                }
            }
        }
        std::cout << "B2" << std::endl;
        // 4.5 Afegir node a l'arbre
        tree_forces.push_back(new_forces);
    }
    std::vector<Eigen::VectorXd> optimized_torques;
    // 5. (Opcional) Usar millor solucio trobada
    if (best_torques.size() > 0) {
        // per exemple, guardar els torques òptims en alguna variable de classe
         optimized_torques = best_torques;
    }






    
}




































bool Grasp::block1(std::vector<Eigen::Vector3d>& forces, std::vector<IterationLog>& log, int max_iters,  double step_scale){
    int iter_fz = 0;
    int sols = 0;
    int max_iter_fz = max_iters;
    std::vector<Eigen::Vector3d> log_forces;   // per dit
    std::vector<Eigen::VectorXd> log_torques;  // per dit
    Eigen::VectorXd taus = Eigen::VectorXd::Zero(num_joints_per_finger);
    // for (int iter = 0; iter < max_iters; ++iter)
    // {
        // 1. Projectar forces per complir inequació
        for (int i = 0; i < num_contact_points; ++i){
            log_forces.clear();
            log_torques.clear();
            // std::cout << "Finger " << i << std::endl;
            for (int iter_f = 0; iter_f < max_iters; ++iter_f){
                log_forces.push_back(forces[i]);
                log_torques.push_back(taus);
                // std::cout << "Test " << iter_f << std::endl;
                if(projectForceToCone(forces[i], step_scale)){
                    log_torques.pop_back();
                    iter_f = max_iters;   
                }
            }
            // std::cout << "Solution f" << std::endl;
            if(projectForceToCone(forces[i], step_scale)){
                // 2. Calcular torques
                taus = computeTorques(forces[i], i);
                log_torques.push_back(taus);
                
                // 4. Comprovar límits de torque
                if (checkTorquesInRange(taus)){
                    // std::cout << "Solution f i tau" << std::endl;
                    sols += 1;
                    // 3. Guardar log
                    log.push_back({log_forces, log_torques});
                    iter_fz = 0;
                }
                else{
                    // Calcular noves forces
                    forces[i].z() *= step_scale;
                    iter_fz += 1;
                    i -= 1;
                    if(iter_fz >= max_iter_fz){
                        std::cout << "Finger " << i << "Unsolvable" << std::endl;
                        log.push_back({log_forces, log_torques});
                        return false;
                    }
                }
            }
            else{
                if(iter_fz < max_iter_fz){
                    iter_fz += 1;
                    forces[i].z() *= step_scale;
                    i = i-1;
                }
                else{
                    std::cout << "Finger " << i << "Unsolvable forces: " << forces[i].transpose() << std::endl;
                    // 3. Guardar log
                    log.push_back({log_forces, log_torques});
                    return false;
                }
            }
        }
    // }

    for (size_t i = 0; i < log.size(); ++i)
    {
        std::cout << "=== Block 1 iterations for Finger " << i << " ===\n";

        const auto& logi = log[i];

        // Forces
        for (size_t f = 0; f < logi.forces.size(); ++f)
        {
            const Eigen::Vector3d& F = logi.forces[f];
            std::cout << "   Force[" << f << "] = ["
                      << F(0) << ", " << F(1) << ", " << F(2) << "]\n";

            const Eigen::VectorXd& T = logi.torques[f];
            std::cout << "   Torque[" << f << "] = [ ";
            for (int k = 0; k < T.size(); ++k)
            {
                std::cout << T(k);
                if (k < T.size() - 1) std::cout << ", ";
            }
            std::cout << " ]\n";
        }

        std::cout << "\n";
    }



    if(sols == num_contact_points){
        return true;
    }
    else{
        return false; 
    }
}


// Només desa les forces i torques finals no totes les iteracions
bool Grasp::block1(std::vector<Eigen::Vector3d>& forces, std::vector<force_torque_finger_i>& log, int max_iters,  double step_scale){
    int iter_fz = 0;
    int sols = 0;
    int max_iter_fz = max_iters;
    Eigen::Vector3d log_forces;   // per dit
    Eigen::VectorXd log_torques;  // per dit
    Eigen::VectorXd taus = Eigen::VectorXd::Zero(num_joints_per_finger);


    // for (int iter = 0; iter < max_iters; ++iter)
    // {
        // 1. Projectar forces per complir inequació
        for (int i = 0; i < num_contact_points; ++i){
            // std::cout << "Finger " << i << std::endl;
            for (int iter_f = 0; iter_f < max_iters; ++iter_f){
                // std::cout << "Test " << iter_f << std::endl;
                if(projectForceToCone(forces[i], step_scale)){
                    iter_f = max_iters;   
                }
            }
            // std::cout << "Solution f" << std::endl;
            if(projectForceToCone(forces[i], step_scale)){
                // 2. Calcular torques
                taus = computeTorques(forces[i], i);
                
                // 4. Comprovar límits de torque
                if (checkTorquesInRange(taus)){
                    // std::cout << "Solution f i tau" << std::endl;
                    sols += 1;
                    // 3. Guardar log
                    log.push_back({forces[i], taus});
                    iter_fz = 0;
                }
                else{
                    // Calcular noves forces
                    forces[i].z() *= step_scale;
                    iter_fz += 1;
                    i -= 1;
                    if(iter_fz >= max_iter_fz){
                        std::cout << "Finger " << i << "Unsolvable" << std::endl;
                        log_forces.setZero();
                        taus.setZero();
                        log.push_back({log_forces, taus});
                        return false;
                    }
                }
            }
            else{
                if(iter_fz < max_iter_fz){
                    iter_fz += 1;
                    forces[i].z() *= step_scale;
                    i = i-1;
                }
                else{
                    std::cout << "Finger " << i << "Unsolvable forces: " << forces[i].transpose() << std::endl;
                    // 3. Guardar log
                    log_forces.setZero();
                    taus.setZero();
                    log.push_back({log_forces, taus});
                    return false;
                }
            }
        }
    // }

    for (size_t i = 0; i < log.size(); ++i)
    {
        std::cout << "  === Finger " << i << " ===\n";

        const auto& logi = log[i];

        // Forces

            const Eigen::Vector3d& F = logi.forces;
            std::cout << "      Force[" << i << "] = ["
                      << F(0) << ", " << F(1) << ", " << F(2) << "]\n";

            const Eigen::VectorXd& T = logi.torques;
            std::cout << "      Torque[" << i << "] = [ ";
            for (int k = 0; k < T.size(); ++k)
            {
                std::cout << T(k);
                if (k < T.size() - 1) std::cout << ", ";
            }
        std::cout << "]\n";
    }



    if(sols == num_contact_points){
        return true;
    }
    else{
        return false; 
    }
}





bool Grasp::block2(const std::vector<force_torque_finger_i> &forces_torques_hand) {
    
    unsigned int n = forces_torques_hand.size();
    // Construir vector global de forces F (3n x 1)
    Eigen::VectorXd F(3*n);
    for (unsigned i = 0; i < n; ++i) {
        const Eigen::Vector3d &f = forces_torques_hand[i].forces;
        F.segment<3>(3*i) = f;
    }

    std::cout << "F:" << F<< std::endl;
    std::cout << "G:" << G<< std::endl;
    std::cout << "G0_w:" << G0_W<< std::endl;
    // Compute b = -(G*F + G0_W)
    Eigen::VectorXd b = -(G * F + G0_W);  // G és 6 x (3n), G0_W és 6x1
    std::cout << "epa" << std::endl;
    // Construir matriu A (6 x 2n) amb les components x,y de G
    Eigen::MatrixXd A(6, 2*n);
    for (unsigned i = 0; i < n; ++i) {
        A.col(2*i)     = G.col(3*i);     // columna corresponent a Ffx_i
        A.col(2*i + 1) = G.col(3*i + 1); // columna corresponent a Ffy_i
        // (ignorem la component G.col(3*i+2) ja que Ffz_i = 0 sempre)
    }

    // Resoldre sistema A * x = b (SVD) per obtenir forces de fregament x (2n x 1)
    Eigen::VectorXd x = A.bdcSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(b);
    // Comprovar residu per assegurar equació exacta (o molt petita)
    if ((A * x - b).norm() > 1e-6) {
        return false; // no hi ha solució exacte d'equilibri
    }
    // Verificar límits de fricció per a cada dit i Fz positiu
    for (unsigned i = 0; i < n; ++i) {
        double ffx = x(2*i);
        double ffy = x(2*i + 1);
        double norm_xy = std::sqrt(ffx*ffx + ffy*ffy);
        double Fz = forces_torques_hand[i].forces.z();
        if (Fz <= 0.0 || norm_xy > mu * Fz + 1e-6) {
            return false; // incompliment dels límits de fricció
        }
    }
    return true; // condicions d'equilibri i fricció satisfetes
}




void Grasp::calculateWrenches(const std::vector<Eigen::VectorXd> &taus, std::vector<Eigen::VectorXd> &wrenches){
    wrenches.clear();
    wrenches.reserve(taus.size());

    for (size_t i = 0; i < taus.size(); ++i) {
        const Eigen::VectorXd& tau = taus[i];
        const Eigen::MatrixXd& Jt_pinv = jacobian_tras_pseudoinv[i];
        // Comprovació opcional de dimensions
        if (Jt_pinv.cols() != tau.size()) {
            throw std::runtime_error("ERROR: Dimension mismatch between J^T_pinv and torques");
        }
        Eigen::VectorXd wrench = Jt_pinv * tau;
        wrenches.push_back(wrench);
    }

}


double Grasp::computeCost(const std::vector<Eigen::VectorXd> &tau, NormType normType){
    if (normType == L1) {
        double sum = 0.0;
        for (const auto &v : tau) {
            sum += v.cwiseAbs().sum();
        }
        return sum;
    } else if (normType == L2) {
        double sq_sum = 0.0;
        for (const auto &v : tau) {
            sq_sum += v.squaredNorm();  // suma de quadrats
        }
        return std::sqrt(sq_sum);
    } else { // LINFINITY
        double max_val = 0.0;
        for (const auto &v : tau) {
            double local_max = v.cwiseAbs().maxCoeff();
            if (local_max > max_val) max_val = local_max;
        }
        return max_val;
    }
}

Eigen::VectorXd Grasp::computeTorques(const Eigen::Vector3d& forces, int index_finger)
{
    Eigen::VectorXd taus;
    Eigen::Matrix<double, 6, 1> wrenches;

    wrenches << forces(0), forces(1), forces(2), 0.0, 0.0, 0.0;
    // tau = (A * J).transpose() * f 
    taus = (adjoint_contact_point_T_base_hand[index_finger]* jacobians[index_finger]).transpose() * wrenches;
    return taus;
}

std::vector<Eigen::VectorXd> Grasp::computeTorques(const std::vector<Eigen::Vector3d>& forces)
{
    std::vector<Eigen::VectorXd> taus;
    taus.reserve(num_contact_points);

    std::vector<Eigen::Matrix<double, 6, 1>> wrenches;
    wrenches.reserve(forces.size());

    for (const auto& f : forces) {
        Eigen::Matrix<double, 6, 1> v6;
        v6 << f(0), f(1), f(2), 0.0, 0.0, 0.0;
        wrenches.push_back(v6);
    }

    for (size_t i = 0; i < num_contact_points; ++i)
    {
        // tau = J^T * f
        // taus.push_back(jacobians[i].transpose() * forces[i]);
        const auto& A = adjoint_contact_point_T_base_hand[i]; 
        const auto& J = jacobians[i]; 
        // tau = (A * J).transpose() * f 
        taus.push_back((A * J).transpose() * wrenches[i]);
    }
    return taus;
}

bool Grasp::projectForceToCone(Eigen::Vector3d& f, double step_scale){
    Eigen::Vector2d ft(f.x(), f.y());
    double ft_norm = ft.norm();
    double ft_max = mu * f.z();

    if (f.z() < 0.0){
        f.z() = -f.z();
        ft_max = -ft_max;
    }

    if (ft_norm > ft_max && ft_norm > 1e-9){
        ft *= ft_max / ft_norm;
        f.x() = ft.x();
        f.y() = ft.y();

        // ft *= ft_max / ft_norm * step_scale;
        // f.x() = f.x() -  std::copysign(1.0, f.x())*ft.x();
        // f.y() = f.y() -  std::copysign(1.0, f.y())*ft.y();
        return false;
    }
    else if (ft_norm > ft_max){
        f.x() = rand()*f.z();
        f.y() = rand()*f.z();
        return false;
    }
    else{
        return true;
    }
}

/* Fi de l'enigma */



/* NEW TEST*/

// Funció auxiliar: calcula el vector de parells τ = J^T * wrench
Eigen::VectorXd Grasp::computeTorquesFromWrench( const std::vector<Eigen::MatrixXd> &jacobians, const Eigen::VectorXd &wrench)
{
    int num_pts = jacobians.size();
    Eigen::VectorXd torques(num_pts * jacobians[0].cols());
    for(int i = 0; i < num_pts; ++i) {
        // Extraiem el wrench de 6 components per cada dit i apliquem J^T
        Eigen::VectorXd w_i = wrench.segment<6>(6*i);
        Eigen::VectorXd tau_i = jacobians[i].transpose() * w_i;
        torques.segment(i * jacobians[i].cols(), jacobians[i].cols()) = tau_i;
    }
    return torques;
}



// bool Grasp::isValidWrench(const Eigen::VectorXd &wrench) {
//     unsigned int n = num_contact_points;
//     // 1) Friction cone
//     for(int i = 0; i < n; ++i) {
//         double fx = wrench(6*i), fy = wrench(6*i+1), fz = wrench(6*i+2);
//         if (fz < 0 || std::sqrt(fx*fx + fy*fy) > mu * fz)
//             return false;
//     }
//     // 2) Equilibrium: find some beta in [0,1] s.t. A*beta = b
//     Eigen::VectorXd Fa(3*n); Fa.setZero();
//     Eigen::MatrixXd A(6, n); A.setZero();
//     for(int i = 0; i < n; ++i) {
//         double fx = wrench(6*i), fy = wrench(6*i+1), fz = wrench(6*i+2);
//         Fa.segment<3>(3*i) << fx, fy, fz;
//         auto dir = friction_force_direction_all[i];
//         Eigen::Vector3d fdir{ dir(0)*mu*fz, dir(1)*mu*fz, 0 };
//         A.col(i) = G.block<6,3>(0, 3*i) * fdir;
//     }
//     Eigen::VectorXd b = -(G * Fa + G0_W);

//     // Projected gradient descent parameters
//     Eigen::VectorXd beta = Eigen::VectorXd::Constant(n, 0.5);
//     // estimate Lipschitz L = λ_max(A^T A):
//     double L = (A.transpose()*A).eigenvalues().real().maxCoeff();
//     double alpha = 1.0 / (L + 1e-6);      // pas segur
//     double tol   = 1e-6;
//     int    maxIt = 5000;

//     for(int it = 0; it < maxIt; ++it) {
//         // gradient of ||Aβ - b||^2 is 2 A^T(Aβ - b)
//         Eigen::VectorXd grad = 2.0 * A.transpose() * (A*beta - b);
//         beta.noalias() -= alpha * grad;
//         // project onto [0,1]
//         for(int i = 0; i < n; ++i)
//             beta(i) = std::clamp(beta(i), 0.0, 1.0);
//         // comprova convergència
//         if((A*beta - b).norm() < tol)
//             return true;
//     }
//     return false;  // no hem arribat a residual < tol en maxIt iteracions

// }



// // Comprova límits de parells
// bool Grasp::isValidTorque(const Eigen::VectorXd &torques,double tau_min, double tau_max) {
//     for(int i = 0; i < torques.size(); ++i) {
//         if (torques(i) < tau_min || torques(i) > tau_max)
//             return false;
//     }
//     return true;
// }

// // Calcula el cost segons la norma triada
// double Grasp::computeCost(const Eigen::VectorXd &tau, Grasp::NormType normType) {
//     if (normType == Grasp::L1) {
//         return tau.cwiseAbs().sum();
//     } else if (normType == Grasp::L2) {
//         return tau.norm();  // norma Euclidiana
//     } else { // LINFINITY
//         return tau.cwiseAbs().maxCoeff();
//     }
// }


// void Grasp::optimizeTorques(const Eigen::VectorXd &initialWrenches, const Eigen::VectorXd &initialTorques, NormType normType, bool verbose)
// {
//     // Variables compartides per a resultats parcials
//     auto bestTorques = std::make_shared<Eigen::VectorXd>(initialTorques);
//     auto bestCost    = std::make_shared<double>(computeCost(initialTorques, normType));
//     auto mtx         = std::make_shared<std::mutex>();

//     // Paràmetres d'optimització
//     const int maxIter = 1000;
//     const double lr = 0.01;  // pas (learning rate)
//     const double randomScale = 0.05; // escalat per reinicialització aleatòria

//     // Llença el thread d'optimització
//     std::thread([=]() {
//         Eigen::VectorXd currentW = initialWrenches;
//         std::mt19937 gen(42);  // semilla fixa per reproducibilitat
//         std::uniform_real_distribution<double> dist(-1.0, 1.0);

//         for(int iter = 0; iter < maxIter; ++iter) {
//             // Comprovem validesa del wrench actual
//             if (!isValidWrench(*this, currentW)) {
//                 // Si no és vàlid, fem un petit reset aleatori per escapar
//                 for(int k = 0; k < currentW.size(); ++k) {
//                     currentW(k) = initialWrenches(k)
//                                   + dist(gen) * randomScale * std::abs(initialWrenches(k) + 1e-3);
//                 }
//                 continue;
//             }
//             // Calculem els parells tau = J^T * wrench
//             Eigen::VectorXd torques = computeTorquesFromWrench(this->jacobians, currentW);

//             // Comprovem límits dels parells
//             if (isValidTorque(torques, tau_min, tau_max)) {
//                 double cost = computeCost(torques, normType);
//                 // Actualització del millor trobat (protegit per mutex)
//                 std::lock_guard<std::mutex> lock(*mtx);
//                 if (cost < *bestCost) {
//                     *bestCost = cost;
//                     *bestTorques = torques;
//                     if (verbose) {
//                         std::cout << "Nou millor cost (" << cost 
//                                   << ") iter=" << iter << std::endl;
//                     }
//                 }
//             }
//             // Càlcul del gradient numèric sobre el *wrench*
//             Eigen::VectorXd gradient = Eigen::VectorXd::Zero(currentW.size());
//             double baseCost = computeCost(computeTorquesFromWrench(this->jacobians, currentW), normType);
//             for(int k = 0; k < currentW.size(); ++k) {
//                 Eigen::VectorXd pertW = currentW;
//                 const double eps = 1e-6;
//                 pertW(k) += eps;
//                 // Si pertW no és vàlid fem gradient = 0 per aquesta direcció
//                 if (!isValidWrench(*this, pertW)) continue;
//                 Eigen::VectorXd pertTau = computeTorquesFromWrench(this->jacobians, pertW);
//                 double pertCost = computeCost(pertTau, normType);
//                 gradient(k) = (pertCost - baseCost) / eps;
//             }
//             // Actualitzem *wrench* seguint el gradient descent:contentReference[oaicite:9]{index=9}
//             currentW -= lr * gradient;
//         }
//     }).detach();
    
//     // Nota: el codi llença el thread i continua; en una aplicació real, es 
//     // podria esperar o gestionar `bestTorques` i `bestCost` via get() futurs o callbacks.
//     if(verbose) {
//         std::cout << "Optimització iniciada en segon pla..." << std::endl;
//     }
// }













