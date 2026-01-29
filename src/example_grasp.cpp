
#include <grasp.hpp>
#include <iostream>
#include <string>
#include <limits>
#include <memory>
#include <vector>
#include <Eigen/Dense>

// Functions to save double, unsigned int, string and matrices from the terminal
double getDouble(const std::string& prompt, double def) {
    std::cout << std::endl << "Introduce new " << prompt << " value [Default: " << def << "]: ";
    std::string line;
    std::getline(std::cin, line);
    if (line.empty()) return def;
    try { return std::stod(line); } catch(...) { return def; }
}

unsigned getUInt(const std::string& prompt, unsigned def) {
    // std::cout << prompt << " [" << def << "]: ";
    std::cout <<  std::endl << "Introduce new " << prompt << " value [Default: " << def << "]: ";
    std::string line;
    std::getline(std::cin, line);
    if (line.empty()) return def;
    try { return static_cast<unsigned>(std::stoul(line)); } catch(...) { return def; }
}

std::string getString(const std::string& prompt, const std::string& def) {
    std::cout <<  std::endl << "Introduce new " << prompt << " value [Default: " << def << "]: ";
    std::string line;
    std::getline(std::cin, line);
    return line.empty() ? def : line;
}

Eigen::MatrixXd getMatrixByElements(int rows, int cols, const std::string& name, const Eigen::MatrixXd& def) {
    Eigen::MatrixXd M = def;
    std::cout << "Enter values for " << name << " (" << rows << " x " << cols << ") row-wise, space-separated. Press Enter to keep default values.\n";
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            std::cout << name << "[" << i << "][" << j << "] [" << def(i,j) << "]: ";
            std::string line;
            std::getline(std::cin, line);
            if (!line.empty()) {
                try { M(i,j) = std::stod(line); } catch(...) {}
            }
        }
    }
    return M;
}

Eigen::MatrixXd getMatrixByRow(int rows, int cols, const std::string& name, const Eigen::MatrixXd& def) {
    Eigen::MatrixXd M = def;
    std::cout << "Enter rows for " << name << " as space-separated values. Press Enter to keep default row values.\n";
    for (int i = 0; i < rows; ++i) {
        std::cout << name << " row " << i << " [";
        for (int j = 0; j < cols; ++j) {
            std::cout << def(i,j) << (j+1<cols?" ":"");
        }
        std::cout << "]: ";
        std::string line;
        std::getline(std::cin, line);
        if (line.empty()) continue;
        std::istringstream iss(line);
        for (int j = 0; j < cols; ++j) {
            double v;
            if (!(iss >> v)) break;
            M(i,j) = v;
        }
    }
    return M;
}

int getOption(const std::string& prompt, int minVal, int maxVal) {
    int val;
    while (true) {
        std::cout << prompt << " [" << minVal << "-" << maxVal << "]: ";
        if (!(std::cin >> val)) {
            std::cin.clear();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            continue;
        }
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        if (val >= minVal && val <= maxVal) break;
    }
    return val;
}


// Print grasp parameters
void printManual(const unsigned num_cp, const unsigned num_jpf,
                 const double min_tq, const double max_tq,
                 const std::vector<Eigen::MatrixXd>& T_contact,
                 const Eigen::MatrixXd& T_object,
                 const std::vector<Eigen::MatrixXd>& jac,
                 const double mu_s, const double m_obj,
                 const double tau_step)
{
    std::cout << "------------------------------------------------------------------------------------\n";
    std::cout << "Current parameters:" <<std::endl <<std::endl;
    std::cout << "- Number of contact points: " << num_cp << "\n";
    std::cout << "- Number of joints per finger: " << num_jpf << "\n";
    std::cout << "- Minimum torque (tau_min): " << min_tq << "\n";
    std::cout << "- Maximum torque (tau_max): " << max_tq << "\n";
    std::cout << "- base_hand_T_contact_point matrices:\n";
    for (unsigned i = 0; i < num_cp; ++i) {
        std::cout << "Matrix " << i << ":\n" << T_contact[i] << "\n";
    }
    std::cout << "- base_hand_T_object matrix:\n" << T_object << "\n";
    std::cout << "- Jacobians:\n";
    for (unsigned i = 0; i < num_cp; ++i) {
        std::cout << "Jacobian " << i << ":\n" << jac[i] << "\n";
    }
    std::cout << "- Static Friction coefficient (mu): " << mu_s << "\n";
    std::cout << "- Object mass: " << m_obj << "\n";
    std::cout << "- Tau step: " << tau_step << "\n";
    std::cout << "------------------------------------------------------------------------------------\n\n";

}

void printOption2(const std::string& yaml_file,
                  const unsigned num_cp, const unsigned num_jpf,
                  const Eigen::MatrixXd& T_object,
                  const double mu_s, const double m_obj,
                  const double tau_step)
{
    std::cout << "------------------------------------------------------------------------------------\n";
    std::cout << "Current parameters:" <<std::endl <<std::endl;
    std::cout << "- YAML file: \"" << yaml_file << "\"\n";
    std::cout << "- Number of contact points: " << num_cp << "\n";
    std::cout << "- Number of joints per finger: " << num_jpf << "\n";
    std::cout << "- base_hand_T_object matrix:\n" << T_object << "\n";
    std::cout << "- Static Friction coefficient (mu): " << mu_s << "\n";
    std::cout << "- Object mass: " << m_obj << "\n";
    std::cout << "- Tau step: " << tau_step << "\n";
    std::cout << "------------------------------------------------------------------------------------\n\n";

}

void printOption3(const std::string& yaml_file, const double tau_step) {
    std::cout << "------------------------------------------------------------------------------------\n";
    std::cout << "Current parameters:" <<std::endl <<std::endl;
    std::cout << "- YAML file: \"" << yaml_file << "\"\n";
    std::cout << "- Tau step: " << tau_step << "\n";
    std::cout << "------------------------------------------------------------------------------------\n";

}

void optimizationMenu(Grasp& grasp) {
    while (true) {
        std::cout << "\nSelect optimization method:\n"
                  << "  <1> L1 norm (sum of |torques|)\n"
                  << "  <2> L2 norm (Euclidean)\n"
                  << "  <3> L\u221E norm (max |torque|)\n"
                  << "  <4> Sum of squares (L2 squared)\n"
                  << "  <5> Return to main menu\n\n";
        int sel = getOption("Choose optimizer", 1, 5);
        if (sel == 5) break;
        std::cout << std::endl;
        auto result = grasp.optimize(sel-1);
        // result.first = torques, result.second = objective value
    }
}

int main() {
    // Default values (simple example)
    unsigned default_num_cp = 2, default_num_jpf = 2;
    double default_min_tq = -0.1, default_max_tq = 0.1;
    double default_mu_s = 1.0, default_m_obj = 1.0/9.80665;
    double default_tau = 0.05;
    double tau = default_tau;
    double num_contact_points = 3;
    double num_joints_per_finger = 4;


    std::vector<std::vector<double>> default_torques = {
        {-9.99842e-05,   -0.00127101, 0.0, 0.1-0.000354694 },   
        {0.0043141,   0.417732, 0.342181, 0.253183}, 
        {0.235536, 0.00335191, 0.352969, 0.327023}
    };
      
    





// todo: dislike
    size_t rows = default_torques.size();
    size_t cols = default_torques[0].size();
    std::vector<std::vector<double>> torques_introduced(cols, std::vector<double>(rows));

    for (size_t i = 0; i < rows; ++i) {
        for (size_t j = 0; j < cols; ++j) {
            torques_introduced[j][i] = default_torques[i][j];
        }
    }
// Fi todo
    // std::vector<std::vector<double>> torques_introduced(num_contact_points, std::vector<double>(num_joints_per_finger, 0.0));
 
    std::string default_yaml_partial = "test1";
    std::string default_yaml_full    = "test_real";

    std::vector<Eigen::MatrixXd> default_Tc = {
        (Eigen::MatrixXd(4,4) << 0,1,0,0,  0,0,1,-5,  1,0,0,0,  0,0,0,1).finished(),
        (Eigen::MatrixXd(4,4) << 1,0,0,0,  0,0,-1,5,  0,1,0,0,  0,0,0,1).finished()
    };
    Eigen::MatrixXd default_To = Eigen::MatrixXd::Identity(4,4);
    std::vector<Eigen::MatrixXd> default_jac = {
        (Eigen::MatrixXd(3,2) << 0,0, 0.1,0, 0.2,0.2).finished(),
        (Eigen::MatrixXd(3,2) << 0,0, 0.1,0,-0.2,-0.2).finished()
    };

    while (true) {

        std::cout << std::endl;
        std::cout << "   UPC-ALLEGRO GRASP OPTIMIZATION APPLICATION" << std::endl;
        std::cout << std::endl;
        std::cout << "There are 3 ways to introduce the grasp parameters: " << std::endl;
        // std::cout << "Please select one option to continue: " << std::endl;
        std::cout << std::endl;
        std::cout << "  <1> Manual parameters\n"
                  << "  <2> Manual and YAML parameters\n"
                  << "  <3> Parameters from a YAML\n"
                  << "  <4> Exit\n\n";
        int opt = getOption("Select an option ", 1, 4);
        if (opt == 4) {
            std::cout << "Exiting.\n";
            break;
        }
        std::unique_ptr<Grasp> grasp;
        bool ok = false;
        if (opt == 1) {
            // MANUAL
            unsigned num_cp = default_num_cp, num_jpf = default_num_jpf;
            double min_tq = default_min_tq, max_tq = default_max_tq;
            double mu_s = default_mu_s, m_obj = default_m_obj;
            auto Tc = default_Tc;
            auto To = default_To;
            auto j = default_jac;

            while (true) {
                printManual(num_cp, num_jpf, min_tq, max_tq, Tc, To, j, mu_s, m_obj, tau);
                std::cout << "Would you like to change any parameters?\n"
                          << "  <1> Yes, all of them \n"
                          << "  <2> Yes, some parameters\n"
                          << "  <3>   No, next step\n\n";
                int ans = getOption("Select an option ", 1, 3);
                if (ans == 3) break;
                if (ans == 1) {
                    // All
                    std::cout << "Press intro to keep default values\n" << std::endl;
                    num_cp  = getUInt("Number of contact points", num_cp);
                    num_jpf = getUInt("Number of joints per finger", num_jpf);
                    min_tq  = getDouble("Minimum torque (tau_min)", min_tq);
                    max_tq  = getDouble("Maximum torque (tau_max)", max_tq);
                    mu_s    = getDouble("Static friction coefficient (mu)", mu_s);
                    m_obj   = getDouble("Object mass", m_obj);
                    tau     = getDouble("Tau step", tau);
                    // Matrices
                    Tc.resize(num_cp);
                    for (unsigned i = 0; i < num_cp; ++i)
                        Tc[i] = getMatrixByElements(4, 4, "base_hand_T_contact_point[" + std::to_string(i) + "]", default_To);
                    To = getMatrixByElements(4, 4, "base_hand_T_object", default_To);
                    j.resize(num_cp);
                    for (unsigned i = 0; i < num_cp; ++i)
                        j[i] = getMatrixByElements(3, num_jpf, "Jacobian[" + std::to_string(i) + "]", default_jac[i]);
                } else if (ans == 2) {
                    // Some
                    while (true) {
                        printManual(num_cp, num_jpf, min_tq, max_tq, Tc, To, j, mu_s, m_obj, tau);
                        std::cout << "What parameter would you like to change? \n"
                                  << "  <1> Change Number of contact points\n"
                                  << "  <2> Change Number of joints per finger\n"
                                  << "  <3> Change Minimum torque (tau_min)\n"
                                  << "  <4> Change Maximum torque (tau_max)\n"
                                  << "  <5> Change base_hand_T_contact_point matrices\n"
                                  << "  <6> Change base_hand_T_object\n"
                                  << "  <7> Change Jacobians\n"
                                  << "  <8> Change Static friction coefficient (mu)\n"
                                  << "  <9> Change Object mass\n"
                                  << "  <10> Change Tau step\n"
                                  << "  <11> Go back\n\n";
                        int choice = getOption("Select an option ", 1, 11);
                        if (choice == 11) break;
                        switch (choice) {
                            case 1: num_cp  = getUInt("Number of contact points", num_cp); break;
                            case 2: num_jpf = getUInt("Number of joints per finger", num_jpf); break;
                            case 3: min_tq  = getDouble("Minimum torque (tau_min)", min_tq); break;
                            case 4: max_tq  = getDouble("Maximum torque (tau_max)", max_tq); break;
                            // case 5: for (unsigned i = 0; i < num_cp; ++i) Tc[i] = getMatrixByElements(4, 4, "base_hand_T_contact_point[" + std::to_string(i) + "]", Tc[i]); break;
                            // case 6: To      = getMatrixByElements(4, 4, "base_hand_T_object", To); break;
                            // case 7: for (unsigned i = 0; i < num_cp; ++i) j[i]   = getMatrixByElements(3, num_jpf, "Jacobian[" + std::to_string(i) + "]", j[i]); break;
                            case 5: // Contact-point matrices
                               for (unsigned i = 0; i < num_cp; ++i) {
                                   int mode = getOption("How do you want to define the base_hand_T_contact_point[" + std::to_string(i) + "]? \n   <1> Intriduce element-wise \n   <2> Introduce row-wise  \n\n Select an option ", 1, 2);
                                   if (mode == 1)
                                       Tc[i] = getMatrixByElements(4, 4, "base_hand_T_contact_point[" + std::to_string(i) + "]", Tc[i]);
                                   else
                                       Tc[i] = getMatrixByRow(4, 4, "base_hand_T_contact_point[" + std::to_string(i) + "]", Tc[i]);
                               }
                               break;
                           case 6: // Object transform
                               {
                                   int mode = getOption("How do you want to define the base_hand_T_object? \n <1> Intriduce element-wise \n <2> Introduce row-wise \n\n Select an option ", 1, 2);
                                   if (mode == 1)
                                       To = getMatrixByElements(4, 4, "base_hand_T_object", To);
                                   else
                                       To = getMatrixByRow(4, 4, "base_hand_T_object", To);
                               }
                               break;
                           case 7: // Jacobians
                               for (unsigned i = 0; i < num_cp; ++i) {
                                   int mode = getOption("How do you want to define the Jacobian[" + std::to_string(i) + "]? \n  <1> Intriduce element-wise \n   <2> Introduce row-wise \n\n Select an option ", 1, 2);
                                   if (mode == 1)
                                       j[i] = getMatrixByElements(3, num_jpf, "Jacobian[" + std::to_string(i) + "]", j[i]);
                                   else
                                       j[i] = getMatrixByRow(3, num_jpf, "Jacobian[" + std::to_string(i) + "]", j[i]);
                               }
                               break;
                            case 8: mu_s    = getDouble("Static friction coefficient (mu)", mu_s); break;
                            case 9: m_obj   = getDouble("Object mass", m_obj); break;
                            case 10: tau    = getDouble("Tau step", tau); break;
                        }
                    }
                }
            }
            num_contact_points = num_cp;
            num_joints_per_finger = num_jpf;
            grasp = std::make_unique<Grasp>(num_cp, num_jpf,
                                             min_tq, max_tq,
                                             Tc, To, j,
                                             mu_s, m_obj);
        }
        else if (opt == 2) {
            // PARTIAL YAML
            std::string yaml = default_yaml_partial;
            unsigned num_cp = default_num_cp, num_jpf = default_num_jpf;
            double mu_s = default_mu_s, m_obj = default_m_obj;
            auto To = default_To;
            while (true) {
                printOption2(yaml, num_cp, num_jpf, To, mu_s, m_obj, tau);
                std::cout << "Would you like to change any parameters?\n"
                          << "  <1> Yes, all of them\n"
                          << "  <2> Yes, some parameters\n"
                          << "  <3>   No, next step\n\n";
                int ans = getOption("Select an option ", 1, 3);
                if (ans == 3) break;
                if (ans == 1) {
                    std::cout << "Press intro to keep default values\n" << std::endl;
                    yaml   = getString("YAML file", yaml);
                    num_cp = getUInt("Number of contact points", num_cp);
                    num_jpf= getUInt("Number of joints per finger", num_jpf);
                    mu_s   = getDouble("Static friction coefficient (mu)", mu_s);
                    m_obj  = getDouble("Object mass", m_obj);
                    tau    = getDouble("Tau step", tau);
                    To     = getMatrixByElements(4,4,"base_hand_T_object", To);
                } else if (ans == 2) {
                    while (true) {
                        printOption2(yaml, num_cp, num_jpf, To, mu_s, m_obj, tau);
                        std::cout << "What parameter would you like to change? \n"
                                  << "  <1> Change Number of contact points\n"
                                  << "  <2> Change Number of joints per finger\n"
                                  << "  <3> Change Static friction coefficient (mu)\n"
                                  << "  <4> Change Object mass\n"
                                  << "  <5> Change Tau step\n"
                                  << "  <6> Change base_hand_T_object\n"
                                  << "  <7> Change YAML file\n"
                                  << "  <8> Go back\n\n";
                        int ch = getOption("Select an option ", 1, 8);
                        if (ch == 8) break;
                        switch (ch) {
                            case 1: num_cp  = getUInt("Number of contact points", num_cp); break;
                            case 2: num_jpf = getUInt("Number of joints per finger", num_jpf); break;
                            case 3: mu_s    = getDouble("Static friction coefficient (mu)", mu_s); break;
                            case 4: m_obj   = getDouble("Object mass", m_obj); break;
                            case 5: tau     = getDouble("Tau step", tau); break;
                            // case 6: To      = getMatrixByElements(4,4,"base_hand_T_object", To); break;
                            case 6: // Object transform
                                {
                                    int mode = getOption("How do you want to define the base_hand_T_object? \n <1> Intriduce element-wise \n <2> Introduce row-wise \n", 1, 2);
                                    if (mode == 1)
                                        To = getMatrixByElements(4, 4, "base_hand_T_object", To);
                                    else
                                        To = getMatrixByRow(4, 4, "base_hand_T_object", To);
                                }
                                break;
                            case 7: yaml    = getString("YAML file", yaml); break;
                        }
                    }
                }
            }
            num_contact_points = num_cp;
            num_joints_per_finger = num_jpf;
            grasp = std::make_unique<Grasp>(num_cp, num_jpf, To, mu_s, m_obj, yaml);
        }
        else if (opt == 3) {
            // FULL YAML
            std::string yaml = default_yaml_full;
            double tau = default_tau;
            while (true) {
                printOption3(yaml, tau);
                std::cout << "Would you like to change any parameters?\n"
                << "  <1>   Change YAML file\n"
                << "  <2>   Change Tau step\n"
                << "  <3>   No, next step\n\n";
                int ans = getOption("Select an option ", 1, 3);
                if (ans == 3) break;
                else if (ans == 1) yaml = getString("YAML file", yaml);
                else if (ans == 2) tau = getDouble("Tau step", tau);
            }
            grasp = std::make_unique<Grasp>(yaml);
        }
        while(true){
            std::cout << "How would you like to proceed? \n"
                          << "  <1>   Calculate all possible solutions and optimize\n"
                          << "  <2>   Validate a solution\n"
                          << "  <3>   Main menu\n\n";
            int ans = getOption("Select an option ", 1, 3);
            if (ans == 3) break;
            else if (ans == 1) {
                ok = grasp->calculateSolutions(tau); 
                // If calculation succeeded, enter optimization selector
                if (ok && grasp) {
                    optimizationMenu(*grasp);
                }
            }
            else{
                if(opt == 3){
                    const unsigned def_joints   = default_torques.size();        // 3 joints
                    const unsigned def_contacts = default_torques[0].size();     // 4 contact points
            
                    while(num_contact_points == 0 || num_joints_per_finger == 0){
                        num_contact_points = getUInt("Number of contact points", num_contact_points);
                        num_joints_per_finger = getUInt("Number of joints per finger", num_joints_per_finger);
                    }
                    // for (unsigned i = 0; i < num_contact_points; ++i) {
                    //     std::cout << "Introduce the torques for finger " << i
                    //               << " separated by one space (press Enter for defaults): ";
            
                    //     std::string line;
                    //     std::getline(std::cin, line);
            
                    //     if (line.empty()) {
                    //         // Copiem tant com hi hagi defaults (fins a def_joints x def_contacts)
                    //         for (unsigned j = 0; j < num_joints_per_finger; ++j) {
                    //             if (j < def_joints && i < def_contacts) {
                    //                 torques_introduced[j][i] = default_torques[j][i];
                    //             }
                    //         }
                    //     } else {
                    //         std::istringstream iss(line);
                    //         for (unsigned j = 0; j < num_joints_per_finger; ++j) {
                    //             iss >> torques_introduced[j][i];
                    //         }
                    //     }
                    // }
            
   


                    // for (int i = 0; i < (int)num_contact_points; ++i) {
                    //     std::cout << "Introduce the torques for finger " << i << " separated by one space (press Enter for defaults): ";
                    //     std::string line;
                    //     std::getline(std::cin, line);

                    //     if (line.empty()) {
                    //         for (int j = 0; j < (int)num_joints_per_finger; ++j) {
                    //             if (i < (int)default_torques[0].size() && j < (int)default_torques.size())
                    //                 torques_introduced[j][i] = default_torques[j][i];
                    //             else
                    //                 torques_introduced[j][i] = 0.0;
                    //         }
                    //     } else {
                    //         std::istringstream iss(line);
                    //         for (int j = 0; j < (int)num_joints_per_finger; ++j) {
                    //             iss >> torques_introduced[j][i];
                    //         }
                    //     }
                    // }




                       



                    std::cout << "Torques introduced:\n";
                    for (size_t i = 0; i < torques_introduced.size(); ++i) {
                        for (double v : torques_introduced[i]) {
                            std::cout << v << " ";
                        }
                        std::cout << "\n";
                    }

                } else {
                    std::cout << "Option not implemented in this example.\n";
                }


                // for (int i = 0; i < num_contact_points; ++i) {
                //     std::cout << " Introduce the torques for finger " << i << " separated by one space: ";
                //     for (int j = 0; j < num_joints_per_finger; ++j) {
                //         std::cin >> torques_introduced[j][i];
                //     }
                // }
                // std::cout << "Torques introduced: " << std::endl;
                // for (size_t i = 0; i < torques_introduced.size(); ++i) {
                //     for (double v : torques_introduced[i]) {
                //         std::cout << v << " ";
                //     }
                //     std::cout << "\n";
                // }


                // for (unsigned int cp = 0; cp < num_contact_points; ++cp) {
                //     std::cout << "Introdueix els torques pel punt de contacte " << cp
                //               << " (un valor per cada joint, separats per espai):\n";
                //     for (unsigned int j = 0; j < num_joints_per_finger; ++j) {
                //         std::cin >> torques_introduced[j][cp];
                //     }
                // }

                
                bool resultat = grasp->calculateValid(torques_introduced);
                if(resultat){
                    std::cout << "The solution is valid" << std::endl;
                }
                else{
                    std::cout << "The solution is NOT valid" << std::endl;
                }

            }
        }
        num_contact_points = 0;
        num_joints_per_finger = 0;
        
    }
    return 0;
}
