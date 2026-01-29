# Grasp optimization

The aim of this program is to optimize a grasp performed using a robot.

## Introduction
First, it is required to provide initial information about the grasp that is aimed to optimize:
- Number of fingers involved in the grasp.
- Number of joints per finger.
- Minimum torque for all the joints of all the fingers, assuming all joints have the same minimum torque.
- Maximum torque for all the joints of all the fingers, assuming all joints have the same maximum torque.
- Transformation matrices of the finger contact points with respect to the base of the hand frame.
- Transformation matrix of the object with respect to the base of the hand frame.
- Jacobian matrices for each finger.
- Static Friction Coefficient between the fingers and the object it is assumed to be the same for all contact points.
- Object mass [kg].

Some assumtions that are made:
- Each finger involved in the grasping contributes with only one contact point, not as a contact surface.
- The object is considered to be a rigid body.
- The object is convex. It will work also on non convex objects depending on the fingers pose. This assumption is imposed when computing the relative motion of the object based on the contact points.

Finally, the program will return both a set of all the torques combinations that guarantee an stable grasp.
And the most optimal set of torques, there are several objective functions depending on what is aimed to optimize.

## Step by step initial instructions

### Step 1: Install the necesary requirements

To build this library, the following dependencies are required:

- [**CMake**](https://www.cmake.org)
- [**Eigen**](https://eigen.tuxfamily.org/index.php?title=Main_Page)

Optional (Recommended)
- [**OpenMP**](https://www.openmp.org/). It allows to run the optimization process in several threads automatically, thus it speeds up the execution.


### Step 3: Build

To compile the project: first, create a build directory and execute the command cmake:

```bash
$ mkdir build
$ cd build
$ cmake ../
```
Then execute the command:

```bash
$ make
```

### Step 3: Testing
An example has been created to run it:

```bash
$ ./example_grasp
```
This example allows you to introduce the initial grasp parameters and finds all the torque combinations that will guarantee an stable grasp.
These solutions are displayed onto the console alongside the most optimal solution.
Additionally, in the folder conf/grasp_result a yaml file will be written and it contains all the torque combinations.

The example contains default parameters in case you want to test the program.

#### Introduce the initial grasp parameters
There are 3 ways to introduce the initial grasp parameters:
- Manually through the terminal.
- Partially manually and partially through a YAML file.
- From a yaml file

## Code Structure

The code can be divided in three parts.

**1 - Processing of the initial parameters**

In order to generate the grasp matrix, calculate the pseudoinverse of the transposed jacobian and compute the friction force direction of each contact point.

  - *setUp()*. Global method that handles the processing of the parameters, calls if needed all the other methods in this part.
  - *getConfDirectory()*. Obtains the directory of the conf folder. Used for reading/writting YAML files.
  - *readConfigurationFile()*. Reads the grasp configuration YAML file and store its values.
  - *pseudoInverse()*. Computes the pseudoinverse of a matrix through SVD.
  - *computeGraspMatrix()*. Computes the grasp matrix including all contact points
  - *computeRelativeMotion()*. Computes the relative motion of the object.
  - *computeFrictionForcesDirection()*. Computes the friction force direction of each contact point.
  - *printVariables()*. Prints the grasp variables

**2 - Calculating all possible solutions**

First a method, *calculateSolutions()*, iterates through all the possible torque combinations and for each one calls the method *calculateValid()* that returns true if the torques guarantee an stable grasp or false otherwise.

All possible solutions are then stored in the class variable *torque_solutions* and written in a YAML file using the method *saveToYAML()*.

**3 - Finding the most optimal solution**

The *optimize()* method iterates through the class variable *torque_solutions* and returns the most optimal set of torques depending on the optimization method selected.
