# Instructions to Execute the Project

## Requirements
Ubuntu 20.04 with pre-installed tools:  
* CARLA simulator 0.9.9.4  
* NICE DCV Server  
* C++  
* Git  
* OpenCV  
* CMake and Make
* VSCode
* Eigen Library for C++
* Point Cloud Library
* Python 3 and Pip
* ROS

## Step-by-step guide

1. Clone the project repository to your local machine using the following command:
    ```bash
    git clone https://github.com/karolcymerys/udacity-self-driving-cars-scan-matching-localization.git
   ```

2. Navigate to the root directory of cloned repository:  
    ```bash
    cd udacity-self-driving-cars-scan-matching-localization
    ```

3. Install **LibCarla**:  
    ```bash
    chmod +x make-libcarla-install.sh
    ./make-libcarla-install.sh
    ```

4. Compile the project using the following commands:

    ```bash
    cmake .
    make
    ```

5. Open a new Terminal tab, go to `udacity-self-driving-cars-scan-matching-localization` and execute the following command to start the simulator:  

    ```bash
   cd udacity-self-driving-cars-scan-matching-localization
    ./run_carla.sh
    ```  

6. In first terminal tab, execute the following to run the project:
    ```bash
    ./cloud_loc 
    ```

If you encounter core dump on start up, just rerun and try again. Crash doesn't happen more than a couple of times. 

## Additional Notes
* This project is solution for project #3 of Udacity Self Driving Car Nanodegree Program.
* Starter code can be found at [nd0013_cd2693_Exercise_Starter_Code](https://github.com/udacity/nd0013_cd2693_Exercise_Starter_Code/tree/main/Lesson_7_Project_Scan_Matching_Localization/c3-project)
* As part of this project following files were modified:
  * `c3-main.cpp`
  * `helper.h`

# Result

Here is a solution of the running project.

![a glimpse of the running project](./assets/solution.png)
