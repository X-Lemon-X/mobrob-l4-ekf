# Mobile Robots – laboratory 4 – EKF localization


## Introduction

In this assignment, you will investigate how robot localization can be improved using the Extended Kalman Filter (EKF).

This assignment builds upon the previous two laboratories.
You will combine the results of odometry-based and beacon-based localization methods to benefit from sensor fusion.


# Preparation

Before the laboratory session, review the task description and the EKF method.

You should prepare the following:
1. Prepare the motion and observations model equations.
2. Review the necessary components of the EKF.
3. Review the framework for evaluating  robot localization performance.
4. Plan how to determine the required covariance matrices.

# T1. EKF localization

You may choose one of the three task variants, with different levels of difficulty:
1. (simple) Use the velocities from `/joint_states` as control inputs during the prediction phase and `/tag_pose` as the observation during the correction phase.
2. (baseline) Instead of using a simplified observation model, use the actual measurements: distances obtained from `/tag_status`.
3. (harder) In addition to using distances as observation, use `/cmd_vel` inputs as control inputs during the prediction phase.

# T2. Evaluation of localization quality

1. Using the provided files ([ROS bag files](https://kcir.pwr.edu.pl/~jjakubia/l15/lab_localization/)), compare the position estimates obtained using all available methods (your own algorithms the built-in methods, as published in `/tag_pose` and `/odom` topics).
2. Verify the results using either the recorded ROS bag files or experiments with a physical robot.

# T3.(*) Comparison of different EKF approaches

1. Develop one or more additional versions of the EKF algorithm proposed in  T1 and compare their performance.


# Report

The lab report should be a repository including the developed code and the report in the [report/](report/) folder.

The report should contain:
- A description of the implemented EKF algorithm(s), including the formulas used.
- Results of the localization evaluation

Export the code and the report as zip or tar.gz  and submit the archive via eportal.

Note: Keep your submitted repository clean: do not include generated or temporary files or unnecessary binaries.
