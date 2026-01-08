Last Updated on 12/12/2025

This project is from MAE 494 Group 1 of Fall 2025 academic semester
Team members are
Thiha Zaw,          thihazaw@buffalo.edu, thihazaw.wj@gmail.com
Katelyn Churakos,   kmchurak@buffalo.edu
Thaw Dar San,       thawdars@buffalo.edu
MD Hossain,         mphossai@buffalo.edu


Run "test_control.m", and then run "robot494_Simscape_simulation.slx" to 
see simulink-Simscape simulation model of the robot.

"robot494_kinemtaics_model.slx" is the pure simscape model of the robot.

"forward_kinematics.m" is for solving forward kinematics and Jacobian matrix
of any given configuration of joint spaces (a 6x1 vector of 6 joints).

"move.m" is for moving the robot's end-effector linearly in x, y, z axes
as well as to rotate along the x, y, z axes.

"move_to.m" is for solving inverse kinematics numerically by using inverse
Jacobian numerical solution. input for that function should be 6x1 vector
of x, y, z coordinates and x, y, z rotations.

See examples from "test_move.m" and "test_move_to.m" to know how to utilize
those functions.