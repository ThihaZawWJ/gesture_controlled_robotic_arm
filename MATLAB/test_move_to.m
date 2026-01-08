clear; clc

q = [0; 0; 0; 0; 0; 0]*pi/180;

target_pose = [200; 200; 100; 0; pi/2; 0];
q = move_to(q, target_pose);
[T, ~]=forward_kinematics(q)