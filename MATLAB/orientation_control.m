clear; clc
q = [0, 0, 0, 0, 0, 0];

[T0, J0] = forward_kinematics(q);

dt = 0.005;
total_time = 10;
time_sequence = 0:dt:total_time;

position_0 = T0(1:3, 4);
r = 100;

% Fixed position
eef_positions = position_0 + time_sequence.*[0; 0; 0];

%eef_orientations = [pi/4*sin(2*pi/10)*time_sequence; 
%                    time_sequence*0; 
%                    pi/4*sin(2*pi/10)*time_sequence];
eef_orientations = [pi/2*time_sequence;
                   time_sequence*0;
                   pi/2*time_sequence];

eef_pose_array = [eef_positions; eef_orientations];

angle_sequence = q;

current_time = 0;
p0 = eef_pose_array(:, 1);
for p = eef_pose_array(:, 2:end)
    [~, J] = forward_kinematics(q);
    dX = p - p0;
    %dX = [(p(1:3)) - p0(1:3); 2*pi/10*dt; 0; 0];
    dq = J\dX;
    q = q+dq';
    angle_sequence = [angle_sequence; q];
    p0 = p;

    current_time = current_time + dt;
end

q1_sequence = [time_sequence', angle_sequence(:, 1)];
q2_sequence = [time_sequence', angle_sequence(:, 2)];
q3_sequence = [time_sequence', angle_sequence(:, 3)];
q4_sequence = [time_sequence', angle_sequence(:, 4)];
q5_sequence = [time_sequence', angle_sequence(:, 5)];
q6_sequence = [time_sequence', angle_sequence(:, 6)];