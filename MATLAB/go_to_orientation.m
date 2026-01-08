clear; clc
q = [0, 45, -60, 15, 0, 0]*pi/180;

[T0, J0] = forward_kinematics(q);

dt = 0.005;
total_time = 10;
time_sequence = 0:dt:total_time;
n = length(time_sequence);

position_0 = T0(1:3, 4);

% Fixed position
eef_positions = position_0 + time_sequence.*[0; 0; 0];

%eef_orientations = [pi/4*sin(2*pi/10)*time_sequence; 
%                    time_sequence*0; 
%                    pi/4*sin(2*pi/10)*time_sequence];
% eef_rpy_array = [pi/2*sin(2*pi/10*time_sequence);
%                  pi/4*sin(2*pi/10*time_sequence);
%                  pi/4*sin(2*pi/10*time_sequence)];

% eef_ypr_array = [pi/4/5*(0:dt:5), pi/4*ones(1, size(5+dt:dt:10, 2));
%                  0*(0:dt:5), pi/4/5*(5+dt:dt:10) - pi/4;
%                  0*time_sequence];

% eef_ypr_array = [pi/2/10*time_sequence;
%                  -pi/4/10*time_sequence;
%                  0*time_sequence];

eef_ypr_array = [linspace(0, 45*pi/180, n/3), linspace(45*pi/180, 45*pi/180, n/3), ...
                 linspace(45*pi/180, 45*pi/180, n/3);
                 linspace(0, 0, n/3), linspace(0, 30*pi/180, n/3), ...
                 linspace(30*pi/180, 30*pi/180, n/3),;
                 linspace(0, 0, n/3), linspace(0, 0, n/3), ...
                 linspace(0, 45*pi/180, n/3)];

eef_pose_array = [eef_positions; eef_ypr_array];

angle_sequence = q;

current_time = 0;
p0 = eef_pose_array(:, 1);
for p = eef_pose_array(:, 2:end)
    [T, J] = forward_kinematics(q);
    current_yaw = atan2(T(2,1), T(1,1));
    dX = [(p(1:3) - p0(1:3)); 0; 0; (p(4)-current_yaw)];
    dq = J\dX;
    q = q+dq';
    
    [T, ~] = forward_kinematics(q);
    current_pitch = asin(-T(3,1));
    dX = [0; 0; 0; 0; (p(5)-current_pitch); 0];
    dq = J\dX;
    q = q+dq';

    [T, ~] = forward_kinematics(q);
    current_roll = atan2(T(3,2), T(3,3));
    dX = [0; 0; 0; (p(6)-current_roll); 0; 0];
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