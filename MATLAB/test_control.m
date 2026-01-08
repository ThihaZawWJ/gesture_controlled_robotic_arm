clear; clc
q = [0, 30, -50, 20, 0, 0]*pi/180;
q = [0, 30, 0, -30, 0, 0]*pi/180;

[T0, J0] = forward_kinematics(q);

total_time = 10;
dt = 0.005;
time_sequence = 0:dt:total_time; [0, dt, dt*2];
n = length(time_sequence);

p0 = T0(1:3, 4);
r = 80;

% Circle x-z
%points = p0 - [r; 0; 0] + [r*cos(2*pi/10*time_sequence); 
%                           0*time_sequence; r*sin(2*pi/10*time_sequence)];

% Circle y-z
points = p0 - [0; 0; r] + [0*time_sequence; -r*sin(2*pi/10*time_sequence);
                           -r*cos(2*pi/10*time_sequence); ];

% points = p0 + [linspace(0, 100, n/4), linspace(100, 100, n/4), ...
%                linspace(100, 0, n/4), linspace(0, 0, n/4);
%                linspace(0, 0, n/4), linspace(0, 0, n/4), ...
%                linspace(0, 0, n/4), linspace(0, 0, n/4);
%                linspace(0, 0, n/4), linspace(0, 100, n/4), ...
%                linspace(100, 100, n/4), linspace(100, 0, n/4);];

angle_sequence = q;

for p = points(:, 2:end)
    [~, J] = forward_kinematics(q);
    dX = [(p - p0); 0; 0; 0];
    dq = J\dX;
    q = q+dq';
    angle_sequence = [angle_sequence; q];
    p0 = p;
end

q1_sequence = [time_sequence', angle_sequence(:, 1)];
q2_sequence = [time_sequence', angle_sequence(:, 2)];
q3_sequence = [time_sequence', angle_sequence(:, 3)];
q4_sequence = [time_sequence', angle_sequence(:, 4)];
q5_sequence = [time_sequence', angle_sequence(:, 5)];
q6_sequence = [time_sequence', angle_sequence(:, 6)];