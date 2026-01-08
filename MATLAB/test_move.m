clear; clc
q = [0; 30; -50; 20; 0; 0]*pi/180;

[T0, J0] = forward_kinematics(q);

total_time = 10;
dt = 0.005;
time_sequence = 0:dt:total_time; [0, dt, dt*2];
n = length(time_sequence);

p0 = T0(1:3, 4);

angle_sequence = q;

V = [1; 0; 0; 0; 0; 0];

%%
for t = time_sequence(2:end)
    [~, J] = forward_kinematics(q);
    dq = J\(V*dt);
    q = q+dq;
    angle_sequence = [angle_sequence, q];
end

q1_sequence = [time_sequence', angle_sequence(1, :)'];
q2_sequence = [time_sequence', angle_sequence(2, :)'];
q3_sequence = [time_sequence', angle_sequence(3, :)'];
q4_sequence = [time_sequence', angle_sequence(4, :)'];
q5_sequence = [time_sequence', angle_sequence(5, :)'];
q6_sequence = [time_sequence', angle_sequence(6, :)'];