function q = move_to(q, target)

position_resolution = 0.1;
angle_resolution = 0.1*pi/180;

[T0, J] = forward_kinematics(q);
p0 = T0(1:3, 4);
while(norm(target(1:3) - p0) > position_resolution)
    dX = [(target(1:3)-p0(1:3))/10; 0; 0; 0];
    dq = J\(dX);
    q = q + dq;

    [T0, J] = forward_kinematics(q);
    p0 = T0(1:3, 4);
end

[T0, J] = forward_kinematics(q);
yaw0 = atan2(T0(2,1), T0(1,1));
pitch0 = asin(-T0(3,1));
roll0 = atan2(T0(3,2), T0(3,3));

dyaw = target(4) - yaw0;
dpitch = target(5) - pitch0;
droll = target(6) - roll0;

n =2000;
for i=1:n
    [~, J] = forward_kinematics(q);
    dX = [0; 0; 0; 0; 0; dyaw/n];
    dq = J\(dX);
    q = q + dq;
end

for i=1:n
    [~, J] = forward_kinematics(q);
    dX = [0; 0; 0; 0; dpitch/n; 0];
    dq = J\(dX);
    q = q + dq;
end

for i=1:n
    [~, J] = forward_kinematics(q);
    dX = [0; 0; 0; droll/n; 0; 0];
    dq = J\(dX);
    q = q + dq;
end

% [T0, J] = forward_kinematics(q);
% yaw0 = atan2(T0(2,1), T0(1,1));
% while(abs(target_pose(4)-yaw0) > angle_resolution)
%     dX = [0; 0; 0; 0; 0; (target_pose(4)-yaw0)/200];
%     dq = J\(dX);
%     q = q + dq;
% 
%     [T0, J] = forward_kinematics(q);
%     yaw0 = atan2(T0(2,1), T0(1,1));
% end
% 
% 
% [T0, J] = forward_kinematics(q);
% pitch0 = asin(-T0(3,1));
% while(abs(target_pose(5)-pitch0) > angle_resolution)
%     dX = [0; 0; 0; 0; (target_pose(5)-pitch0)/200; 0];
%     dq = J\(dX);
%     q = q + dq;
% 
%     [T0, J] = forward_kinematics(q);
%     pitch0 = asin(-T0(3,1));
% end
% 
% 
% [T0, J] = forward_kinematics(q);
% roll0 = atan2(T0(3,2), T0(3,3));
% while(abs(target_pose(6)-roll0) > angle_resolution)
%     dX = [0; 0; 0; (target_pose(6)-roll0)/200; 0; 0];
%     dq = J\(dX);
%     q = q + dq;
% 
%     [T0, J] = forward_kinematics(q);
%     roll0 = atan2(T0(3,2), T0(3,3));
% end

end