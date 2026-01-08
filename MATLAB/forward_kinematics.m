function [T, J] = forward_kinematics(q)

q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4); q5 = q(5); q6 = q(6);

d1 = 103;
a2 = 40.65; b2 = 191;
a3 = 192; b3 = 18.75;
a4 = 69.45;
a5 = 28.65; d5 = -54.55;
a6 = 107.6;

R01 = [cos(q1), 0, sin(q1);
      sin(q1), 0, -cos(q1);
      0, 1, 0];
o01 = [0; 0; d1];

T1 = [R01, o01;
      0, 0, 0, 1];

R12 = [cos(q2), -sin(q2), 0;
      sin(q2), cos(q2), 0;
      0, 0, 1];
o12 = [a2*cos(q2)-b2*sin(q2); a2*sin(q2)+b2*cos(q2); 0];

T2 = [R12, o12;
      0, 0, 0, 1];

R23 = [cos(q3), -sin(q3), 0;
      sin(q3), cos(q3), 0;
      0, 0, 1];
o23 = [a3*cos(q3)-b3*sin(q3); a3*sin(q3)+b3*cos(q3); 0];

T3 = [R23, o23;
      0, 0, 0, 1];

R34 = [cos(q4), 0, -sin(q4);
      sin(q4), 0, cos(q4);
      0, -1, 0];
o34 = [a4*cos(q4); a4*sin(q4); 0];

T4 = [R34, o34;
      0, 0, 0, 1];

R45 = [cos(q5), -sin(q5), 0;
      sin(q5), cos(q5), 0;
      0, 0, 1];
o45 = [a5*cos(q5); a5*sin(q5); d5] ;

T5 = [R45, o45;
      0, 0, 0, 1];

R56 = [1, 0, 0;
       0, cos(q6), -sin(q6);
       0, sin(q6), cos(q6)];
o56 = [a6; 0; 0];

T6 = [R56, o56;
      0, 0, 0, 1];

T = T1*T2*T3*T4*T5*T6;

dT1 = [-sin(q1), 0, cos(q1), 0;
      cos(q1), 0, sin(q1), 0;
      0, 0, 0, 0;
      0, 0, 0, 0];

dT2 = [-sin(q2), -cos(q2), 0, -a2*sin(q2)-b2*cos(q2);
      cos(q2), -sin(q2), 0, a2*cos(q2)-b2*sin(q2);
      0, 0, 0, 0;
      0, 0, 0, 0];

dT3 = [-sin(q3), -cos(q3), 0, -a3*sin(q3)-b3*cos(q3);
      cos(q3), -sin(q3), 0, a3*cos(q3)-b3*sin(q3);
      0, 0, 0, 0;
      0, 0, 0, 0];

dT4 = [-sin(q4), 0, -cos(q4), -a4*sin(q4);
      cos(q4), 0, -sin(q4), a4*cos(q4);
      0, 0, 0, 0;
      0, 0, 0, 0];

dT5 = [-sin(q5), -cos(q5), 0, -a5*sin(q5);
      cos(q5), -sin(q5), 0, a5*cos(q5);
      0, 0, 0, 0;
      0, 0, 0, 0];

dT6 = [0, 0, 0, 0;
       0, -sin(q6), -cos(q6), 0;
       0, cos(q6), -sin(q6), 0;
       0, 0, 0, 0];

Jv1 = dT1*T2*T3*T4*T5*T6;
Jv2 = T1*dT2*T3*T4*T5*T6;
Jv3 = T1*T2*dT3*T4*T5*T6;
Jv4 = T1*T2*T3*dT4*T5*T6;
Jv5 = T1*T2*T3*T4*dT5*T6;
Jv6 = T1*T2*T3*T4*T5*dT6;

Jw1 = [0; 0; 1];
Jw2 = R01*[0; 0; 1];
Jw3 = R01*R12*[0; 0; 1];
Jw4 = R01*R12*R23*[0; 0; 1];
Jw5 = R01*R12*R23*R34*[0; 0; 1];
Jw6 = R01*R12*R23*R34*R45*[1; 0; 0];

J = [Jv1(1:3, 4), Jv2(1:3, 4), Jv3(1:3, 4), Jv4(1:3, 4), Jv5(1:3, 4), Jv6(1:3, 4);
     Jw1, Jw2, Jw3, Jw4, Jw5, Jw6];