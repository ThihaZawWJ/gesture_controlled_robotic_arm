d1 = 100;

for q1=pi/4*1:8
a11 = [cos(q1), -sin(q1), 0, 0; 
      sin(q1), cos(q1), 0, 0; 
      0, 0, 1, 0; 
      0, 0, 0, 1];
a12 = [1 0 0 0; 
      0 1 0 0; 
      0 0 1 d1; 
      0 0 0 1];
a13 = [1, 0, 0, 0; 
      0, cos(pi/2), -sin(pi/2), 0;
      0, sin(pi/2), cos(pi/2), 0;
      0, 0, 0, 1];
A1_check = a11*a12*a13;

A1 = [cos(q1), 0, sin(q1), 0;
      sin(q1), 0, -cos(q1), 0;
      0, 1, 0, d1;
      0, 0, 0, 1];
sum(sum(round(A1_check, 3)==round(A1, 3)))
end
%%

a2 = 15; b2 = 35;

for q2=pi/4*1:8
a21 = [cos(q2), -sin(q2), 0, 0; 
      sin(q2), cos(q2), 0, 0; 
      0, 0, 1, 0; 
      0, 0, 0, 1];
a22 = [1, 0, 0, a2;
       0, 1, 0, b2;
       0, 0, 1, 0;
       0, 0, 0, 1];

A2_check = a21*a22;

A2 = [cos(q2), -sin(q2), 0, a2*cos(q2)-b2*sin(q2);
      sin(q2), cos(q2), 0, a2*sin(q2)+b2*cos(q2);
      0, 0, 1, 0;
      0, 0, 0, 1];
sum(sum(round(A2_check, 3)==round(A2, 3)))
end

%%

a3 = 54; b3 = 77;

for q3 = pi/4*1:8

a31 = [cos(q3), -sin(q3), 0, 0; 
      sin(q3), cos(q3), 0, 0; 
      0, 0, 1, 0; 
      0, 0, 0, 1];
a32 = [1, 0, 0, a3;
       0, 1, 0, b3;
       0, 0, 1, 0;
       0, 0, 0, 1];

A3_check = a31*a32;

A3 = [cos(q3), -sin(q3), 0, a3*cos(q3)-b3*sin(q3);
      sin(q3), cos(q3), 0, a3*sin(q3)+b3*cos(q3);
      0, 0, 1, 0;
      0, 0, 0, 1];

sum(sum(round(A3_check, 3)==round(A3, 3)))
end

%%

a4 = 54;

for q4 = pi/4 *1:8

a41 = [cos(q4), -sin(q4), 0, 0; 
      sin(q4), cos(q4), 0, 0; 
      0, 0, 1, 0; 
      0, 0, 0, 1];
a42 = [1, 0, 0, 0;
       0, cos(-pi/2), -sin(-pi/2), 0;
       0, sin(-pi/2), cos(-pi/2), 0;
       0, 0, 0, 1];

a43 = [1, 0, 0, a4;
       0, 1, 0, 0;
       0, 0, 1, 0;
       0, 0, 0, 1];

A4_check = a41*a42*a43;

A4 = [cos(q4), 0, -sin(q4), a4*cos(q4);
      sin(q4), 0, cos(q4), a4*sin(q4);
      0, -1, 0, 0;
      0, 0, 0, 1];

sum(sum(round(A4_check, 3)==round(A4, 3)))
end

%%

a5 = 32; d5 = 20;

for q5 = pi/4 *1:8

a51 = [cos(q5), -sin(q5), 0, 0; 
      sin(q5), cos(q5), 0, 0; 
      0, 0, 1, 0; 
      0, 0, 0, 1];

a52 = [1, 0, 0, a5;
       0, 1, 0, 0;
       0, 0, 1, -d5;
       0, 0, 0, 1];

A5_check = a51*a52;

A5 = [cos(q5), -sin(q5), 0, a5*cos(q5);
      sin(q5), cos(q5), 0, a5*sin(q5);
      0, 0, 1, -d5;
      0, 0, 0, 1];

sum(sum(round(A5_check, 3)==round(A5, 3)))
end

%%

a6 = 13;

for q6 = pi/4 *1:8

a61 = [1, 0, 0, 0;
       0, cos(q6), -sin(q6), 0;
       0, sin(q6), cos(q6), 0;
       0, 0, 0, 1];

a62 = [1, 0, 0, a6;
       0, 1, 0, 0;
       0, 0, 1, 0;
       0, 0, 0, 1];

A6_check = a61*a62;

A6 = [1, 0, 0, a6;
       0, cos(q6), -sin(q6), 0;
       0, sin(q6), cos(q6), 0;
       0, 0, 0, 1];

sum(sum(round(A6_check, 3)==round(A6, 3)))
end