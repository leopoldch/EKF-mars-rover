clear all; close all; clc
load data_ekf.mat;
n=length(t);

z1 = (zm(1,1)*cos(phim(1,1)-d) + zm(1,2)*cos(phim(1,1)+d))/2; 
v1 = (vm(1,1)*cos(phim(1,1)-d) + vm(1,2)*cos(phim(1,1)+d))/2; 

X=[z1;v1;phim(1,1)];

Ac = [0,1,0;0,0,0;0,0,0];
Bc = [0,0;1,0;0,1];

[A, B] = c2d(Ac,Bc,Te);
R1 = [z_std^2, 0;0, v_std^2];
R = [R1,zeros(2,2);zeros(2,2),R1];
P = diag([z_std^2,v_std^2,phi_std^2]);

Xz=zeros(3,n);
Xz(:,1)=X;
Pz=zeros(1,n);
Pv=zeros(1,n);
Pphi=zeros(1,n);
Pz(1)=P(1,1);
Pv(1)=P(2,2);
Pphi(1)=P(3,3);


syms x1 x2 x3 u1 u2 Te_val real
g1 = [ x1 / cos(x3 - d);x2 / cos(x3 - d) ];
g2 = [ x1 / cos(x3 + d);x2 / cos(x3 + d) ];
g = [g1; g2];
g_jacob = jacobian(g, [x1; x2; x3]);

C_func = matlabFunction(g_jacob, 'Vars', {[x1;x2;x3]});
g_func = matlabFunction(g, 'Vars', {[x1;x2;x3]});

C = C_func(X);
K = P * C' / (C * P * C' + R);

Qu = [a_std^2, 0;0, omega_std^2];
Q = B * Qu * B';

for i=2:n
   Y = [zm(i,1); vm(i,1); zm(i,2); vm(i,2)];
   u = [am(i,1); omegam(i,1)];

   X = X + K * (Y - g_func(X));
   P = (eye(3)-K*C)*P*(eye(3)-K*C)' + K*R*K';

   Xz(:,i) = X;
   Pz(i) = P(1,1);
   Pv(i) = P(2,2);
   Pphi(i) = P(3,3);


   X = A*X+B*u
   P = A*P*A' + Q;

   C = C_func(X);
   K = P*C'*inv(C*P*C' + R);
end

figure;
subplot(2,1,1);
plot(t, Xz(1,:), 'b', t, z, 'k'); hold on;
ylabel('Position z');
title('Estimations et valeurs vraies');
legend('Estimation de z', 'Valeur mesurée de z');

subplot(2,1,2);
plot(t, Xz(2,:), 'b', t, v, 'k'); hold on;
ylabel('Vitesse v');
legend('Estimation de v', 'Valeur mesurée de v');

figure;
subplot(2,1,1);
plot(t, Xz(1,:)'-z, 'b'); hold on;
plot(t, 3*sqrt(Pz), 'r', t, -3*sqrt(Pz), 'r');
ylabel('Erreur sur z');
ylim([-30,30]);
title('Erreurs d''estimation et intervalles de confiance');
legend('Erreur sur z', 'Borne ±3σ');

subplot(2,1,2);
plot(t, Xz(2,:)'-v, 'b'); hold on;
plot(t, 3*sqrt(Pv), 'r', t, -3*sqrt(Pv), 'r');
ylabel('Erreur sur v');
ylim([-0.5,0.5]);
legend('Erreur sur v', 'Borne ±3σ');

