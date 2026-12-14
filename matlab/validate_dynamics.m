% Independent MATLAB re-implementation of the 3-DoF arm (same equations and RK4 as sim.c).
% Run export_reference.py first (writes reference_run.csv), then run this script in MATLAB.
% It prints the max difference between MATLAB and Python joint positions (expected ~1e-9 or smaller).
clear; clc;
D  = readmatrix('reference_run.csv');
t  = D(:,1); u = D(:,2:4); qPy = D(:,5:7);
n  = numel(t); dt = t(2) - t(1);

P.m  = [2.0 1.5 1.0];   P.l = [0.40 0.35 0.25];   P.lc = [0.20 0.175 0.125];
P.I  = [0.030 0.018 0.006];
P.D  = [0.60 0.40 0.20];
P.Fc = [0.50 0.35 0.20];
P.eps = 0.02;  P.g = 9.81;
Kp = [10 6 2.5];  Kd = [3 2 0.5];  tauMax = 120;

q = zeros(3,1); qd = zeros(3,1); qM = zeros(n,3);
for k = 1:n
    qM(k,:) = q';
    [~,~,G] = armModel(q, qd, P);
    tau = G - Kp'.*q - Kd'.*qd + u(k,:)';
    tau = max(min(tau, tauMax), -tauMax);
    k1q = qd;              k1v = armAccel(q, qd, tau, P);
    qt = q + 0.5*dt*k1q;   vt = qd + 0.5*dt*k1v;
    k2q = vt;              k2v = armAccel(qt, vt, tau, P);
    qt = q + 0.5*dt*k2q;   vt = qd + 0.5*dt*k2v;
    k3q = vt;              k3v = armAccel(qt, vt, tau, P);
    qt = q + dt*k3q;       vt = qd + dt*k3v;
    k4q = vt;              k4v = armAccel(qt, vt, tau, P);
    q  = q  + dt/6*(k1q + 2*k2q + 2*k3q + k4q);
    qd = qd + dt/6*(k1v + 2*k2v + 2*k3v + k4v);
end

err = max(abs(qM(:) - qPy(:)));
fprintf('max |q_MATLAB - q_Python| = %.3e rad\n', err);
if err < 1e-6, disp('PASS: MATLAB and Python dynamics agree'); else, disp('FAIL: check parameters'); end
figure; plot(t, qM, '-', t, qPy, '--'); xlabel('time [s]'); ylabel('q [rad]');
title('MATLAB (solid) vs Python (dashed)');

function [M, h, G] = armModel(q, qd, P)
    phi = cumsum(q); om = cumsum(qd); c = cos(phi); s = sin(phi);
    M = zeros(3); h = zeros(3,1); G = zeros(3,1);
    for i = 1:3
        J = zeros(2,3);
        for k = 1:i
            jx = -P.lc(i)*s(i); jy = P.lc(i)*c(i);
            for j = k:i-1
                jx = jx - P.l(j)*s(j); jy = jy + P.l(j)*c(j);
            end
            J(:,k) = [jx; jy];
        end
        ax = -P.lc(i)*c(i)*om(i)^2; ay = -P.lc(i)*s(i)*om(i)^2;
        for j = 1:i-1
            ax = ax - P.l(j)*c(j)*om(j)^2; ay = ay - P.l(j)*s(j)*om(j)^2;
        end
        idx = 1:i;
        M(idx,idx) = M(idx,idx) + P.m(i)*(J(:,idx)'*J(:,idx)) + P.I(i)*ones(i);
        h(idx) = h(idx) + P.m(i)*(J(:,idx)'*[ax; ay]);
        G(idx) = G(idx) + P.m(i)*P.g*J(2,idx)';
    end
end

function qdd = armAccel(q, qd, tau, P)
    [M, h, G] = armModel(q, qd, P);
    r = tau - h - G - P.D'.*qd - P.Fc'.*tanh(qd/P.eps);
    qdd = M \ r;
end
