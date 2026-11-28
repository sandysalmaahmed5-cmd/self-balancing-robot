%% ========================================================================
%      TWO-WHEEL SELF BALANCING ROBOT
%      COMPLETE CONTROL SYSTEM ANALYSIS (UPDATED WITH AUTO-TUNING)
%
%      1. Physical Modeling
%      2. Transfer Function (Fixed Order)
%      3. Stability Analysis
%      4. Root Locus
%      5. Bode Plot
%      6. Step Response
%      7. Time Domain Specifications
%      8. Damping Ratio & Natural Frequency
%      9. PID Controller Design & P/PI/PID Comparison (AUTO-TUNED)
%     10. Closed Loop Analysis
%     11. Performance Comparison
%
% ========================================================================

clear;
clc;
close all;

%% ========================================================================
% 1. PHYSICAL PARAMETERS
%% ========================================================================

M = 0.4;          % Robot body mass [kg]
m = 0.05;         % Wheel mass [kg]
r = 0.033;        % Wheel radius [m]
L = 0.075;        % COM distance [m]
g = 9.81;         % Gravity [m/s^2]

b = 0.02;         % Viscous damping coefficient

fprintf('\n');
fprintf('========================================================\n');
fprintf('         TWO-WHEEL SELF BALANCING ROBOT\n');
fprintf('========================================================\n');

%% ========================================================================
% 2. MOMENTS OF INERTIA
%% ========================================================================

Iw = 0.5 * m * r^2;
Ib = M * L^2;

fprintf('\nPHYSICAL PARAMETERS\n');
fprintf('--------------------------------------------------------\n');

fprintf('Body Mass (M)              = %.4f kg\n', M);
fprintf('Wheel Mass (m)             = %.4f kg\n', m);
fprintf('Wheel Radius (r)           = %.4f m\n', r);
fprintf('COM Distance (L)           = %.4f m\n', L);
fprintf('Wheel Inertia (Iw)         = %.6f kg.m^2\n', Iw);
fprintf('Body Inertia (Ib)          = %.6f kg.m^2\n', Ib);
fprintf('Damping Coefficient (b)    = %.4f\n', b);

%% ========================================================================
% 3. SYSTEM COEFFICIENTS
%% ========================================================================

alpha = M + 2*m + (2*Iw/r^2);
beta  = M * L;
gamma = Ib + M*L^2;

Delta = alpha*gamma - beta^2;

fprintf('\nSYSTEM COEFFICIENTS\n');
fprintf('--------------------------------------------------------\n');

fprintf('alpha = %.6f\n', alpha);
fprintf('beta  = %.6f\n', beta);
fprintf('gamma = %.6f\n', gamma);
fprintf('Delta = %.6f\n', Delta);

%% ========================================================================
% 4. OPEN LOOP TRANSFER FUNCTION (FIXED)
%
%                  beta
% G(s) = ----------------------------------
%        Delta*s^2 + b*s - M*g*L
%
%% ========================================================================

num_G = [beta];
den_G = [Delta b -(M*g*L)];

G = tf(num_G, den_G);

fprintf('\n');
fprintf('========================================================\n');
fprintf('         OPEN LOOP TRANSFER FUNCTION\n');
fprintf('========================================================\n\n');

disp(G);

%% ========================================================================
% 5. OPEN LOOP POLES & ZEROS
%% ========================================================================

p = pole(G);
z = zero(G);

fprintf('\nOPEN LOOP POLES\n');
fprintf('--------------------------------------------------------\n');

for i = 1:length(p)

    if imag(p(i)) == 0
        fprintf('Pole %d = %.5f', i, real(p(i)));
    else
        fprintf('Pole %d = %.5f + %.5fi', ...
            i, real(p(i)), imag(p(i)));
    end

    if real(p(i)) > 0
        fprintf('   --> UNSTABLE\n');
    elseif real(p(i)) < 0
        fprintf('   --> STABLE\n');
    else
        fprintf('   --> MARGINAL\n');
    end
end

fprintf('\nOPEN LOOP ZEROS\n');
fprintf('--------------------------------------------------------\n');

if isempty(z)
    fprintf('No Open Loop Zeros\n');
else
    for i = 1:length(z)
        fprintf('Zero %d = %.5f\n', i, z(i));
    end
end

%% ========================================================================
% 6. OPEN LOOP STABILITY ANALYSIS
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         OPEN LOOP STABILITY ANALYSIS\n');
fprintf('========================================================\n');

unstable_open = sum(real(p) > 0);

if unstable_open > 0
    fprintf('\nSYSTEM STATUS : UNSTABLE\n');
    fprintf('Right Half Plane Poles = %d\n', unstable_open);
elseif any(real(p) == 0)
    fprintf('\nSYSTEM STATUS : MARGINALLY STABLE\n');
else
    fprintf('\nSYSTEM STATUS : STABLE\n');
end

%% ========================================================================
% 7. ROOT LOCUS
%% ========================================================================

figure('Color','w','Name','Root Locus - Open Loop');
rlocus(G);
title('ROOT LOCUS - OPEN LOOP SYSTEM', 'FontSize',12,'FontWeight','bold');
xlabel('Real Axis'); ylabel('Imaginary Axis');
grid on; sgrid;
xline(0,'r--','Stability Boundary', 'LineWidth',1.5);

%% ========================================================================
% 8. POLE ZERO MAP
%% ========================================================================

figure('Color','w','Name','Pole-Zero Map');
pzmap(G);
title('POLE-ZERO MAP', 'FontSize',12,'FontWeight','bold');
grid on; sgrid;
xline(0,'r--','Stability Boundary', 'LineWidth',1.5);

%% ========================================================================
% 9. OPEN LOOP STEP RESPONSE
%% ========================================================================

figure('Color','w','Name','Open Loop Step Response');
step(G);
title('OPEN LOOP STEP RESPONSE', 'FontSize',12,'FontWeight','bold');
grid on;

%% ========================================================================
% 10. BODE PLOT
%% ========================================================================

figure('Color','w','Name','Bode Plot - Open Loop');
bode(G);
title('BODE PLOT - OPEN LOOP', 'FontSize',12,'FontWeight','bold');
grid on;

%% ========================================================================
% 11. GAIN & PHASE MARGIN
%% ========================================================================

figure('Color','w','Name','Gain & Phase Margin');
margin(G);
title('GAIN & PHASE MARGIN', 'FontSize',12,'FontWeight','bold');
grid on;

%% ========================================================================
% 12. OPEN LOOP PERFORMANCE
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         OPEN LOOP PERFORMANCE\n');
fprintf('========================================================\n');

try
    info_open = stepinfo(G);
    fprintf('\nRise Time      Tr = %.5f sec\n', info_open.RiseTime);
    fprintf('Settling Time  Ts = %.5f sec\n', info_open.SettlingTime);
    fprintf('Peak Time      Tp = %.5f sec\n', info_open.PeakTime);
    fprintf('Overshoot      Mp = %.5f %%\n', info_open.Overshoot);
catch
    fprintf('\nOpen loop step response is unstable (Blows up exponentially).\n');
end

%% ========================================================================
% 13. DAMPING RATIO & NATURAL FREQUENCY
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         DAMPING & NATURAL FREQUENCY\n');
fprintf('========================================================\n');

[wn,zeta,poles] = damp(G);
fprintf('\n');
for i = 1:length(poles)
    fprintf('Mode %d\n', i);
    fprintf('---------------------------------\n');
    fprintf('Pole = %.5f + %.5fi\n', real(poles(i)), imag(poles(i)));
    fprintf('Natural Freq wn = %.5f rad/s\n', wn(i));
    fprintf('Damping Ratio z = %.5f\n\n', zeta(i));
end

%% ========================================================================
% 14. PID CONTROLLER DESIGN & COMPARISON (UPDATED WITH AUTO-TUNING)
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         CONTROLLER DESIGN (P vs PI vs PID)\n');
fprintf('========================================================\n');

% حساب قيم الكسب تلقائياً وبذكاء باستخدام أمر pidtune بناءً على دالة النظام G
fprintf('\nRunning Auto-Tuning for PID Controller...\n');
[C_PID, info_tune] = pidtune(G, 'PID');

% استخراج القيم المحسوبة لتطبيقها على بقية التحليلات
Kp = C_PID.Kp;
Ki = C_PID.Ki;
Kd = C_PID.Kd;

% بناء متحكمات الـ P والـ PI بناءً على نفس أرقام التيوننج للمقارنة الجرافيكية
C_P   = pid(Kp, 0, 0);       % P Controller فقط
C_PI  = pid(Kp, Ki, 0);      % PI Controller

% حساب الأنظمة المغلقة (Closed-Loop) لكل نوع متحكم
T_P   = feedback(C_P*G, 1);
T_PI  = feedback(C_PI*G, 1);
T_PID = feedback(C_PID*G, 1);

fprintf('\nControllers Auto-Tuned successfully with:\n');
fprintf('Kp = %.4f, Ki = %.4f, Kd = %.4f\n', Kp, Ki, Kd);

% رسم المقارنة في جراف واحد للتوضيح
figure('Color','w','Name','Controller Comparison: P vs PI vs PID');
hold on;
step(T_P, 'r--', 1.5);        % لون أحمر متقطع للـ P
step(T_PI, 'b-.', 1.5);       % لون أزرق نقطة وشحطة للـ PI
step(T_PID, 'g-', 2);         % لون أخضر خط سميك مستمر للـ PID الكامل
title('STEP RESPONSE COMPARISON (P vs PI vs PID)', 'FontSize',12,'FontWeight','bold');
xlabel('Time (seconds)');
ylabel('Amplitude (Angle)');
legend('P Controller Only', 'PI Controller', 'PID Controller', 'Location', 'Best');
grid on;
hold off;

%% ========================================================================
% 15. CLOSED LOOP SYSTEM (ASSIGNING PID FOR FURTHER ANALYSIS)
%% ========================================================================

T = T_PID; % إكمال باقي التحليل على نظام الـ PID التلقائي الكامل

%% ========================================================================
% 16. CLOSED LOOP POLES
%% ========================================================================

pc = pole(T);

fprintf('\n');
fprintf('========================================================\n');
fprintf('         CLOSED LOOP POLES (PID)\n');
fprintf('========================================================\n');
disp(pc);

%% ========================================================================
% 17. CLOSED LOOP STABILITY
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         CLOSED LOOP STABILITY\n');
fprintf('========================================================\n');

unstable_closed = sum(real(pc) > 0);

if unstable_closed > 0
    fprintf('\nCLOSED LOOP STATUS : UNSTABLE\n');
else
    fprintf('\nCLOSED LOOP STATUS : STABLE\n');
end

%% ========================================================================
% 18. CLOSED LOOP ROOT LOCUS
%% ========================================================================

figure('Color','w','Name','Root Locus with PID');
rlocus(C_PID*G);
title('ROOT LOCUS WITH PID CONTROLLER', 'FontSize',12,'FontWeight','bold');
grid on; sgrid;
xline(0,'r--','Stability Boundary', 'LineWidth',1.5);

%% ========================================================================
% 19. CLOSED LOOP STEP RESPONSE
%% ========================================================================

figure('Color','w','Name','Closed Loop Step Response (PID)');
step(T);
title('CLOSED LOOP STEP RESPONSE WITH PID', 'FontSize',12,'FontWeight','bold');
grid on;

%% ========================================================================
% 20. CLOSED LOOP BODE PLOT
%% ========================================================================

figure('Color','w','Name','Closed Loop Bode Plot');
bode(T);
title('CLOSED LOOP BODE PLOT', 'FontSize',12,'FontWeight','bold');
grid on;

%% ========================================================================
% 21. CLOSED LOOP PERFORMANCE
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         CLOSED LOOP PERFORMANCE (PID)\n');
fprintf('========================================================\n');

info_closed = stepinfo(T);

fprintf('\nRise Time      Tr = %.5f sec\n', info_closed.RiseTime);
fprintf('Settling Time  Ts = %.5f sec\n', info_closed.SettlingTime);
fprintf('Peak Time      Tp = %.5f sec\n', info_closed.PeakTime);
fprintf('Overshoot      Mp = %.5f %%\n', info_closed.Overshoot);

%% ========================================================================
% 22. CLOSED LOOP DAMPING
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         CLOSED LOOP DAMPING\n');
fprintf('========================================================\n');

[wnc,zetac,polesc] = damp(T);
fprintf('\n');
for i = 1:length(polesc)
    fprintf('Mode %d\n', i);
    fprintf('---------------------------------\n');
    fprintf('Pole            = %.5f + %.5fi\n', real(polesc(i)), imag(polesc(i)));
    fprintf('Natural Freq wn = %.5f rad/s\n', wnc(i));
    fprintf('Damping Ratio z = %.5f\n\n', zetac(i));
end

%% ========================================================================
% 23. PERFORMANCE COMPARISON
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('         PERFORMANCE COMPARISON\n');
fprintf('========================================================\n');

fprintf('\n%-25s %-15s %-15s\n', 'PARAMETER','OPEN LOOP','CLOSED LOOP');
fprintf('--------------------------------------------------------------\n');

try
    fprintf('%-25s %-15.5f %-15.5f\n', 'Rise Time', info_open.RiseTime, info_closed.RiseTime);
    fprintf('%-25s %-15.5f %-15.5f\n', 'Settling Time', info_open.SettlingTime, info_closed.SettlingTime);
    fprintf('%-25s %-15.5f %-15.5f\n', 'Peak Time', info_open.PeakTime, info_closed.PeakTime);
    fprintf('%-25s %-15.5f %-15.5f\n', 'Overshoot (%)', info_open.Overshoot, info_closed.Overshoot);
catch
    fprintf('%-25s %-15s %-15.5f\n', 'Rise Time', 'Unstable', info_closed.RiseTime);
    fprintf('%-25s %-15s %-15.5f\n', 'Settling Time', 'Unstable', info_closed.SettlingTime);
    fprintf('%-25s %-15s %-15.5f\n', 'Peak Time', 'Unstable', info_closed.PeakTime);
    fprintf('%-25s %-15s %-15.5f\n', 'Overshoot (%)', 'Unstable', info_closed.Overshoot);
end

%% ========================================================================
% 24. FINAL SUMMARY
%% ========================================================================

fprintf('\n');
fprintf('========================================================\n');
fprintf('                     FINAL SUMMARY\n');
fprintf('========================================================\n');

fprintf('\nOpen Loop Poles        = %d\n', length(p));
fprintf('Open Loop Zeros        = %d\n', length(z));
fprintf('Unstable Open Poles    = %d\n', unstable_open);
fprintf('Unstable Closed Poles  = %d\n', unstable_closed);

fprintf('\nAuto-Tuned PID Parameters:\n');
fprintf('Kp = %.4f\n', Kp);
fprintf('Ki = %.4f\n', Ki);
fprintf('Kd = %.4f\n', Kd);

fprintf('\nClosed Loop Stable = %s\n', mat2str(all(real(pc)<0)));
fprintf('\n========================================================\n');
fprintf('                 END OF SIMULATION\n');
fprintf('========================================================\n');