% 1. تعريف المتغيرات الفيزيائية للروبوت والـ PID
Kp = 150; Ki = 5; Kd = 20;
I = 0.006; M = 0.4; g = 9.81; L = 0.075;

% 2. حساب المعادلات الرياضية للنظام (Closed-Loop)
s = tf('s');
G_plant = 1 / (I*s^2 - M*g*L);
C_pid = Kp + Ki/s + (Kd*s)/(0.001*s + 1);
T = feedback(C_pid * G_plant, 1);

% 3. أمر الرسم المباشر
figure('Color','w');
step(T, 0.05);
grid on;
title('Balanced Robot - Op-Amp PID Step Response');