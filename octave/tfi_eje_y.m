%% TFI Sistemas de Control I - Control de posicion del eje Y de la Bambu Lab A1
% Rojas, Facundo - Sanchez Oliveto, Juan Cruz

close all; clear all; clc;
pkg load control;

s = tf('s');

%% Parametros
m = 1.0;              % masa de la cama (kg)
r = 0.040/(2*pi);     % radio de la polea (m)
% Motor Portescap 25GST2R82-216P.1 (hoja de datos)
Jm = 1.0e-6;          % inercia del rotor (kg m^2)
Jp = 0.3e-6;          % inercia de la polea (kg m^2)
Kt = 0.022;           % constante de torque (N m/A)
Ke = 0.022;           % constante de fcem (V s/rad)
Ra = 3.3;             % resistencia de armadura (ohm)
bc = 4.5;             % friccion viscosa de la cama, estimada (N s/m)
B = bc*r^2;           % friccion viscosa reflejada al eje (N m s/rad)
Vmax = 24;            % fuente del driver (V)

Jeq = Jm + Jp + m*r^2;
K = r*Kt/(Ra*Jeq);
a = (Ra*B + Kt*Ke)/(Ra*Jeq);

G = K/(s*(s + a))

%% Planta a lazo abierto
polos_planta = pole(G)
tau = 1/a

t = 0:1e-4:1;
Gv = K/(s + a);
v = Vmax*step(Gv, t);
x = Vmax*step(G, t);
figure;
subplot(2,1,1); plot(t*1000, v*1000); grid on;
ylabel('v [mm/s]'); title('Lazo abierto: escalon de 24 V');
subplot(2,1,2); plot(t*1000, x*1000); grid on;
xlabel('t [ms]'); ylabel('x [mm]');
v_final = Vmax*K/a

%% Especificaciones
Mp_max = 1;           % %
ts_max = 0.010;       % s
v_imp = 0.200;        % m/s
e_max = 0.5e-3;       % m
Kv_min = v_imp/e_max

%% Controlador P
figure;
rlocus(G); grid on; title('Lugar de raices con controlador P');
sb = -a/2;            % punto de ruptura
hold on; hm = plot(sb, 0, 'm*', 'markersize', 14, 'linewidth', 2);
ha = findobj(gca, 'displayname', 'asymptotes'); hl = findobj(gca, 'displayname', 'locus');
hp = findobj(gca, 'displayname', 'open loop poles');
legend([ha(1) hl(1) hp(1) hm], {'asintotas', 'lugar de raices', 'polos de lazo abierto', 'mejor P (polo doble)'});
Kp_P = abs(sb*(sb + a))/K
Kv_P = Kp_P*K/a
CP = Kp_P;

%% Controlador PD
Td = 1/a;             % cero en -a
N = 500;
Kv = 500;
Kp = Kv*a/K
CPD = Kp*(Td*s + 1)/(Td/N*s + 1)

figure;
rlocus(CPD*G/Kp); grid on; title('Lugar de raices con el PD');
polos_LC_PD = pole(feedback(minreal(CPD*G), 1))
hold on; hm = plot(real(polos_LC_PD), imag(polos_LC_PD), 'm*', 'markersize', 14, 'linewidth', 2);
ha = findobj(gca, 'displayname', 'asymptotes'); hl = findobj(gca, 'displayname', 'locus');
hp = findobj(gca, 'displayname', 'open loop poles'); hz = findobj(gca, 'displayname', 'zeros');
legend([ha(1) hl(1) hp(1) hz(1) hm(1)], {'asintotas', 'lugar de raices', 'polos de lazo abierto', 'ceros', 'polos de lazo cerrado'});

%% Escalon de 10 um (una cuenta del encoder, zona lineal)
TP = feedback(CP*G, 1);
TPD = feedback(minreal(CPD*G), 1);
A = 10e-6;
escalon_max_lineal = Vmax/(Kp*N)
t = (0:1e-5:2)';
yP = A*step(TP, t);
yPD = A*step(TPD, t);
figure;
plot(t*1000, yP*1e6, t*1000, yPD*1e6); grid on; hold on;
plot([0 30 NaN 0 30], [9.8 9.8 NaN 10.2 10.2], 'k:');
plot([10 10], [0 11], 'r--');
xlim([0 30]);
xlabel('t [ms]'); ylabel('x [um]'); title('Escalon de 10 um');
legend('Mejor P', 'PD', 'banda 2 %', 'ts max = 10 ms', 'location', 'southeast');

Mp_P = max(0, (max(yP) - A)/A*100)
Mp_PD = max(0, (max(yPD) - A)/A*100)
ts_P = t(find(abs(yP - A) > 0.02*A, 1, 'last') + 1)
ts_PD = t(find(abs(yPD - A) > 0.02*A, 1, 'last') + 1)

%% Rampa de 200 mm/s
t = (0:1e-5:2)';
rampa = v_imp*t;
eP = rampa - lsim(TP, rampa, t);
ePD = rampa - lsim(TPD, rampa, t);
figure;
plot(t*1000, eP*1000, t*1000, ePD*1000); grid on; hold on;
plot([0 2000], [0.5 0.5], 'r--');
xlabel('t [ms]'); ylabel('e [mm]'); title('Error ante rampa de 200 mm/s');
legend('Mejor P', 'PD', 'error max = 0,5 mm', 'location', 'southeast');
e_rampa_P = eP(end)
e_rampa_PD = ePD(end)

%% Accion de control
U = feedback(CPD, G);
t = (0:1e-6:0.01)';
uS = A*step(U, t);
uR = lsim(U, v_imp*t, t);
figure;
subplot(2,1,1); plot(t*1000, uS); hold on; plot([0 10], [Vmax Vmax], 'r--', 'linewidth', 1.5); grid on;
legend('u', 'fuente 24 V');
ylabel('u [V]'); title('Accion de control: escalon de 10 um');
subplot(2,1,2); plot(t*1000, uR, [0 10], [Vmax Vmax], 'r--'); grid on;
xlabel('t [ms]'); ylabel('u [V]'); title('Accion de control: rampa de 200 mm/s');
u_pico_escalon = max(abs(uS))
u_max_rampa = max(abs(uR))

%% Saturacion: escalon de 10 mm
dt = 1e-6; t = (0:dt:0.8)'; n = length(t);
Cd = ss(c2d(CPD, dt));
[Ac, Bc, Cc, Dc] = ssdata(Cd);
xc = zeros(size(Ac,1), 1); xs = zeros(n,1); us = zeros(n,1);
pos = 0; vel = 0; ref = 10e-3;
for k = 1:n
  e = ref - pos;
  u = Cc*xc + Dc*e;  xc = Ac*xc + Bc*e;
  u = max(-Vmax, min(Vmax, u));
  vel = vel + (-a*vel + K*u)*dt;
  pos = pos + vel*dt;
  xs(k) = pos; us(k) = u;
end
j = 1:100:n;           % se grafica 1 de cada 100 puntos
figure;
subplot(2,1,1); plot(t(j)*1000, xs(j)*1000); grid on; ylabel('x [mm]'); title('Escalon de 10 mm con saturacion');
subplot(2,1,2); plot(t(j)*1000, us(j)); grid on; xlabel('t [ms]'); ylabel('u [V]');
ts_saturado = t(find(abs(xs - ref) > 0.02*ref, 1, 'last') + 1)

%% Variacion de la masa
masas = [0.8 1.0 1.3];
colores = {'b', 'k', 'r'};
t = (0:1e-5:0.03)';
figure; hold on;
for i = 1:length(masas)
  Jeq_i = Jm + Jp + masas(i)*r^2;
  Gi = (r*Kt/(Ra*Jeq_i))/(s*(s + (Ra*B + Kt*Ke)/(Ra*Jeq_i)));
  yi = A*step(feedback(minreal(CPD*Gi), 1), t);
  plot(t*1000, yi*1e6, colores{i}, 'linewidth', 1.5);
  printf('m = %.1f kg: Mp = %.2f %%, ts = %.2f ms\n', masas(i), ...
         max(0, (max(yi) - A)/A*100), 1000*t(find(abs(yi - A) > 0.02*A, 1, 'last') + 1));
end
grid on; xlabel('t [ms]'); ylabel('x [um]'); title('Escalon de 10 um con distintas masas');
legend('0,8 kg', '1,0 kg', '1,3 kg');

%% Perturbacion: 5 N durante 20 ms
Gd = -(r^2/Jeq)/(s*(s + a));
Xd = minreal(Gd/(1 + CPD*G));
t = (0:1e-5:0.06)';
Fd = 5*(t >= 0.005 & t < 0.025);
xd = lsim(Xd, Fd, t);
figure;
plot(t*1000, xd*1e6); grid on;
xlabel('t [ms]'); ylabel('x [um]'); title('Golpe de 5 N sobre la cama');
desplazamiento_max_um = max(abs(xd))*1e6
