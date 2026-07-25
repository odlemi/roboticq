clear all;
close all;
clc;

%% CONDICIONES INICIALES
ts = 40;      % tiempo total [s]
ti = 0.01;    % paso de integración [s]
t = 0:ti:ts;

%% PARAMETROS DEL ROBOT
L = 0.18;     % distancia entre ruedas [m]
r = 0.03;     % radio de rueda [m]

%% DEFINICION DE TRAYECTORIA (CIRCULAR)
xc = 5;       % Coordenada X del centro
yc = 6;       % Coordenada Y del centro
R  = 5;       % Radio del círculo (de 5,6 a 10,6 es R = 5)

% Velocidad angular de la trayectoria para dar 1 vuelta en ts segundos
w0 = (2 * pi) / ts; 

% Ecuaciones paramétricas del círculo:
x = xc + R * cos(w0 * t);
y = yc + R * sin(w0 * t);

%% VELOCIDADES EN EL MARCO INERCIAL
x_punto = gradient(x, ti);
y_punto = gradient(y, ti);

%% ORIENTACION Y VELOCIDAD ANGULAR
theta = atan2(y_punto, x_punto);
% Desenrollar el ángulo theta para evitar saltos discontinuos entre pi y -pi
theta = unwrap(theta); 
theta_punto = gradient(theta, ti);

%% INICIALIZAR VARIABLES
u = zeros(1, length(t));
w = zeros(1, length(t));
VD = zeros(1, length(t));
VI = zeros(1, length(t));
dot_theta_RD = zeros(1, length(t));
dot_theta_RI = zeros(1, length(t));
RPM_D = zeros(1, length(t));
RPM_I = zeros(1, length(t));

%% CINEMATICA INVERSA
for k = 1:length(t)
    u(k) = x_punto(k)*cos(theta(k)) + y_punto(k)*sin(theta(k));
    w(k) = theta_punto(k);
    VD(k) = u(k) + (L/2)*w(k);
    VI(k) = u(k) - (L/2)*w(k);
    dot_theta_RD(k) = VD(k)/r;
    dot_theta_RI(k) = VI(k)/r;
    RPM_D(k) = 60*dot_theta_RD(k)/(2*pi);
    RPM_I(k) = 60*dot_theta_RI(k)/(2*pi);
end

%% =====================================
%% FIGURA 1
%% =====================================
figure(1)
subplot(3,1,1)
plot(t, x_punto, 'LineWidth', 2)
grid on
title('Velocidad en X')
xlabel('Tiempo [s]')
ylabel('dx/dt [m/s]')

subplot(3,1,2)
plot(t, y_punto, 'LineWidth', 2)
grid on
title('Velocidad en Y')
xlabel('Tiempo [s]')
ylabel('dy/dt [m/s]')

subplot(3,1,3)
plot(t, theta_punto, 'LineWidth', 2)
grid on
title('Velocidad Angular')
xlabel('Tiempo [s]')
ylabel('dtheta/dt [rad/s]')

%% =====================================
%% FIGURA 2
%% =====================================
figure(2)
subplot(2,1,1)
plot(t, u, 'LineWidth', 2)
grid on
title('Velocidad lineal del robot')
xlabel('Tiempo [s]')
ylabel('u [m/s]')

subplot(2,1,2)
plot(t, w, 'LineWidth', 2)
grid on
title('Velocidad angular del robot')
xlabel('Tiempo [s]')
ylabel('w [rad/s]')

%% =====================================
%% FIGURA 3
%% =====================================
figure(3)
plot(x, y, 'b', 'LineWidth', 3)
hold on
plot(x(1), y(1), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 10)
plot(x(end), y(end), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 10)
grid on
axis equal
title('Trayectoria Circular')
xlabel('Posicion X [m]')
ylabel('Posicion Y [m]')
legend('Trayectoria', 'Inicio', 'Final')

%% =====================================
%% FIGURA 4
%% =====================================
figure(4)
subplot(2,1,1)
plot(t, VD, 'LineWidth', 2)
hold on
plot(t, VI, 'LineWidth', 2)
grid on
title('Velocidad lineal ruedas')
legend('VD', 'VI')
xlabel('Tiempo [s]')
ylabel('Velocidad [m/s]')

subplot(2,1,2)
plot(t, dot_theta_RD, 'LineWidth', 2)
hold on
plot(t, dot_theta_RI, 'LineWidth', 2)
grid on
title('Velocidad angular ruedas')
legend('Rueda derecha', 'Rueda izquierda')
xlabel('Tiempo [s]')
ylabel('rad/s')

%% =====================================
%% FIGURA 5
%% =====================================
figure(5)
plot(t, RPM_D, 'LineWidth', 2)
hold on
plot(t, RPM_I, 'LineWidth', 2)
grid on
title('RPM DE LAS RUEDAS')
legend('RPM Derecha', 'RPM Izquierda')
xlabel('Tiempo [s]')
ylabel('RPM')

%% =====================================
%% FIGURA 6: ANIMACION Y GUARDADO A GIF
%% =====================================
hFig = figure(6);
filename = 'trayectoria_circular.gif'; % Nombre del GIF a guardar

L_robot = 1.2;
W_robot = 0.8;
robot_shape = [ ...
     L_robot/2  W_robot/2;
     L_robot/2 -W_robot/2;
    -L_robot/2 -W_robot/2;
    -L_robot/2  W_robot/2]';
wheel_L = [ ...
    -0.25  0.08;
     0.25  0.08;
     0.25 -0.08;
    -0.25 -0.08]';
wheel_R = wheel_L;
pos_wheel_L = [0; W_robot/2+0.08];
pos_wheel_R = [0; -W_robot/2-0.08];

for k = 1:20:length(t)
    cla
    plot(x(1:k), y(1:k), 'b', 'LineWidth', 3)
    hold on
    grid on
    axis equal
    
    Rm = [ ...
        cos(theta(k)) -sin(theta(k));
        sin(theta(k))  cos(theta(k))];
    p = [x(k); y(k)];
    
    robot_global = Rm*robot_shape + p;
    wheelL_global = Rm*(wheel_L + pos_wheel_L) + p;
    wheelR_global = Rm*(wheel_R + pos_wheel_R) + p;
    
    fill(robot_global(1,:), robot_global(2,:), [0 1 0])
    fill(wheelL_global(1,:), wheelL_global(2,:), [0.1 0.1 0.1])
    fill(wheelR_global(1,:), wheelR_global(2,:), [0.1 0.1 0.1])
    
    plot(x(k), y(k), 'ko', 'MarkerFaceColor', 'k')
    
    frente = Rm*[L_robot/2+0.5; 0] + p;
    quiver(x(k), y(k), frente(1)-x(k), frente(2)-y(k), 0, 'y', 'LineWidth', 2)
    
    title('MOVIMIENTO DEL ROBOT DIFERENCIAL')
    xlabel('POSICION EN X [m]')
    ylabel('POSICION EN Y [m]')
    xlim([-2 12])
    ylim([-2 12])
    drawnow
    
    %% CAPTURA Y GUARDADO DE CADA CUADRO EN EL GIF
    frame = getframe(hFig);
    im = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    
    if k == 1
        % Primer fotograma: crea el archivo
        imwrite(imind, cm, filename, 'gif', 'Loopcount', inf, 'DelayTime', 0.08);
    else
        % Fotogramas siguientes: los anexa al archivo existente
        imwrite(imind, cm, filename, 'gif', 'WriteMode', 'append', 'DelayTime', 0.08);
    end
end