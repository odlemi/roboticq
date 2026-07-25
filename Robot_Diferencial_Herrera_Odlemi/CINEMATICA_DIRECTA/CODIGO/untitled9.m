clear all;
close all;
clc;

%% CONDICIONES INICIALES
ts = 50;      % tiempo total de simulación
ti = 0.01;    % paso de integración
t = 0:ti:ts;

%% PARAMETROS DEL ROBOT
L = 0.18;     % distancia entre ruedas [m]
r = 0.03;     % radio de rueda [m]

%% DEFINICION DE TRAYECTORIA SEGUN LA IMAGEN
xp = [0,  0.6,  1.1,  0.5, -0.4, -0.3,  0.5,  2.5,  5.0,  7.2,  8.0,  7.6,  6.5,  4.5,  2.2,  1.8,  3.5,  6.0,  7.8];
yp = [0,  0.8,  2.0,  3.5,  4.2,  4.8,  5.2,  4.0,  3.8,  4.8,  5.8,  6.6,  6.2,  6.2,  7.2,  8.8, 10.0, 10.0,  9.8];
tt = linspace(1, length(xp), length(t));

x = interp1(1:length(xp), xp, tt, 'spline');
y = interp1(1:length(xp), yp, tt, 'spline');

%% VELOCIDADES EN EL MARCO INERCIAL
x_punto = gradient(x, ti);
y_punto = gradient(y, ti);

%% ORIENTACION Y VELOCIDAD ANGULAR
theta = atan2(y_punto, x_punto);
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
%% FIGURAS 1 A 5 (GRÁFICAS ESTÁTICAS)
%% =====================================
figure(1)
subplot(3,1,1); plot(t, x_punto, 'LineWidth', 2); grid on; title('Velocidad en X'); xlabel('Tiempo [s]'); ylabel('dx/dt [m/s]')
subplot(3,1,2); plot(t, y_punto, 'LineWidth', 2); grid on; title('Velocidad en Y'); xlabel('Tiempo [s]'); ylabel('dy/dt [m/s]')
subplot(3,1,3); plot(t, theta_punto, 'LineWidth', 2); grid on; title('Velocidad Angular'); xlabel('Tiempo [s]'); ylabel('dtheta/dt [rad/s]')

figure(2)
subplot(2,1,1); plot(t, u, 'LineWidth', 2); grid on; title('Velocidad lineal del robot'); xlabel('Tiempo [s]'); ylabel('u [m/s]')
subplot(2,1,2); plot(t, w, 'LineWidth', 2); grid on; title('Velocidad angular del robot'); xlabel('Tiempo [s]'); ylabel('w [rad/s]')

figure(3)
plot(x, y, 'y', 'LineWidth', 3); hold on
plot(x(1), y(1), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 10)
plot(0, 4.2, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 12)
plot(7.5, 5.8, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 12)
plot(xp(end), yp(end), 'rx', 'LineWidth', 4, 'MarkerSize', 16)
grid on; axis equal; xlim([-2 12]); ylim([-2 12])
title('MOVIMIENTO DEL ROBOT DIFERENCIAL'); xlabel('POSICION EN X [m]'); ylabel('POSICION EN Y [m]')

figure(4)
subplot(2,1,1); plot(t, VD, 'LineWidth', 2); hold on; plot(t, VI, 'LineWidth', 2); grid on; title('Velocidad lineal ruedas'); legend('VD', 'VI')
subplot(2,1,2); plot(t, dot_theta_RD, 'LineWidth', 2); hold on; plot(t, dot_theta_RI, 'LineWidth', 2); grid on; title('Velocidad angular ruedas'); legend('Rueda derecha', 'Rueda izquierda')

figure(5)
plot(t, RPM_D, 'LineWidth', 2); hold on; plot(t, RPM_I, 'LineWidth', 2); grid on; title('RPM DE LAS RUEDAS'); legend('RPM Derecha', 'RPM Izquierda')

%% =====================================
%% FIGURA 6: ANIMACION Y GUARDADO EN GIF
%% =====================================
hFig = figure(6);
filename = 'robot_diferencial.gif'; % Nombre del archivo GIF

L_robot = 0.8;
W_robot = 0.6;
robot_shape = [ ...
     L_robot/2  W_robot/2;
     L_robot/2 -W_robot/2;
    -L_robot/2 -W_robot/2;
    -L_robot/2  W_robot/2]';
wheel_L = [ ...
    -0.15  0.05;
     0.15  0.05;
     0.15 -0.05;
    -0.15 -0.05]';
wheel_R = wheel_L;
pos_wheel_L = [0; W_robot/2+0.05];
pos_wheel_R = [0; -W_robot/2-0.05];

for k = 1:25:length(t)
    cla
    
    % Dibujar trayectoria recorrida
    plot(x(1:k), y(1:k), 'y', 'LineWidth', 3)
    hold on
    grid on
    axis equal
    
    % Dibujar puntos de referencia estáticos
    plot(0, 4.2, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 14) % Punto Azul
    plot(7.5, 5.8, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 14) % Punto Verde
    plot(xp(end), yp(end), 'rx', 'LineWidth', 4, 'MarkerSize', 18) % Cruz Roja
    
    % Matriz de rotación y posición
    Rm = [cos(theta(k)) -sin(theta(k));
          sin(theta(k))  cos(theta(k))];
    p = [x(k); y(k)];
    robot_global = Rm * robot_shape + p;
    wheelL_global = Rm * (wheel_L + pos_wheel_L) + p;
    wheelR_global = Rm * (wheel_R + pos_wheel_R) + p;
    
    % Dibujar Robot y Ruedas
    fill(robot_global(1,:), robot_global(2,:), [0.8 0.8 0.8])
    fill(wheelL_global(1,:), wheelL_global(2,:), [0.1 0.1 0.1])
    fill(wheelR_global(1,:), wheelR_global(2,:), [0.1 0.1 0.1])
    
    % Flecha de orientación
    frente = Rm * [L_robot/2 + 0.3; 0] + p;
    quiver(x(k), y(k), frente(1)-x(k), frente(2)-y(k), 0, 'y', 'LineWidth', 2)
    title('MOVIMIENTO DEL ROBOT DIFERENCIAL')
    xlabel('POSICION EN X [m]')
    ylabel('POSICION EN Y [m]')
    xlim([-2 12])
    ylim([-2 12])
    drawnow
    
    %% CAPTURA Y GUARDADO DE CADA FOTOGRAMA EN EL GIF
    frame = getframe(hFig);
    im = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    
    if k == 1
        % Crear el archivo GIF
        imwrite(imind, cm, filename, 'gif', 'Loopcount', inf, 'DelayTime', 0.1);
    else
        % Agregar los frames subsiguientes al GIF
        imwrite(imind, cm, filename, 'gif', 'WriteMode', 'append', 'DelayTime', 0.1);
    end
end