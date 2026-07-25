clear all;
close all;
clc;

%% CONDICIONES INICIALES Y PARÁMETROS
dt = 0.01;            % Paso de integración [s] (ti)
t_max = 30;           % Tiempo máximo de simulación [s]
t = 0:dt:t_max;

%% PARAMETROS DEL ROBOT
L = 0.18;             % Distancia entre ruedas [m]
r = 0.03;             % Radio de rueda [m]

%% PARÁMETROS DEL CONTROLADOR CINEMÁTICO (AJUSTADOS PARA MAYOR VELOCIDAD)
kp = 1.2;             % Ganancia k_rho (Aumentada para mayor aceleración lineal)
ktheta = 2.5;         % Ganancia k_theta (Aumentada para giros más rápidos)
tol = 0.05;           % Tolerancia de llegada [m]
dot_theta_max = 25;   % Velocidad angular máxima por rueda [rad/s] (Aumentada)

% Punto inicial y punto objetivo asignado
x0 = 0;   y0 = 0;   theta0 = 0;
xg = 5;   yg = 6;

%% =========================================================================
%% 1. CONTROL CINEMÁTICO SIN SATURACIÓN
%% =========================================================================
x1 = zeros(1, length(t));      x1(1) = x0;
y1 = zeros(1, length(t));      y1(1) = y0;
th1 = zeros(1, length(t));    th1(1) = theta0;
u1 = zeros(1, length(t));      w1 = zeros(1, length(t));
wD1 = zeros(1, length(t));     wI1 = zeros(1, length(t));
err_pos1 = zeros(1, length(t)); err_th1 = zeros(1, length(t));

for k = 1:length(t)-1
    dx = xg - x1(k);
    dy = yg - y1(k);
    
    rho = sqrt(dx^2 + dy^2);
    err_pos1(k) = rho;
    
    if rho < tol
        err_pos1(k:end) = rho;
        break;
    end
    
    alpha = atan2(dy, dx) - th1(k);
    alpha = atan2(sin(alpha), cos(alpha)); % Normalizar ángulo en [-pi, pi]
    err_th1(k) = alpha;
    
    % Control cinemático ideal
    u1(k) = kp * rho * cos(alpha);
    w1(k) = ktheta * alpha;
    
    % Cinemática Inversa (Ruedas)
    vD = u1(k) + (L/2)*w1(k);
    vI = u1(k) - (L/2)*w1(k);
    wD1(k) = vD / r;
    wI1(k) = vI / r;
    
    % Integración Euler (Cinemática Directa)
    x1(k+1)  = x1(k) + u1(k)*cos(th1(k))*dt;
    y1(k+1)  = y1(k) + u1(k)*sin(th1(k))*dt;
    th1(k+1) = th1(k) + w1(k)*dt;
end

%% =========================================================================
%% 2. CONTROL CINEMÁTICO CON SATURACIÓN PROPORCIONAL
%% =========================================================================
x2 = zeros(1, length(t));      x2(1) = x0;
y2 = zeros(1, length(t));      y2(1) = y0;
th2 = zeros(1, length(t));    th2(1) = theta0;
u2 = zeros(1, length(t));      w2 = zeros(1, length(t));
wD2 = zeros(1, length(t));     wI2 = zeros(1, length(t));
err_pos2 = zeros(1, length(t)); err_th2 = zeros(1, length(t));

for k = 1:length(t)-1
    dx = xg - x2(k);
    dy = yg - y2(k);
    
    rho = sqrt(dx^2 + dy^2);
    err_pos2(k) = rho;
    
    if rho < tol
        err_pos2(k:end) = rho;
        break;
    end
    
    alpha = atan2(dy, dx) - th2(k);
    alpha = atan2(sin(alpha), cos(alpha));
    err_th2(k) = alpha;
    
    % Control cinemático sin saturar
    u_calc = kp * rho * cos(alpha);
    w_calc = ktheta * alpha;
    
    vD_calc = u_calc + (L/2)*w_calc;
    vI_calc = u_calc - (L/2)*w_calc;
    wD_calc = vD_calc / r;
    wI_calc = vI_calc / r;
    
    % Aplicar Saturación Proporcional de Ruedas
    max_w_actual = max(abs(wD_calc), abs(wI_calc));
    if max_w_actual > dot_theta_max
        factor_sat = dot_theta_max / max_w_actual;
    else
        factor_sat = 1.0;
    end
    
    wD2(k) = wD_calc * factor_sat;
    wI2(k) = wI_calc * factor_sat;
    
    % Recalcular u y w reales saturadas
    vD_sat = wD2(k) * r;
    vI_sat = wI2(k) * r;
    u2(k) = (vD_sat + vI_sat) / 2;
    w2(k) = (vD_sat - vI_sat) / L;
    
    % Integración Euler (Cinemática Directa)
    x2(k+1)  = x2(k) + u2(k)*cos(th2(k))*dt;
    y2(k+1)  = y2(k) + u2(k)*sin(th2(k))*dt;
    th2(k+1) = th2(k) + w2(k)*dt;
end

%% =========================================================================
%% RESULTADOS OBLIGATORIOS (GRÁFICAS 1 A 8)
%% =========================================================================
% 1 y 8. Trayectoria de regulación y comparación
figure(1)
plot(x1, y1, 'b--', 'LineWidth', 2); hold on;
plot(x2, y2, 'r-', 'LineWidth', 2);
plot(x0, y0, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 8);
plot(xg, yg, 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 10);
grid on; axis equal;
title('1 y 8. Comparación de Trayectorias de Regulación a Punto');
xlabel('Posición X [m]'); ylabel('Posición Y [m]');
legend('Sin Saturación', 'Con Saturación Proporcional', 'Inicio', 'Objetivo');

% 2 y 3. Errores de Posición y Angular
figure(2)
subplot(2,1,1)
plot(t, err_pos1, 'b--', t, err_pos2, 'r-', 'LineWidth', 1.5); grid on;
title('2. Error de Posición en función del tiempo (\rho)');
xlabel('Tiempo [s]'); ylabel('Error [m]'); legend('Sin Sat.', 'Con Sat.');

subplot(2,1,2)
plot(t, err_th1, 'b--', t, err_th2, 'r-', 'LineWidth', 1.5); grid on;
title('3. Error Angular en función del tiempo (\alpha)');
xlabel('Tiempo [s]'); ylabel('Error [rad]'); legend('Sin Sat.', 'Con Sat.');

% 4 y 5. Velocidades del Robot u y w
figure(3)
subplot(2,1,1)
plot(t, u1, 'b--', t, u2, 'r-', 'LineWidth', 1.5); grid on;
title('4. Velocidad lineal u'); xlabel('Tiempo [s]'); ylabel('u [m/s]'); legend('Sin Sat.', 'Con Sat.');

subplot(2,1,2)
plot(t, w1, 'b--', t, w2, 'r-', 'LineWidth', 1.5); grid on;
title('5. Velocidad angular w'); xlabel('Tiempo [s]'); ylabel('w [rad/s]'); legend('Sin Sat.', 'Con Sat.');

% 6 y 7. Velocidades de Ruedas sin y con saturación
figure(4)
subplot(2,1,1)
plot(t, wD1, 'g', t, wI1, 'm', 'LineWidth', 1.5); grid on;
title('6. Velocidades de las ruedas SIN saturación'); 
xlabel('Tiempo [s]'); ylabel('\dot{\theta} [rad/s]'); legend('Rueda Der.', 'Rueda Izq.');

subplot(2,1,2)
plot(t, wD2, 'g', t, wI2, 'm', 'LineWidth', 1.5); hold on;
yline(dot_theta_max, 'k--', '\dot{\theta}_{max}');
yline(-dot_theta_max, 'k--', '-\dot{\theta}_{max}'); grid on;
title('7. Velocidades de las ruedas CON saturación proporcional'); 
xlabel('Tiempo [s]'); ylabel('\dot{\theta} [rad/s]'); legend('Rueda Der.', 'Rueda Izq.');

%% =========================================================================
%% 9. ANIMACIÓN RÁPIDA Y ARCHIVO control_cinematico.gif
%% =========================================================================
figGIF = figure(5);
filename = 'control_cinematico.gif';

L_robot = 0.5; W_robot = 0.35;
robot_shape = [-L_robot/2, L_robot/2, L_robot/2, -L_robot/2;
                W_robot/2, W_robot/2, -W_robot/2, -W_robot/2];

% Bandera para gestionar la creación del GIF en la primera iteración válida
primer_frame = true;

% Salto de iteraciones (35) para acelerar la renderización
for k = 1:35:length(t)
    clf(figGIF);
    
    plot(x1(1:k), y1(1:k), 'b--', 'LineWidth', 1.5); hold on;
    plot(x2(1:k), y2(1:k), 'r-', 'LineWidth', 2);
    plot(xg, yg, 'ks', 'MarkerFaceColor', 'k', 'MarkerSize', 10);
    
    % Dibujar Robot Con Saturación
    Rm = [cos(th2(k)), -sin(th2(k)); sin(th2(k)), cos(th2(k))];
    robot_global = Rm * robot_shape + [x2(k); y2(k)];
    
    fill(robot_global(1,:), robot_global(2,:), [0 1 0], 'EdgeColor', 'k');
    plot(x2(k), y2(k), 'ko', 'MarkerFaceColor', 'k');
    
    grid on; axis equal;
    xlim([-1, xg+1.5]); ylim([-1, yg+1.5]);
    title(sprintf('9. Animación Control Cinemático - t = %.2f s', t(k)));
    xlabel('X [m]'); ylabel('Y [m]');
    legend('Sin Sat.', 'Con Sat.', 'Objetivo');
    
    drawnow;
    
    % Captura de imagen para el GIF
    frame = getframe(figGIF);
    im = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    
    if primer_frame
        imwrite(imind, cm, filename, 'gif', 'Loopcount', inf, 'DelayTime', 0.03);
        primer_frame = false;
    else
        imwrite(imind, cm, filename, 'gif', 'WriteMode', 'append', 'DelayTime', 0.03);
    end
    
    % Terminar animación al llegar ambos casos a la tolerancia
    if err_pos1(k) < tol && err_pos2(k) < tol
        break;
    end
end