clear all;
close all;
clc;

%% CONDICIONES INICIALES
ts = 40;       
dt = 0.01;
t = 0:dt:ts;

%% PARAMETROS DEL ROBOT
L = 0.18;      % distancia entre ruedas [m]
r = 0.03;      % radio de rueda [m]

%% VELOCIDADES ANGULARES DE LAS RUEDAS (CASO 6)
thetaD = 10;   % rueda derecha [rad/s]
thetaI = 0;    % rueda izquierda [rad/s]

%% CINEMATICA DIRECTA
u = (r/2)*(thetaD + thetaI);
w = (r/L)*(thetaD - thetaI);

%% RADIO DE GIRO
if w ~= 0
    R = u/w;
else
    R = Inf;
end

%% INTEGRACION DE POSICION
x = zeros(size(t));
y = zeros(size(t));
theta = zeros(size(t));

for k = 1:length(t)-1
    x(k+1)=x(k)+u*cos(theta(k))*dt;
    y(k+1)=y(k)+u*sin(theta(k))*dt;
    theta(k+1)=theta(k)+w*dt;
end

%% RESULTADOS
xf=x(end);
yf=y(end);
thetaf=theta(end);

fprintf('-----------------------------\n')
fprintf('RESULTADOS CASO 6\n')
fprintf('-----------------------------\n')
fprintf('u = %.4f m/s\n',u)
fprintf('w = %.4f rad/s\n',w)
fprintf('X final = %.4f m\n',xf)
fprintf('Y final = %.4f m\n',yf)
fprintf('Orientacion final = %.4f rad\n',thetaf)
fprintf('Radio de giro = %.4f m\n',R)

%% TIPO DE MOVIMIENTO
if thetaD == thetaI && thetaD ~= 0
    movimiento='Movimiento rectilineo';
elseif thetaD == -thetaI
    movimiento='Rotacion pura sobre su eje';
elseif thetaD > thetaI
    movimiento='Movimiento circular hacia la izquierda';
elseif thetaI > thetaD
    movimiento='Movimiento circular hacia la derecha';
end

fprintf('Tipo de movimiento: %s\n',movimiento)

%% TRAYECTORIA
figure
plot(x,y,'b','LineWidth',3)
grid on
axis equal
xlabel('X [m]')
ylabel('Y [m]')
title('Trayectoria robot diferencial - Caso 6')

%% ANIMACION
figure
L_robot = 0.4;
W_robot = 0.25;

robot=[
 L_robot/2   W_robot/2;
 L_robot/2  -W_robot/2;
-L_robot/2  -W_robot/2;
-L_robot/2   W_robot/2
]';

rueda=[
-0.12  0.04;
 0.12  0.04;
 0.12 -0.04;
-0.12 -0.04
]';

pos_D=[0;-W_robot/2-0.05];
pos_I=[0; W_robot/2+0.05];

%% NOMBRE DEL GIF
nombreGIF='robot_diferencial_caso6.gif';

for k=1:20:length(t)
    cla
    hold on
    grid on
    axis equal
    
    %% ROTACION
    Rm=[
    cos(theta(k)) -sin(theta(k));
    sin(theta(k))  cos(theta(k))
    ];
    
    pos=[x(k);y(k)];
    
    %% ROBOT
    robot_global=Rm*robot+pos;
    ruedaD_global=Rm*(rueda+pos_D)+pos;
    ruedaI_global=Rm*(rueda+pos_I)+pos;
    
    %% TRAYECTORIA
    plot(x(1:k),y(1:k),...
        'b','LineWidth',2)
        
    %% CUERPO
    fill(robot_global(1,:),...
         robot_global(2,:),...
         'g')
         
    %% RUEDAS
    fill(ruedaD_global(1,:),...
         ruedaD_global(2,:),...
         'k')
         
    fill(ruedaI_global(1,:),...
         ruedaI_global(2,:),...
         'k')
         
    %% ORIENTACION
    quiver(x(k),y(k),...
           cos(theta(k)),...
           sin(theta(k)),...
           0.5,...
           'r',...
           'LineWidth',2)
           
    title('Robot diferencial - Caso 6')
    xlabel('X [m]')
    ylabel('Y [m]')
    xlim([min(x)-1 max(x)+1])
    ylim([min(y)-1 max(y)+1])
    drawnow
    
    %% GUARDAR GIF AUTOMATICAMENTE
    frame = getframe(gcf);
    imagen = frame2im(frame);
    [imind,cm] = rgb2ind(imagen,256,'nodither');
    
    if k == 1
        imwrite(imind,cm,nombreGIF,...
            'gif',...
            'LoopCount',inf,...
            'DelayTime',0.1);
    else
        imwrite(imind,cm,nombreGIF,...
            'gif',...
            'WriteMode','append',...
            'DelayTime',0.1);
    end
end