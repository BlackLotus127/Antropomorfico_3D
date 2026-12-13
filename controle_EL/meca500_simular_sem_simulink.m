function d = meca500_simular_sem_simulink(superficie, dt, opcoes)
% MECA500_SIMULAR_SEM_SIMULINK  Mesma cadeia do Simulink, integrada por
% Runge-Kutta 4 em MATLAB puro. Serve para conferir os resultados do
% Meca500_EL_controle.slx (os dois devem coincidir).
%
%   d = meca500_simular_sem_simulink(1);  meca500_graficos(d)
if nargin < 1, superficie = 1; end
if nargin < 2 || isempty(dt), dt = 2e-3; end
if nargin < 3, opcoes = struct(); end
P = meca500_parametros(superficie, 1, opcoes);
S = P.tarefa;
t = 0:dt:(S.tInicio + S.duracao + S.tFinal);
N = numel(t);
x = [P.q0; P.dq0];
qant = P.qref0;
c = struct('qd',zeros(6,N),'dqd',zeros(6,N),'ddqd',zeros(6,N),'q',zeros(6,N), ...
    'dq',zeros(6,N),'ddq',zeros(6,N),'tauc',zeros(6,N),'taucalc',zeros(6,N), ...
    'Mddq',zeros(6,N),'H1',zeros(6,N),'H2',zeros(6,N),'D',zeros(6,N),'G',zeros(6,N), ...
    'Qext',zeros(6,N),'pd',zeros(3,N),'p',zeros(3,N),'s',zeros(1,N), ...
    'FM',zeros(6,N),'dBola',zeros(3,N),'preso',zeros(1,N));
for k = 1:N
    [r, qant] = cadeia(t(k), x, P, qant);
    c.qd(:,k)=r.qd; c.dqd(:,k)=r.dqd; c.ddqd(:,k)=r.ddqd; c.q(:,k)=x(1:6); c.dq(:,k)=x(7:12);
    c.ddq(:,k)=r.ddq; c.tauc(:,k)=r.tauc; c.taucalc(:,k)=r.taucalc; c.Mddq(:,k)=r.Mddq;
    c.H1(:,k)=r.H1; c.H2(:,k)=r.H2; c.D(:,k)=r.D; c.G(:,k)=r.G; c.Qext(:,k)=r.Qext;
    c.pd(:,k)=r.pd; c.p(:,k)=r.p; c.s(k)=r.s;
    c.FM(:,k)=r.FM; c.dBola(:,k)=r.dBola; c.preso(k)=r.preso;
    if k == N, break; end
    f = @(tt, xx) derivada(tt, xx, P, qant);
    k1 = f(t(k), x); k2 = f(t(k)+dt/2, x+dt/2*k1);
    k3 = f(t(k)+dt/2, x+dt/2*k2); k4 = f(t(k)+dt, x+dt*k3);
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
d = c; d.t = t; d.P = P;
d.e = d.qd - d.q; d.de = d.dqd - d.dq; d.dde = d.ddqd - d.ddq;
end

function dx = derivada(t, x, P, qant)
r = cadeia(t, x, P, qant);
dx = [x(7:12); r.ddq];
end

function [r, qd] = cadeia(t, x, P, qant)
q = x(1:6); dq = x(7:12);
% Planejar a tarefa
[T0T, V, W, A, Alfa, s] = meca500_tarefa(t, P);
% Cinematica inversa: posicao, velocidade e aceleracao
[qd, ok] = meca500_ci(T0T, P, q);   % igual ao bloco: referencia = q atual
if ~ok, qd = q; end
J = meca500_jacobiano(qd, zeros(6,1), P);
dqd = J\[V; W];
[J, Jp] = meca500_jacobiano(qd, dqd, P);
ddqd = J\([A; Alfa] - Jp*dqd);
% Carga externa (bolinha presa na ventosa, tarefa 4) e forca/momento fixos
[FM, dBola, preso] = meca500_carga(t, q, A, P);
% Controlador: torque computado (dinamica inversa do modelo do controlador)
[Mc, H1c, H2c, Dc, Gc] = meca500_dinamica(q, dq, P.modelo);
[Jq, ~, T0q] = meca500_jacobiano(q, zeros(6,1), P);
Qext = Jq.'*FM;
u = ddqd + P.ctrl.Kd.*(dqd - dq) + P.ctrl.Kp.*(qd - q);
tauc = Mc*u + H1c + H2c + Dc + Gc - Qext;
% Planta: dinamica direta
[M, H1, H2, D, G] = meca500_dinamica(q, dq, P);
ddq = M\(tauc - H1 - H2 - D - G + Qext);
% Torque calculado ao longo da trajetoria desejada
[Md, H1d, H2d, Dd, Gd] = meca500_dinamica(qd, dqd, P);
r = struct('qd',qd,'dqd',dqd,'ddqd',ddqd,'ddq',ddq,'tauc',tauc, ...
    'taucalc', Md*ddqd + H1d + H2d + Dd + Gd - J.'*FM, ...
    'Mddq',M*ddq,'H1',H1,'H2',H2,'D',D,'G',G,'Qext',Qext, ...
    'pd',T0T(1:3,4),'p',T0q(1:3,4),'s',s,'FM',FM,'dBola',dBola,'preso',preso);
end
