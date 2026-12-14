function meca500_testes()
% MECA500_TESTES  Verificacoes numericas de cinematica, dinamica e tarefa.
% Rode antes de abrir o Simulink. Cada teste imprime o erro maximo obtido.
rng(7);
P = meca500_parametros(1);
fprintf('\n=== Meca500: verificacoes ===\n');

%% 1) Cinematica inversa: q -> CD -> CI -> q
errQ = 0;
for k = 1:300
    q = P.qmin(1:6) + (P.qmax - P.qmin).*rand(6,1);
    q(6) = wrapPi(q(6)); q(4) = wrapPi(q(4));
    if abs(sin(q(5))) < 0.05, continue; end
    Pk = P;
    Pk.ramo = [sign1(cos(0)); sign1(cos(q(3) - atan2(-2*0.135*0.120,2*0.135*0.038)) ); sign1(q(5))];
    % ramo do cotovelo: lado de q3 em relacao a atan2(B,A)
    Pk.ramo(2) = sign1(wrapPi(q(3) - atan2(-2*0.135*0.120, 2*0.135*0.038)));
    T = meca500_cd(q, Pk);
    [qi, ok] = meca500_ci(T, Pk, q);
    Ti = meca500_cd(qi, Pk);
    if ok, errQ = max(errQ, max(max(abs(Ti - T)))); end
end
fprintf('CI (pose reconstruida)                 erro max = %.2e\n', errQ);

%% 2) Jacobiano e derivada do Jacobiano por diferencas finitas
q = [0.3; -0.4; 0.5; 0.7; -0.6; 1.1]; dq = [0.5; -0.3; 0.8; 1; -0.7; 0.4];
[J, Jp] = meca500_jacobiano(q, dq, P);
h = 1e-6;
[Jm] = meca500_jacobiano(q - h*dq, dq, P);
[Jpl] = meca500_jacobiano(q + h*dq, dq, P);
T1 = meca500_cd(q - h*dq, P); T2 = meca500_cd(q + h*dq, P); T0 = meca500_cd(q, P);
v  = (T2(1:3,4) - T1(1:3,4))/(2*h);
Wx = (T2(1:3,1:3) - T1(1:3,1:3))/(2*h)*T0(1:3,1:3).';
w  = [Wx(3,2); Wx(1,3); Wx(2,1)];
fprintf('Jacobiano  [V;W] = J*dq                erro max = %.2e\n', max(abs([v; w] - J*dq)));
fprintf('Derivada do Jacobiano                  erro max = %.2e\n', max(max(abs((Jpl - Jm)/(2*h) - Jp))));

%% 3) Dinamica: Lagrange via energia.  d/dt(dL/ddq) - dL/dq = tau
% Conservacao de energia com tau = 0, sem atrito: Ec + Ep constante.
Pc = P; Pc.B = zeros(6,1);
x = [q; dq]; dt = 1e-4; E0 = energia(x, Pc); Emax = 0;
for k = 1:5000      % 0.5 s, Runge-Kutta 4
    k1 = f(x, Pc); k2 = f(x + dt/2*k1, Pc); k3 = f(x + dt/2*k2, Pc); k4 = f(x + dt*k3, Pc);
    x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    Emax = max(Emax, abs(energia(x, Pc) - E0));
end
fprintf('Conservacao de energia (0.5 s livre)   |dE|max  = %.2e J (E0 = %.3f J)\n', Emax, E0);

% H1 + H2 iguais aos simbolos de Christoffel de M (derivada numerica)
[M, H1, H2] = meca500_dinamica(q, dq, P);
dM = zeros(6,6,6);
for k = 1:6
    e = zeros(6,1); e(k) = 1e-6;
    dM(:,:,k) = (meca500_dinamica(q + e, 0*dq, P) - meca500_dinamica(q - e, 0*dq, P))/2e-6;
end
hc = zeros(6,1);
for i = 1:6, for j = 1:6, for k = 1:6
    hc(i) = hc(i) + 0.5*(dM(i,j,k) + dM(i,k,j) - dM(j,k,i))*dq(j)*dq(k);
end, end, end
fprintf('H1+H2 x Christoffel                    erro max = %.2e\n', max(abs(H1 + H2 - hc)));
fprintf('M simetrica e definida positiva        min eig  = %.2e\n', min(eig(M)));

% Comparacao com o metodo do professor (Jacobianos do CM: Ec = 1/2 m v'v + 1/2 w'Iw)
[Mj, Gj] = dinamica_jacobianos(q, P);
[~, ~, ~, ~, G] = meca500_dinamica(q, dq, P);
fprintf('Pseudoinercia x Jacobianos do CM: M    erro max = %.2e\n', max(max(abs(M - Mj))));
fprintf('Pseudoinercia x Jacobianos do CM: G    erro max = %.2e\n', max(abs(G - Gj)));

%% 4) Tarefas nas tres superficies: alcance, limites e derivadas
nomes = {'plano inclinado', 'elipsoide', 'superficie qualquer', '', 'reta no plano'};
for tipo = [1 2 3 5]
    Pt = meca500_parametros(tipo);
    S = Pt.tarefa; tt = linspace(0, S.tInicio + S.duracao + S.tFinal, 400);
    qref = Pt.qref0; okTodos = true; eV = 0; eW = 0; qmn = inf(6,1); qmx = -inf(6,1);
    for k = 1:numel(tt)
        [T, V, W] = meca500_tarefa(tt(k), Pt);
        [qd, ok] = meca500_ci(T, Pt, qref); okTodos = okTodos && ok; qref = qd;
        qmn = min(qmn, qd); qmx = max(qmx, qd);
        hh = 1e-5;
        Ta = meca500_tarefa(tt(k) - hh, Pt); Tb = meca500_tarefa(tt(k) + hh, Pt);
        eV = max(eV, norm((Tb(1:3,4) - Ta(1:3,4))/(2*hh) - V));
        Wx = (Tb(1:3,1:3) - Ta(1:3,1:3))/(2*hh)*T(1:3,1:3).';
        eW = max(eW, norm([Wx(3,2); Wx(1,3); Wx(2,1)] - W));
    end
    fprintf('Tarefa %d (%s): alcancavel=%d, erro V=%.1e, erro W=%.1e\n', ...
        tipo, nomes{tipo}, okTodos, eV, eW);
    fprintf('   faixa q (graus): %s\n', mat2str(round(rad2deg([qmn qmx]')), 4));
end
fprintf('=== fim ===\n');
end

function dx = f(x, P)
q = x(1:6); dq = x(7:12);
[M, H1, H2, D, G] = meca500_dinamica(q, dq, P);
dx = [dq; M\(-H1 - H2 - D - G)];
end

function E = energia(x, P)
[~, ~, ~, ~, ~, Ec, Ep] = meca500_dinamica(x(1:6), x(7:12), P);
E = Ec + Ep;
end

function [M, G] = dinamica_jacobianos(q, P)
% Formulacao do quadro (09/11): Ec_i = 1/2 m v_cm'v_cm + 1/2 w' (0R_i I 0R_i') w,
% v_cm = JL_cm*dq, w = JA*dq, Ep_i = -m g' p_cm.
[~, T0i] = meca500_cd(q, P);
M = zeros(6); G = zeros(6,1);
for i = 1:6
    Ti = T0i(:,:,i+1); R = Ti(1:3,1:3);
    pcm = Ti(1:3,4) + R*P.cm(:,i);
    JL = zeros(3,6); JA = zeros(3,6);
    for j = 1:i
        z = T0i(1:3,3,j); o = T0i(1:3,4,j);
        JL(:,j) = cross(z, pcm - o); JA(:,j) = z;
    end
    M = M + P.massa(i)*(JL.'*JL) + JA.'*(R*P.Icm(:,:,i)*R.')*JA;
    G = G - P.massa(i)*JL.'*P.g;
end
M = M + diag(P.Iact);
end

function a = wrapPi(a)
a = atan2(sin(a), cos(a));
end

function s = sign1(x)
if x >= 0, s = 1; else, s = -1; end
end
