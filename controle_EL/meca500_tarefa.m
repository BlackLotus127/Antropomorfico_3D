function [T0T, V, W, A, Alfa, s, n] = meca500_tarefa(t, P) %#codegen
% MECA500_TAREFA  Bloco "Planejar a Tarefa" (Niku, Cap. 5).
%
% Entrada: tempo t. Saidas, todas em {0}:
%   T0T  : pose desejada da ponta {T}
%   V, A : velocidade e aceleracao lineares da ponta
%   W, Alfa : velocidade e aceleracao angulares da ferramenta
%   s    : parametro do percurso;  n : normal da superficie no ponto
%
% Percurso x trajetoria: a geometria depende so de s (0..1) e o tempo entra
% por s(t), um polinomio em tau = (t - tInicio)/duracao (S.ordem):
%   3a ordem: s = 3 tau^2 - 2 tau^3                       (s, ds nulos nas pontas)
%   5a ordem: s = 10 tau^3 - 15 tau^4 + 6 tau^5           (s, ds, dds nulos) PADRAO
%   7a ordem: s = 35 tau^4 - 84 tau^5 + 70 tau^6 - 20 tau^7 (s, ds, dds, ddds nulos)
% Regra da cadeia:
%   V = p'(s)*ds,        A = p''(s)*ds^2 + p'(s)*dds
%   W = w(s)*ds,         Alfa = w'(s)*ds^2 + w(s)*dds,  [w]x = R'(s)*R(s)'
% As derivadas em relacao a s sao calculadas por diferencas centrais da
% funcao geometrica (exata), sem depender do estado da simulacao.
%
% Antes do percurso (t < tInicio) ha a aproximacao: a ponta comeca
% S.aproximacao.distancia acima da superficie, ao longo da normal, e desce
% ate o ponto inicial com o mesmo polinomio (ver meca500_tarefa_padrao).
%
% Referencial da ferramenta (correcao exigida pelo professor):
%   x_T = -n   ("fura" a superficie: a ventosa ataca pela normal, nao de lado)
%   y_T = tangente a trajetoria (projetada no plano tangente)
%   z_T = x_T x y_T  (produto vetorial; base ortonormal destrogira)
S = P.tarefa;
if S.tipo == 4
    [T0T, V, W, A, Alfa, s] = tarefa_ciclo(t, S);
    n = [0; 0; 1];
    return
end
if isfield(S, 'aproximacao') && S.aproximacao.distancia > 0 && t < S.tInicio
    % Aproximacao: desce ao longo da normal ate o ponto inicial (s = 0),
    % com a orientacao do inicio do percurso (W = Alfa = 0).
    [p0, R, n] = pose_geometrica(0, S);
    Lz = S.aproximacao.distancia;  Ta = S.aproximacao.duracao;
    [u, du, ddu] = perfil(t, S.tInicio - Ta, Ta, S.ordem);
    T0T  = [R, p0 + (1 - u)*Lz*n; 0 0 0 1];
    V    = -du*Lz*n;
    A    = -ddu*Lz*n;
    W    = zeros(3,1);
    Alfa = zeros(3,1);
    s    = 0;
    return
end
[s, ds, dds] = perfil(t, S.tInicio, S.duracao, S.ordem);

[p, R, n] = pose_geometrica(s, S);
h = 1e-4;
[pm, Rm] = pose_geometrica(s - h, S);
[pp, Rp] = pose_geometrica(s + h, S);
dp  = (pp - pm)/(2*h);
ddp = (pp - 2*p + pm)/h^2;
w   = vetor_w(Rp, Rm, R, h);
[~, Rmm] = pose_geometrica(s - 2*h, S);
[~, Rpp] = pose_geometrica(s + 2*h, S);
wp  = vetor_w(Rpp, R, Rp, h);
wm  = vetor_w(R, Rmm, Rm, h);
dw  = (wp - wm)/(2*h);

V    = dp*ds;
A    = ddp*ds^2 + dp*dds;
W    = w*ds;
Alfa = dw*ds^2 + w*dds;
T0T  = [R, p; 0 0 0 1];
end

function [T0T, V, W, A, Alfa, s] = tarefa_ciclo(t, S)
% Ciclo de pega e solta A -> B (tarefa 4). A trajetoria e definida no
% espaco cartesiano por trechos entre pontos de passagem, cada um com
% perfil s(tau) de S.ordem (velocidade nula nos pontos; com 5a ou 7a ordem,
% aceleracao tambem nula). As derivadas sao obtidas por diferencas centrais
% no tempo.
% Referencial da ferramenta: x_T vertical para baixo (ventosa ataca o topo
% da esfera), y_T radial (acompanha o giro da base), z_T = x_T x y_T.
h = 1e-4;
[p, R, s] = pose_ciclo(t, S);
[pm, Rm] = pose_ciclo(t - h, S);
[pp, Rp] = pose_ciclo(t + h, S);
[~, Rmm] = pose_ciclo(t - 2*h, S);
[~, Rpp] = pose_ciclo(t + 2*h, S);
V    = (pp - pm)/(2*h);
A    = (pp - 2*p + pm)/h^2;
W    = vetor_w(Rp, Rm, R, h);
Alfa = (vetor_w(Rpp, R, Rp, h) - vetor_w(R, Rmm, Rm, h))/(2*h);
T0T  = [R, p; 0 0 0 1];
end

function [p, R, s] = pose_ciclo(t, S)
C = S.ciclo;
nTrechos = numel(C.duracoes);
tau = t - S.tInicio;
k = 1;  t0 = 0;
while k < nTrechos && tau > t0 + C.duracoes(k)
    t0 = t0 + C.duracoes(k);
    k = k + 1;
end
[u, ~, ~] = perfil(tau, t0, C.duracoes(k), S.ordem);
a = C.pontos(:, k);  b = C.pontos(:, k+1);
p = (1 - u)*a + u*b + [0; 0; 4*C.arco(k)*u*(1 - u)];
radial = [p(1); p(2); 0]/sqrt(p(1)^2 + p(2)^2);
x = [0; 0; -1];
y = radial;
z = cross(x, y);
R = [x, y, z];
s = min(max(tau/sum(C.duracoes), 0), 1);
end

function w = vetor_w(Rmais, Rmenos, Rc, h)
dR = (Rmais - Rmenos)/(2*h);
Wx = dR*Rc.';
w = 0.5*[Wx(3,2) - Wx(2,3); Wx(1,3) - Wx(3,1); Wx(2,1) - Wx(1,2)];
end

function [s, ds, dds] = perfil(t, t0, T, ordem)
% Lei temporal s(tau), tau = (t - t0)/T, de 0 a 1 (coeficientes deduzidos no
% relatorio impondo as condicoes de contorno em tau = 0 e tau = 1).
tau = (t - t0)/T;
if tau <= 0
    s = 0; ds = 0; dds = 0;
elseif tau >= 1
    s = 1; ds = 0; dds = 0;
elseif ordem == 3
    s   = 3*tau^2 - 2*tau^3;
    ds  = (6*tau - 6*tau^2)/T;
    dds = (6 - 12*tau)/T^2;
elseif ordem == 7
    s   = 35*tau^4 - 84*tau^5 + 70*tau^6 - 20*tau^7;
    ds  = (140*tau^3 - 420*tau^4 + 420*tau^5 - 140*tau^6)/T;
    dds = (420*tau^2 - 1680*tau^3 + 2100*tau^4 - 840*tau^5)/T^2;
else
    s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
    ds  = (30*tau^2 - 60*tau^3 + 30*tau^4)/T;
    dds = (60*tau - 180*tau^2 + 120*tau^3)/T^2;
end
end

function [p, R, n] = pose_geometrica(s, S)
% Ponto, normal e referencial da ferramenta no parametro s.
[p, n] = ponto_superficie(s, S);
[p2, ~] = ponto_superficie(s + 1e-5, S);
[p1, ~] = ponto_superficie(s - 1e-5, S);
tg = p2 - p1;                         % tangente geometrica (nunca nula na volta)
x = -n;
y = tg - (tg.'*x)*x;  y = y/norm(y);
z = cross(x, y);
R = [x, y, z];
end

function [p, n] = ponto_superficie(s, S)
phi = 2*pi*s;
c = S.centro; r = S.raio;
switch S.tipo
    case 1   % plano inclinado
        Rn = rot_y(S.plano.inclinacao)*rot_x(S.plano.rolagem);
        e1 = Rn(:,1); e2 = Rn(:,2); n = Rn(:,3);
        p = c + r*(cos(phi)*e1 + sin(phi)*e2);
    case 5   % reta no plano inclinado: de c - Lr*d ate c + Lr*d
        Rn = rot_y(S.plano.inclinacao)*rot_x(S.plano.rolagem);
        n = Rn(:,3);
        d = cos(S.reta.direcao)*Rn(:,1) + sin(S.reta.direcao)*Rn(:,2);
        p = c + (2*s - 1)*S.reta.meioComprimento*d;
    case 2   % elipsoide (centro c, semi-eixos a), volta na latitude
        a = S.elipsoide.semieixos; th = S.elipsoide.latitude;
        p = c + [a(1)*sin(th)*cos(phi); a(2)*sin(th)*sin(phi); a(3)*cos(th)];
        n = (p - c)./(a.^2);  n = n/norm(n);
    otherwise % superficie qualquer z = f(x,y)
        Amp = S.ondulada.amplitude; L = S.ondulada.L; k = 2*pi/L;
        x = c(1) + r*cos(phi); y = c(2) + r*sin(phi);
        u = k*(x - c(1)); v = k*(y - c(2));
        z = c(3) + Amp*sin(u)*cos(v);
        fx =  Amp*k*cos(u)*cos(v);
        fy = -Amp*k*sin(u)*sin(v);
        p = [x; y; z];
        n = [-fx; -fy; 1]/sqrt(fx^2 + fy^2 + 1);
end
end

function R = rot_x(a)
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rot_y(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end
