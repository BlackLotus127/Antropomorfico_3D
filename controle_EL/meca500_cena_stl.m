function arquivos = meca500_cena_stl(P, pasta)
% MECA500_CENA_STL  Gera as pecas visuais da tarefa para o 3D (Mechanics
% Explorer): a superficie de teste e o caminho desejado da ponta.
%
%   arquivos = meca500_cena_stl(P)          % grava em controle_EL/cena
%
% Saida: struct com os campos superficie e trajetoria (caminho completo do
% STL; vazio se nao houver). Tudo em metros, no referencial do mundo {W} do
% CAD (p_W = R_W0 p_0 + t_W0), para prender os solidos direto no World Frame.
% Sao so visuais: entram no modelo como solidos fixos, sem efeito na dinamica.
%   tarefa 1: placa do plano inclinado (2 mm de espessura, abaixo da face)
%   tarefa 2: elipsoide inteiro
%   tarefa 3: placa ondulada z = f(x, y)
%   tarefa 5: a mesma placa do plano inclinado (com a reta)
%   tarefa 4: sem superficie (a cena e a mesa com os bercos)
%   todas   : tubo de 1,5 mm de raio ao longo do caminho da ponta
if nargin < 2
    pasta = fullfile(fileparts(mfilename('fullpath')), 'cena');
end
if ~exist(pasta, 'dir'), mkdir(pasta); end
S = P.tarefa;
arquivos = struct('superficie', '', 'trajetoria', '');

%% Caminho desejado da ponta (amostrado no tempo, em {0})
nP = 240;
tt = linspace(S.tInicio, S.tInicio + S.duracao, nP);
cam = zeros(3, nP);  R = zeros(3, 3, nP);
for k = 1:nP
    T = meca500_tarefa(tt(k), P);
    cam(:,k) = T(1:3,4);  R(:,:,k) = T(1:3,1:3);
end
fechado = ~any(S.tipo == [4 5]);   % 4 e 5 sao abertas (comeco ~= fim)
if fechado, cam = cam(:, 1:end-1); R = R(:,:,1:end-1); end   % ultimo = primeiro
% tira pontos repetidos (paradas do ciclo da tarefa 4)
manter = [true, sqrt(sum(diff(cam, 1, 2).^2, 1)) > 1e-4];
cam = cam(:, manter);  R = R(:,:,manter);
[V, F] = tubo(cam, 0.0015, fechado);
arquivos.trajetoria = fullfile(pasta, sprintf('trajetoria_tarefa%d.stl', S.tipo));
gravar_stl(arquivos.trajetoria, para_mundo(V, P), F);

%% Superficie
switch S.tipo
    case {1, 5}
        Rn = rot_y(S.plano.inclinacao)*rot_x(S.plano.rolagem);
        L = 2.2*S.raio;  u = linspace(-L, L, 2);
        [U, W] = ndgrid(u, u);
        topo = S.centro + Rn(:,1)*U(:).' + Rn(:,2)*W(:).';
        [V, F] = placa(topo, size(U), Rn(:,3), 0.002);
    case 2
        [V, F] = elipsoide(S.centro, S.elipsoide.semieixos, 24, 48);
    case 3
        A = S.ondulada.amplitude;  k = 2*pi/S.ondulada.L;  L = 2.2*S.raio;
        u = linspace(-L, L, 45);
        [X, Y] = ndgrid(S.centro(1) + u, S.centro(2) + u);
        Z = S.centro(3) + A*sin(k*(X - S.centro(1))).*cos(k*(Y - S.centro(2)));
        [V, F] = placa([X(:) Y(:) Z(:)].', size(X), [0; 0; 1], 0.002);
    otherwise
        return
end
arquivos.superficie = fullfile(pasta, sprintf('superficie_tarefa%d.stl', S.tipo));
gravar_stl(arquivos.superficie, para_mundo(V, P), F);
end

function Vw = para_mundo(V, P)
Vw = P.T_W0(1:3,1:3)*V + P.T_W0(1:3,4);
end

function [V, F] = tubo(c, r, fechado)
% Tubo de secao circular (8 lados) ao longo dos pontos c (3xN).
n = size(c, 2);  m = 8;  ang = 2*pi*(0:m-1)/m;
V = zeros(3, n*m);
for k = 1:n
    if fechado
        a = c(:, mod(k-2, n)+1);  b = c(:, mod(k, n)+1);
    else
        a = c(:, max(k-1, 1));  b = c(:, min(k+1, n));
    end
    t = (b - a)/max(norm(b - a), eps);
    aux = [0; 0; 1];  if abs(t.'*aux) > 0.9, aux = [1; 0; 0]; end
    e1 = cross(t, aux);  e1 = e1/norm(e1);  e2 = cross(t, e1);
    V(:, (k-1)*m + (1:m)) = c(:,k) + r*(e1*cos(ang) + e2*sin(ang));
end
F = zeros(0, 3);
nSeg = n - 1 + fechado;
for k = 1:nSeg
    i0 = (k-1)*m;  i1 = mod(k, n)*m;
    for j = 1:m
        j2 = mod(j, m) + 1;
        F = [F; i0+j, i1+j, i1+j2; i0+j, i1+j2, i0+j2]; %#ok<AGROW>
    end
end
if ~fechado   % tampas nas pontas
    V = [V, c(:,1), c(:,n)];
    ca = n*m + 1;  cb = n*m + 2;  i0 = (n-1)*m;
    for j = 1:m
        j2 = mod(j, m) + 1;
        F = [F; ca, j2, j; cb, i0+j, i0+j2]; %#ok<AGROW>
    end
end
end

function [V, F] = placa(topo, tam, n, esp)
% Placa fechada: face de cima = pontos da superficie (grade tam), face de
% baixo deslocada de esp ao longo de -n, e paredes laterais.
nu = tam(1);  nv = tam(2);  N = nu*nv;
V = [topo, topo - esp*n];
id = @(i, j) (j-1)*nu + i;
F = zeros(0, 3);
for j = 1:nv-1
    for i = 1:nu-1
        a = id(i,j); b = id(i+1,j); c = id(i+1,j+1); d = id(i,j+1);
        F = [F; a b c; a c d; N+a N+c N+b; N+a N+d N+c]; %#ok<AGROW>
    end
end
borda = [id(1:nu-1, 1), id(nu, 1:nv-1), id(nu:-1:2, nv), id(1, nv:-1:2)];
for k = 1:numel(borda)
    a = borda(k);  b = borda(mod(k, numel(borda)) + 1);
    F = [F; a N+b b; a N+a N+b]; %#ok<AGROW>
end
end

function [V, F] = elipsoide(c, s, nt, nf)
% Malha fechada do elipsoide (polos + aneis de latitude).
th = pi*(1:nt-1)/nt;  fi = 2*pi*(0:nf-1)/nf;
[TH, FI] = ndgrid(th, fi);
V = [c + [0; 0; s(3)], ...
     c + [s(1)*sin(TH(:)).*cos(FI(:)), s(2)*sin(TH(:)).*sin(FI(:)), s(3)*cos(TH(:))].', ...
     c - [0; 0; s(3)]];
na = nt - 1;  id = @(i, j) 1 + (mod(j-1, nf))*na + i;   % i = anel, j = meridiano
F = zeros(0, 3);  sul = size(V, 2);
for j = 1:nf
    F = [F; 1, id(1,j), id(1,j+1); sul, id(na,j+1), id(na,j)]; %#ok<AGROW>
    for i = 1:na-1
        F = [F; id(i,j), id(i+1,j), id(i+1,j+1); id(i,j), id(i+1,j+1), id(i,j+1)]; %#ok<AGROW>
    end
end
end

function gravar_stl(arquivo, V, F)
% STL binario (formato aceito pelo File Solid do Simscape Multibody).
fid = fopen(arquivo, 'w');
if fid < 0, error('Nao consegui gravar %s', arquivo); end
fwrite(fid, zeros(1, 80, 'uint8'), 'uint8');
fwrite(fid, size(F, 1), 'uint32');
for k = 1:size(F, 1)
    a = V(:, F(k,1));  b = V(:, F(k,2));  c = V(:, F(k,3));
    nn = cross(b - a, c - a);  nn = nn/max(norm(nn), eps);
    fwrite(fid, [nn; a; b; c], 'float32');
    fwrite(fid, 0, 'uint16');
end
fclose(fid);
end

function R = rot_x(a)
R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rot_y(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end
