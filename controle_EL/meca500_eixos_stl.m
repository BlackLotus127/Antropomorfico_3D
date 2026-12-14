function arquivos = meca500_eixos_stl(L, nome, normal, pasta)
% MECA500_EIXOS_STL  Ponta de seta e letra (X, Y, Z) de cada eixo de um
% referencial, para o 3D (Mechanics Explorer), onde so ha cores.
%
%   arquivos = meca500_eixos_stl(80, 'base', [1 1 1])
%
% L      : comprimento das barras do eixo [mm] (a seta comeca em L)
% nome   : sufixo dos arquivos (eixo_x_<nome>.stl, ...)
% normal : normal do plano das letras, no proprio referencial (a letra e
%          lida de quem olha do lado da normal)
% Saida  : struct com os campos x, y, z (caminho completo de cada STL).
% Coordenadas em metros, no proprio referencial: o solido e preso direto
% no frame do referencial e acompanha o movimento dele.
if nargin < 4
    pasta = fullfile(fileparts(mfilename('fullpath')), 'cena');
end
if ~exist(pasta, 'dir'), mkdir(pasta); end
L = L/1000;
n = normal(:)/norm(normal);
h = max(0.009, 0.15*L);          % altura da letra
eixo = eye(3);
letras = 'xyz';
for k = 1:3
    e = eixo(:,k);
    % seta: cone de 3,5 mm de raio e 10 mm de comprimento na ponta da barra
    [V, F] = cone(L*e, (L + 0.010)*e, 0.0035);
    % letra: no plano de normal n, depois da seta
    u = [0; 0; 1] - n(3)*n;                     % "para cima" = z projetado
    if norm(u) < 0.3, u = eixo(:,1) - n(1)*n; end
    u = u/norm(u);  r = cross(u, n);           % "para a direita"
    c = (L + 0.010 + 0.004 + 0.6*h)*e;          % centro da letra
    [Vl, Fl] = letra(letras(k), c, r, u, n, h);
    F = [F; Fl + size(V, 2)];  V = [V, Vl];
    arquivos.(letras(k)) = fullfile(pasta, sprintf('eixo_%s_%s.stl', letras(k), nome));
    gravar_stl(arquivos.(letras(k)), V, F);
end
end

function [V, F] = letra(ch, c, r, u, n, h)
w = 0.7*h;
P = @(a, b) c + a*r + b*u;                     % ponto no plano da letra
switch ch
    case 'x', tr = {P(-w/2,-h/2), P(w/2,h/2); P(-w/2,h/2), P(w/2,-h/2)};
    case 'y', tr = {P(-w/2,h/2), P(0,0); P(w/2,h/2), P(0,0); P(0,0), P(0,-h/2)};
    case 'z', tr = {P(-w/2,h/2), P(w/2,h/2); P(w/2,h/2), P(-w/2,-h/2); P(-w/2,-h/2), P(w/2,-h/2)};
end
V = zeros(3, 0);  F = zeros(0, 3);
for k = 1:size(tr, 1)
    [Vb, Fb] = traco(tr{k,1}, tr{k,2}, 0.16*h, 0.0012, n);
    F = [F; Fb + size(V, 2)]; V = [V, Vb]; %#ok<AGROW>
end
end

function [V, F] = traco(p, q, larg, esp, n)
% Barra reta de p a q, com largura larg (no plano) e espessura esp (em n).
d = (q - p)/norm(q - p);
p = p - d*larg/2;  q = q + d*larg/2;            % pontas um pouco alongadas
s = cross(n, d)*larg/2;  t = n*esp/2;
V = [p-s-t, q-s-t, q+s-t, p+s-t, p-s+t, q-s+t, q+s+t, p+s+t];
F = [1 3 2; 1 4 3; 5 6 7; 5 7 8; 1 2 6; 1 6 5; 2 3 7; 2 7 6; 3 4 8; 3 8 7; 4 1 5; 4 5 8];
end

function [V, F] = cone(a, b, r)
m = 16;  ang = 2*pi*(0:m-1)/m;
t = (b - a)/norm(b - a);
aux = [0; 0; 1];  if abs(t.'*aux) > 0.9, aux = [1; 0; 0]; end
e1 = cross(t, aux);  e1 = e1/norm(e1);  e2 = cross(t, e1);
V = [repmat(a, 1, m) + r*(e1*cos(ang) + e2*sin(ang)), b, a];
F = zeros(2*m, 3);
for j = 1:m
    j2 = mod(j, m) + 1;
    F(2*j-1,:) = [j, j2, m+1];
    F(2*j,:)   = [j2, j, m+2];
end
end

function gravar_stl(arquivo, V, F)
fid = fopen(arquivo, 'w');
if fid < 0, error('Nao consegui gravar %s', arquivo); end
fwrite(fid, zeros(1, 80, 'uint8'), 'uint8');
fwrite(fid, size(F, 1), 'uint32');
for k = 1:size(F, 1)
    a = V(:,F(k,1)); b = V(:,F(k,2)); c = V(:,F(k,3));
    nn = cross(b - a, c - a);  nn = nn/max(norm(nn), eps);
    fwrite(fid, [nn; a; b; c], 'float32');
    fwrite(fid, 0, 'uint16');
end
fclose(fid);
end
