function [M, H1, H2, D, G, Ec, Ep] = meca500_dinamica(q, dq, Pd) %#codegen
% MECA500_DINAMICA  Termos da equacao de Euler-Lagrange do Meca500, montados
% pelos Jacobianos dos centros de massa, como no quadro (09/11):
%
%   0p_cm,i = 0T_i * ip_cm,i       ->  dp_cm,i = 0JL_cm,i * dq
%   0w_i    = 0JA_i * dq
%   Ec_i = 1/2 m_i dp_cm,i' dp_cm,i  +  1/2 0w_i' 0I_i 0w_i,   0I_i = 0R_i iI_i 0R_i'
%   Ep_i = -m_i 0g' 0p_cm,i            Ed = 1/2 sum B_i dq_i^2
%   (+ 1/2 Iact_i dq_i^2: inercia do rotor vista pela junta)
%
% Colunas dos Jacobianos (junta rotativa j <= i, eixo z_(j-1) por o_(j-1)):
%   JL_cm,i(:,j) = z_(j-1) x (p_cm,i - o_(j-1)),    JA_i(:,j) = z_(j-1)
%
% Daí Ec = 1/2 dq' M(q) dq, com
%   M = sum_i [ m_i JL_cm,i' JL_cm,i + JA_i' 0I_i JA_i ] + diag(Iact)
% e a equacao de Lagrange  d/dt(dL/d dq) - dL/dq + dEd/d dq = tau + Qext  fica
%   M ddq + H1 + H2 + D + G = tau + Qext
%   H1_i = sum_j c_ijj dq_j^2                 (centrifugo)
%   H2_i = sum_{j~=k} c_ijk dq_j dq_k         (Coriolis)
%   c_ijk = 1/2 (dM_ij/dq_k + dM_ik/dq_j - dM_jk/dq_i)   (vem de dM/dt dq - 1/2 d(dq'M dq)/dq)
%   D = B.*dq,   G_i = dEp/dq_i = -sum_p m_p JL_cm,p(:,i)' g
%
% As derivadas dM/dq_k saem dos proprios Jacobianos: dM/dt e linear em dq,
% dM/dt = sum_k (dM/dq_k) dq_k, entao dM/dq_k = dM/dt calculado com dq = e_k,
%   dM/dt = sum_i [ m_i (dJL' JL + JL' dJL) + dJA' I JA + JA' dI JA + JA' I dJA ]
%   dz_(j-1) = w_(j-1) x z_(j-1),  dJL(:,j) = dz x (p_cm - o) + z x (dp_cm - do),
%   dJA(:,j) = dz_(j-1),  dI = [w_i]x I - I [w_i]x.
% (Conferido contra a pseudoinercia do livro: meca500_dinamica_pseudoinercia.)
n = 6;
[~, T0i] = meca500_cd(q, Pd);
z = zeros(3, n);  o = zeros(3, n);            % z(:,j) = z_(j-1), o(:,j) = o_(j-1)
for j = 1:n
    z(:,j) = T0i(1:3,3,j);  o(:,j) = T0i(1:3,4,j);
end
pc = zeros(3, n);  I0 = zeros(3,3,n);
JL = zeros(3,n,n);  JA = zeros(3,n,n);        % (:,:,i): Jacobianos do elo i
for i = 1:n
    R = T0i(1:3,1:3,i+1);
    pc(:,i) = T0i(1:3,4,i+1) + R*Pd.cm(:,i);
    I0(:,:,i) = R*Pd.Icm(:,:,i)*R.';
    for j = 1:i
        JL(:,j,i) = cross(z(:,j), pc(:,i) - o(:,j));
        JA(:,j,i) = z(:,j);
    end
end

% --- Matriz de massa e gravidade
M = diag(Pd.Iact);
G = zeros(n,1);  Ep = 0;
for i = 1:n
    M = M + Pd.massa(i)*(JL(:,:,i).'*JL(:,:,i)) + JA(:,:,i).'*I0(:,:,i)*JA(:,:,i);
    G = G - Pd.massa(i)*(JL(:,:,i).'*Pd.g);
    Ep = Ep - Pd.massa(i)*(Pd.g.'*pc(:,i));
end
M = 0.5*(M + M.');

% --- Termos de velocidade (Lagrange): c_ijk a partir de dM/dq_k
H1 = zeros(n,1);  H2 = zeros(n,1);
if any(dq ~= 0)
    dM = zeros(n,n,n);
    for k = 1:n
        e = zeros(n,1);  e(k) = 1;
        dM(:,:,k) = taxa_M(e, z, o, pc, I0, JL, JA, Pd.massa);
    end
    h = zeros(n,1);
    for i = 1:n
        for j = 1:n
            for k = 1:n
                cijk = 0.5*(dM(i,j,k) + dM(i,k,j) - dM(j,k,i));
                if j == k
                    H1(i) = H1(i) + cijk*dq(j)^2;
                else
                    h(i) = h(i) + cijk*dq(j)*dq(k);
                end
            end
        end
    end
    H2 = h;
end

% --- Atrito viscoso (Ed = 1/2 sum B_i dq_i^2)
D = Pd.B.*dq;

% --- Energia cinetica (verificacao e relatorio)
Ec = 0.5*(dq.'*M*dq);
end

function Mp = taxa_M(v, z, o, pc, I0, JL, JA, massa)
% dM/dt para velocidades articulares v (linear em v).
n = 6;
Mp = zeros(n,n);
% velocidades dos frames {j-1}: angular wf(:,j) e da origem dof(:,j)
wf = zeros(3,n);  dof = zeros(3,n);
for j = 2:n
    wf(:,j)  = wf(:,j-1) + z(:,j-1)*v(j-1);
    dof(:,j) = dof(:,j-1) + cross(wf(:,j), o(:,j) - o(:,j-1));
end
for i = 1:n
    dJL = zeros(3,n);  dJA = zeros(3,n);
    dpc = JL(:,:,i)*v;
    wi  = JA(:,:,i)*v;
    for j = 1:i
        dz = cross(wf(:,j), z(:,j));
        dJL(:,j) = cross(dz, pc(:,i) - o(:,j)) + cross(z(:,j), dpc - dof(:,j));
        dJA(:,j) = dz;
    end
    W = [0 -wi(3) wi(2); wi(3) 0 -wi(1); -wi(2) wi(1) 0];
    dI = W*I0(:,:,i) - I0(:,:,i)*W;
    Mp = Mp + massa(i)*(dJL.'*JL(:,:,i) + JL(:,:,i).'*dJL) ...
            + dJA.'*I0(:,:,i)*JA(:,:,i) + JA(:,:,i).'*dI*JA(:,:,i) + JA(:,:,i).'*I0(:,:,i)*dJA;
end
end
