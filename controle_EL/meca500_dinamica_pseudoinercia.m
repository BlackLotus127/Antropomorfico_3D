function [M, H1, H2, D, G, Ec, Ep] = meca500_dinamica_pseudoinercia(q, dq, Pd)
% MECA500_DINAMICA_PSEUDOINERCIA  Mesmos termos de meca500_dinamica, pelo
% metodo da matriz de pseudoinercia do livro (Niku, Cap. 4). Usada SO como
% conferencia (meca500_testes, teste 3): a dinamica do programa e montada
% pelos Jacobianos dos centros de massa, como no quadro (meca500_dinamica).
%
%   tau + Qext = M(q)*ddq + H1(q,dq) + H2(q,dq) + D(dq) + G(q)
%
%   M  : matriz de massa            M_ij = sum_{p=max(i,j)}^6 tr(U_pj J_p U_pi') (+ Iact no diagonal)
%   H1 : termo centrifugo           H1_i = sum_j D_ijj dq_j^2
%   H2 : termo de Coriolis          H2_i = sum_{j~=k} D_ijk dq_j dq_k
%        D_ijk = sum_{p=max(i,j,k)}^6 tr(U_pjk J_p U_pi')
%   D  : atrito viscoso             D = B.*dq   (de Ed = 1/2*sum B_i dq_i^2)
%   G  : termo gravitacional        G_i = sum_{p=i}^6 ( -m_p g' U_pi rbar_p )
%
% Derivadas de 0T_p (juntas rotativas, Q = [0 -1 0 0; 1 0 0 0; 0 0 0 0; 0 0 0 0]):
%   U_pj  = d(0T_p)/dq_j       = Delta_j * 0T_p               (j <= p)
%   U_pjk = d(U_pj)/dq_k       = Delta_min(j,k)*Delta_max(j,k)*0T_p
%   com Delta_j = 0T_(j-1) * Q * inv(0T_(j-1)).
% (Equivale a U_pj = A1...A_(j-1) Q_j A_j...A_p da apostila.)
%
% Ec = 1/2 sum_p tr( (sum_j U_pj dq_j) J_p (sum_k U_pk dq_k)' )   energia cinetica
% Ep = -sum_p m_p g' 0T_p rbar_p                                   energia potencial
n = 6;
[~, T0i] = meca500_cd(q, Pd);
Q = [0 -1 0 0; 1 0 0 0; 0 0 0 0; 0 0 0 0];
Delta = zeros(4,4,n);
for j = 1:n
    Tj = T0i(:,:,j);                       % 0T_(j-1)
    Delta(:,:,j) = Tj*Q/Tj;
end
% U(:,:,p,j) = d(0T_p)/dq_j
U = zeros(4,4,n,n);
for p = 1:n
    Tp = T0i(:,:,p+1);
    for j = 1:p
        U(:,:,p,j) = Delta(:,:,j)*Tp;
    end
end

% --- Matriz de massa
M = zeros(n,n);
for i = 1:n
    for j = i:n
        acc = 0;
        for p = j:n                         % p >= max(i,j) = j
            acc = acc + traco_produto(U(:,:,p,j), Pd.Jp(:,:,p), U(:,:,p,i));
        end
        M(i,j) = acc; M(j,i) = acc;
    end
    M(i,i) = M(i,i) + Pd.Iact(i);
end

% --- Termos de velocidade: D_ijk
H1 = zeros(n,1); H2 = zeros(n,1);
if any(dq ~= 0)
    for i = 1:n
        for j = 1:n
            for k = 1:n
                pmin = max([i j k]);
                a = min(j,k); b = max(j,k);
                Dijk = 0;
                for p = pmin:n
                    Upjk = Delta(:,:,a)*Delta(:,:,b)*T0i(:,:,p+1);
                    Dijk = Dijk + traco_produto(Upjk, Pd.Jp(:,:,p), U(:,:,p,i));
                end
                if j == k
                    H1(i) = H1(i) + Dijk*dq(j)^2;
                else
                    H2(i) = H2(i) + Dijk*dq(j)*dq(k);
                end
            end
        end
    end
end

% --- Atrito viscoso
D = Pd.B.*dq;

% --- Gravidade
g4 = [Pd.g; 0];
G = zeros(n,1);
for i = 1:n
    for p = i:n
        rp = [Pd.cm(:,p); 1];
        G(i) = G(i) - Pd.massa(p)*(g4.'*U(:,:,p,i)*rp);
    end
end

% --- Energias (verificacao e relatorio)
Ec = 0; Ep = 0;
for p = 1:n
    V = zeros(4,4);
    for j = 1:p
        V = V + U(:,:,p,j)*dq(j);
    end
    Ec = Ec + 0.5*traco_produto(V, Pd.Jp(:,:,p), V);
    Ep = Ep - Pd.massa(p)*(g4.'*T0i(:,:,p+1)*[Pd.cm(:,p); 1]);
end
Ec = Ec + 0.5*sum(Pd.Iact.*dq.^2);
end

function t = traco_produto(A, J, B)
% tr(A*J*B') sem formar a matriz completa
t = sum(sum((A*J).*B));
end
