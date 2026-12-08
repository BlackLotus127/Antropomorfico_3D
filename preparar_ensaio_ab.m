function preparar_ensaio_ab(modelo)
% Rode na Command Window, numa copia do ensaio vertical.
load_system(modelo);
ajustar_percurso_bolinha(modelo);
mw = get_param(modelo,'ModelWorkspace');
sinal = getVariable(mw,'trajJ1');
t = sinal(:,1);
q = zeros(numel(t),6);
for j = 1:6
    sinal = getVariable(mw,sprintf('trajJ%d',j));
    q(:,j) = sinal(:,2);
end
p = zeros(numel(t),3);
n = p;
for k = 1:numel(t)
    dados = meca500_projeto('calculos',q(k,:));
    T = dados.T_flange;
    n(k,:) = -T(1:3,3).';
    p(k,:) = T(1:3,4).' - 0.105*n(k,:);
end
dt = t(2)-t(1);
v = [zeros(1,3); (p(3:end,:)-p(1:end-2,:))/(2*dt); zeros(1,3)];
assignin(mw,'referenciaVacuoAB',[t p v n]);
end
