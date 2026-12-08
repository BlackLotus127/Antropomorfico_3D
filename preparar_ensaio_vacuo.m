function preparar_ensaio_vacuo(modelo)
% Rode em uma copia da celula com o percurso da bolinha carregado.
load_system(modelo);
mw = get_param(modelo,'ModelWorkspace');
dados = getVariable(mw,'trajJ1');
tempo = dados(:,1);
q = zeros(numel(tempo),6);
for j = 1:6
    dados = getVariable(mw,sprintf('trajJ%d',j));
    assert(isequal(tempo,dados(:,1)), 'Os seis eixos precisam usar o mesmo tempo.');
    q(:,j) = dados(:,2);
end
assert(tempo(end) >= 7, 'Carregue o percurso da bolinha primeiro.');
ensaio = (0:0.01:8.5).';
q = interp1(tempo,q,min(ensaio,7));
altura = zeros(size(ensaio));
for k = 1:numel(ensaio)
    dados = meca500_projeto('calculos',q(k,:));
    T = dados.T_flange;
    altura(k) = T(3,4) + 0.080*T(3,3);
end
assert(abs(interp1(ensaio,altura,5)+0.03063) < 0.001, ...
    'A ventosa precisa chegar ao topo da esfera em A.');
for j = 1:6
    assignin(mw,sprintf('trajJ%d',j),[ensaio q(:,j)]);
end
assignin(mw,'alturaVentosa',[ensaio altura]);
set_param(modelo,'StopTime','8.5');
end
