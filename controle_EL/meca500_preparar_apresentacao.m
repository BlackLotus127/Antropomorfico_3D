function meca500_preparar_apresentacao(tarefas)
% MECA500_PREPARAR_APRESENTACAO  Deixa as tarefas prontas e ja compiladas.
%
%   meca500_preparar_apresentacao          % tarefas 1 a 5
%   meca500_preparar_apresentacao([1 4])   % so algumas
%
% Para cada tarefa: monta o modelo com as opcoes padrao da interface,
% salva como "modelo pronto" (Meca500_pronto_tarefaK.slx + .mat, os mesmos
% arquivos do botao "Salvar como modelo pronto") e simula uma vez. A
% primeira simulacao de cada modelo compila os blocos (cerca de 30 s no
% MATLAB Online); o resultado fica guardado na pasta temporaria da sessao.
% Depois, na interface, "Abrir modelo pronto" + "3. Simular" comeca em
% poucos segundos. Rode na MESMA sessao do MATLAB em que vai apresentar
% (fechar o MATLAB Online apaga a pasta temporaria).
if nargin < 1, tarefas = 1:5; end
aqui = fileparts(mfilename('fullpath'));
addpath(aqui, fileparts(aqui));
meca500_ambiente();
% Mesmas opcoes que a interface usa por padrao (ts 0,5 s, 2%, zeta 1,
% sem incerteza, 5a ordem, so {0} e {T} no 3D): assim a interface reconhece
% o modelo pronto e nao monta de novo.
o = struct('ts', 0.5, 'criterio', 0.02, 'zeta', 1.0, 'incerteza', 0, ...
    'ordem', 5, 'referenciaisDH', false);
total = tic;
for t = tarefas
    fprintf('\n===== Tarefa %d: montando =====\n', t);
    if bdIsLoaded('Meca500_EL_controle'), close_system('Meca500_EL_controle', 0); end
    evalc('meca500_montar_simulink(t, o);');
    nome = sprintf('Meca500_pronto_tarefa%d', t);
    arq = fullfile(aqui, [nome '.slx']);
    if bdIsLoaded(nome), close_system(nome, 0); end
    save_system('Meca500_EL_controle');
    close_system('Meca500_EL_controle', 0);
    copyfile(fullfile(aqui, 'Meca500_EL_controle.slx'), arq, 'f');
    save(strrep(arq, '.slx', '.mat'), 'o');
    load_system(arq);
    meca500_arquivos_cad(nome);
    assignin('base', 'P', meca500_parametros(t, 1, o));
    fprintf('Tarefa %d: simulando uma vez para compilar (pode levar ~40 s)...\n', t);
    tt = tic;
    sim(nome);
    fprintf('Tarefa %d pronta (%.0f s).\n', t, toc(tt));
    close_system(nome, 0);
end
fprintf(['\nTudo pronto em %.1f min. Na interface: escolha a tarefa -> "Abrir modelo pronto"' ...
    ' -> "3. Simular". Nao feche o MATLAB ate a apresentacao.\n'], toc(total)/60);
end
