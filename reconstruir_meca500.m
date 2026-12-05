function reconstruir_meca500()
% Recria os modelos que faltam a partir do SLX inicial e dos STEP do repositorio.
pasta = fileparts(mfilename('fullpath'));
pastaAnterior = pwd;
restaurarPasta = onCleanup(@() cd(pastaAnterior));
cd(pasta);

modelos = {'Meca500_J1','Meca500_6GL','Meca500_percurso_AB', ...
    'Meca500_AB_com_placa','Meca500_AB_com_garra','Meca500_teste_dedos'};
etapas = {@montar_meca500_completo,@testar_percurso_meca500, ...
    @montar_placa_meca500,@montar_garra_meca500,@montar_teste_dedos_meca500};

assert(isfile(fullfile(pasta,'Meca500_J1.slx')), ...
    'Extraia o ZIP completo do repositorio antes de executar.');
for k = 1:numel(modelos)
    nome = modelos{k};
    caminho = fullfile(pasta,[nome '.slx']);
    if bdIsLoaded(nome) && (~isfile(caminho) || ~strcmp(get_param(nome,'FileName'),caminho))
        assert(strcmp(get_param(nome,'Dirty'),'off'), ...
            'Salve suas alteracoes e feche %s antes de reconstruir.',nome);
        close_system(nome,0);
    end
end

for k = 1:numel(etapas)
    caminho = fullfile(pasta,[modelos{k+1} '.slx']);
    if isfile(caminho), continue, end
    fprintf('Montando %s...\n',modelos{k+1});
    try
        % Carrega explicitamente o modelo de origem desta pasta.
        load_system(fullfile(pasta,[modelos{k} '.slx']));
        etapa = etapas{k};
        etapa();
        assert(isfile(caminho),'A etapa nao gerou %s.',caminho);
    catch erro
        fprintf(2,'Etapa interrompida: %s. Os modelos ja gerados continuam na pasta.\n',modelos{k+1});
        rethrow(erro);
    end
end
open_system(fullfile(pasta,'Meca500_teste_dedos.slx'));
end
