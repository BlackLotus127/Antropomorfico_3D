function meca500_ambiente()
% MECA500_AMBIENTE  Prepara o MATLAB para rodar o projeto sem encher a pasta
% do projeto de arquivos temporarios.
%
% Os blocos MATLAB Function do Simulink geram, a cada simulacao, uma pasta
% "slprj" e arquivos ".slxc" com o codigo compilado. Por padrao eles vao para
% a pasta atual, isto e, para dentro do projeto. No MATLAB Online a pasta do
% projeto fica no MATLAB Drive, e cada arquivo novo entra na sincronizacao
% do Drive: com centenas de arquivos o navegador de pastas da "unexpected
% error", o MATLAB nao acha arquivos ("Can't open file") e pode travar.
% Aqui esses arquivos passam a ir para uma pasta temporaria do sistema
% (fora do Drive), e as sobras de execucoes antigas sao apagadas.
persistent pronto
aqui = fileparts(mfilename('fullpath'));
raiz = fileparts(aqui);
limpar_copias(aqui, raiz);   % sempre (barato)
if ~isempty(pronto), return; end
cache = fullfile(tempdir, 'meca500_cache');
if ~exist(cache, 'dir'), mkdir(cache); end
try
    Simulink.fileGenControl('set', 'CacheFolder', cache, 'CodeGenFolder', cache, ...
        'createDir', true);
catch
    % sem Simulink (ou versao antiga): nada a fazer
end
% Sobras de execucoes antigas dentro do projeto
for p = {raiz, aqui}
    d = fullfile(p{1}, 'slprj');
    if exist(d, 'dir')
        try, rmdir(d, 's'); catch, end
    end
    sobras = dir(fullfile(p{1}, '*.slxc'));
    for k = 1:numel(sobras)
        try, delete(fullfile(p{1}, sobras(k).name)); catch, end
    end
end
rehash;   % arquivos trocados por fora (ex.: copia nova no Drive) sao relidos
pronto = true;
end

function limpar_copias(aqui, raiz)
% Copias soltas dos modelos fora do lugar certo (ex.: salvas na raiz do
% projeto ou na pasta atual) ficam mais acima no path e "sombreiam" o modelo
% verdadeiro: o Simulink abre a copia antiga e a simulacao/graficos falham.
% Elas sao renomeadas (nao apagadas) para *_copia_antiga.slx.
certos = {fullfile(aqui, 'Meca500_EL_controle.slx'), ...
    fullfile(raiz, 'Meca500_braco_limpo', 'Meca500_braco_6GL.slx')};
locais = unique({raiz, aqui, pwd});
for c = 1:numel(certos)
    [pastaCerta, nome] = fileparts(certos{c});
    for p = locais
        if strcmp(p{1}, pastaCerta), continue; end
        arq = fullfile(p{1}, [nome '.slx']);
        if isfile(arq)
            try
                if bdIsLoaded(nome), close_system(nome, 0); end
            catch
            end
            novo = fullfile(p{1}, sprintf('%s_copia_antiga_%s.slx', nome, datestr(now, 'yyyymmdd_HHMMSS')));
            try
                movefile(arq, novo);
                fprintf('Copia solta de %s.slx renomeada para %s (o modelo certo fica em %s).\n', ...
                    nome, novo, pastaCerta);
            catch erro
                warning('meca500:copia', 'Apague a copia solta %s (ela atrapalha o Simulink): %s', arq, erro.message);
            end
        end
    end
end
end
