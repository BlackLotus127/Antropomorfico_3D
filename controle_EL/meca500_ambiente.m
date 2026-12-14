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
aqui = fileparts(mfilename('fullpath'));
raiz = fileparts(aqui);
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
