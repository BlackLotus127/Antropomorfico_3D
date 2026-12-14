function [ok, linhas] = meca500_arquivos_cad(modelo)
% MECA500_ARQUIVOS_CAD  Confere os arquivos STEP do braco e da ferramenta e,
% se um modelo Simulink for informado, aponta os solidos do 3D para eles.
%
%   [ok, linhas] = meca500_arquivos_cad()               % so confere
%   [ok, linhas] = meca500_arquivos_cad('Meca500_EL_controle')
%
% Motivo: os blocos File Solid guardam o caminho completo do arquivo. Se a
% pasta do projeto mudar de lugar (ou for baixada de novo), o 3D fica sem o
% braco. Aqui cada caminho e refeito a partir da pasta atual do projeto.
raiz = fileparts(fileparts(mfilename('fullpath')));
pastaCAD = fullfile(raiz, 'Meca500_braco_limpo');
nomes = {'Link 0 (Base).stp', 'Link 1.stp', 'Link 2.stp', 'Link 3.stp', ...
    'Link 4.stp', 'Link 5.stp', 'Link 6 (Flange).stp'};
arquivos = [fullfile(pastaCAD, nomes), {fullfile(raiz, 'ferramenta_vacuo_meca500.step')}];
linhas = {sprintf('Pasta do projeto: %s', raiz)};
ok = true;
reserva = fullfile(tempdir, 'meca500_cad');   % copia fora do MATLAB Drive
for k = 1:numel(arquivos)
    [estado, bom] = conferir(arquivos{k});
    [~, n, e] = fileparts(arquivos{k});
    if ~bom
        % O arquivo da pasta do projeto nao pode ser lido (no MATLAB Online,
        % pasta do Drive com problema). Usa uma copia na pasta temporaria,
        % recriada a partir do proprio meca500_projeto.m quando necessario.
        alt = copia_reserva(reserva, [n e], raiz);
        [estado2, bom] = conferir(alt);
        if bom
            arquivos{k} = alt;
            estado = sprintf('%s -> usando copia temporaria: %s', estado, estado2);
        end
    end
    ok = ok && bom;
    linhas{end+1} = sprintf('  %-28s %s', [n e], estado); %#ok<AGROW>
end
if nargin < 1 || isempty(modelo), return, end

% Corrige os caminhos guardados nos solidos do modelo
if ~bdIsLoaded(modelo), load_system(modelo); end
blocos = find_system(modelo, 'SearchDepth', 1, 'Type', 'Block');
% Tambem as pecas visuais da tarefa (superficie e caminho, em controle_EL/cena)
stl = dir(fullfile(raiz, 'controle_EL', 'cena', '*.stl'));
candidatos = [arquivos, fullfile(raiz, 'controle_EL', 'cena', {stl.name})];
trocados = 0;
for k = 1:numel(blocos)
    try
        atual = get_param(blocos{k}, 'ExtGeomFileName');
    catch
        continue
    end
    if isempty(atual), continue, end
    certo = candidatos(strcmpi(cellfun(@nome_arquivo, candidatos, 'UniformOutput', false), nome_arquivo(atual)));
    if ~isempty(certo) && ~strcmp(atual, certo{1})
        set_param(blocos{k}, 'ExtGeomFileName', certo{1});
        trocados = trocados + 1;
    end
end
if trocados > 0
    linhas{end+1} = sprintf('  %d caminho(s) de CAD corrigido(s) no modelo %s.', trocados, modelo);
end
end

function n = nome_arquivo(caminho)
% Nome do arquivo sem a pasta. Aceita \ e / (um modelo salvo no Windows
% guarda "C:\...\Link 1.stp"; no Linux/macOS o fileparts nao separaria).
n = regexprep(caminho, '^.*[\\/]', '');
end

function [estado, bom] = conferir(arquivo)
bom = false;
if ~isfile(arquivo)
    estado = 'FALTANDO';
    return
end
info = dir(arquivo);
f = fopen(arquivo, 'r');
if f < 0
    estado = sprintf('%.0f kB, SEM PERMISSAO DE LEITURA', info.bytes/1024);
    return
end
cab = fread(f, 64, 'uint8=>uint8').';
fclose(f);
if numel(cab) < 13 || ~strcmp(char(cab(1:13)), 'ISO-10303-21;')
    % Mostra o que foi lido: ajuda a separar arquivo corrompido de arquivo
    % que o MATLAB Drive lista mas nao consegue entregar (pasta com problema).
    if isempty(cab)
        lido = 'nada foi lido (o MATLAB Drive nao entregou o conteudo)';
    else
        txt = char(cab(1:min(16, end)));
        txt(txt < 32 | txt > 126) = '.';
        lido = sprintf('inicio lido: "%s"', txt);
    end
    estado = sprintf('%.0f kB, NAO PARECE UM STEP (%s)', info.bytes/1024, lido);
    return
end
bom = true;
estado = sprintf('ok (%.0f kB)', info.bytes/1024);
end

function alt = copia_reserva(reserva, nome, raiz)
% Caminho da copia temporaria do arquivo; cria a copia se ainda nao existir.
alt = fullfile(reserva, nome);
if isfile(alt), return, end
if ~exist(reserva, 'dir'), mkdir(reserva); end
try
    if strcmpi(nome, 'ferramenta_vacuo_meca500.step')
        copyfile(fullfile(raiz, nome), alt, 'f');   % so ha a copia do projeto
    else
        % Os STEP dos elos ficam guardados (ZIP em base64) no meca500_projeto.m
        fonte = fileread(fullfile(raiz, 'meca500_projeto.m'));
        partes = regexp(fonte, '(?m)^%CAD64 ([A-Za-z0-9+/=]+)', 'tokens');
        partes = [partes{:}];
        bytes = matlab.net.base64decode([partes{:}]);
        zipTemp = [tempname '.zip'];
        f = fopen(zipTemp, 'wb'); fwrite(f, bytes, 'uint8'); fclose(f);
        unzip(zipTemp, reserva);
        delete(zipTemp);
    end
catch
end
end
