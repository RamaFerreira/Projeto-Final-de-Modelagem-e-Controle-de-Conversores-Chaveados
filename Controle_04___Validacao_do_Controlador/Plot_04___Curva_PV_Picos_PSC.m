% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : Plot_05___Curva_PV_Picos_PSC.m
% Objetivo   : Plota em ALTA RESOLUÇÃO (300 DPI) a curva de potência do
%              módulo FV sob sombreamento parcial (PSC) a partir do
%              Simulink 'Rastreadores_GMPPTs.slx' (sinal W_PSC e, se
%              disponível, V_PSC), detectando e destacando automaticamente
%              todos os Picos Locais (LMPP) e o Pico Global (GMPP) para
%              comprovar que o Segmental P&J rastreou o maior pico!
% =========================================================================
% COMO USAR:
%   1) No bloco To Workspace do Simulink 'Rastreadores_GMPPTs.slx':
%        - Configure Variable name = W_PSC   (NÃO escreva 'out.W_PSC'!)
%        - Save format = Timeseries
%        - (OPCIONAL RECOMENDADO) Coloque também um To Workspace na saída V
%          com Variable name = V_PSC para o eixo X sair em Tensão [V]!
%   2) Rode a simulação no Simulink 'Rastreadores_GMPPTs.slx';
%   3) Execute este script (ele NÃO apaga 'out' do Workspace!).
% =========================================================================
close all; clc;

%% ========================================================================
%  1. CONFIGURAÇÕES DO ENSAIO — [PREENCHER SE MUDAR IRRADIÂNCIA / TEMP.]
%  ========================================================================
T_op_C    = 50;                                      % Temperatura [°C]
desc_psc  = 'G_1 = 600 W/m^2 | G_2..G_6 = 1000 W/m^2 (1/6 sombreado)';

% (Opcional) Coloque o valor rastreado pelo seu GMPPT para traçar uma linha
% horizontal de prova no gráfico (deixe NaN se não quiser exibir a linha):
P_rastreado_GMPPT = NaN;   % Ex.: 436.2  (ou NaN para não desenhar)

salvarPNG = true;          % true = salva em 300 DPI em Figuras_Simulink/

%% ========================================================================
%  2. EXTRAÇÃO SEGURA DOS SINAIS DO WORKSPACE (W_PSC e opcionalmente V_PSC)
%  ========================================================================
if ~exist('out', 'var') && ~exist('W_PSC', 'var')
    error(['Variável ''out'' (nem ''W_PSC'') encontrada no Workspace!\n' ...
           'Rode primeiro o Simulink ''Rastreadores_GMPPTs.slx'' com o To Workspace ' ...
           'configurado como Variable name = W_PSC (Format = Timeseries).']);
end

[t_p, P_raw] = extrair_sinal_seguro('W_PSC');

% Verifica se V_PSC também foi exportado para plotar P x V (muito mais didático!)
tem_V = false;
try
    [t_v, V_raw] = extrair_sinal_seguro('V_PSC');
    if numel(V_raw) >= 10 && (max(V_raw) - min(V_raw)) > 5
        tem_V = true;
    end
catch
    tem_V = false;
end

% Remove eventuais valores negativos/NaN das bordas
P_raw = max(P_raw, 0);

if tem_V
    % Interpola V_raw na mesma base de tempo de P_raw se necessário
    if numel(t_v) ~= numel(t_p) || max(abs(t_v - t_p)) > 1e-9
        V_plot = interp1(t_v, V_raw, t_p, 'linear', 'extrap');
    else
        V_plot = V_raw;
    end
    % Ordena por tensão crescente para a curva P-V ficar limpa
    [x_vec, ord] = sort(V_plot);
    P_vec        = P_raw(ord);
    x_label_str  = 'Tensão do Módulo FV — V_{PV} (V)';
    x_unit       = 'V';
    sufixo_fig   = 'Curva_PV_Picos_PSC';
else
    x_vec        = t_p;
    P_vec        = P_raw;
    x_label_str  = 'Tempo de Varredura (s)';
    x_unit       = 's';
    sufixo_fig   = 'Curva_Potencia_Picos_PSC';
end

%% ========================================================================
%  3. DETECÇÃO AUTOMÁTICA DE TODOS OS PICOS (LMPP e GMPP)
%     (Sem depender de Signal Processing Toolbox!)
%  ========================================================================
% Reamostra em grade uniforme de 600 pontos para eliminar micro-ruído na detecção
[x_u, iu] = unique(x_vec, 'stable');
P_u       = P_vec(iu);
x_grid    = linspace(min(x_u), max(x_u), 600).';
P_grid    = interp1(x_u, P_u, x_grid, 'linear');

% Suavização leve (média móvel de 7 pontos) APENAS para localizar índices dos picos
k_win   = ones(7, 1) / 7;
P_sm    = conv(P_grid, k_win, 'same');
P_sm(1:3)       = P_grid(1:3);
P_sm(end-2:end) = P_grid(end-2:end);

% Máximos locais acima de 15% do pico global e separados por >= 8% do eixo X
P_max_all  = max(P_grid);
min_dist   = round(0.08 * numel(x_grid));
cand_idx   = find((P_sm(2:end-1) > P_sm(1:end-2)) & ...
                  (P_sm(2:end-1) >= P_sm(3:end)) & ...
                  (P_grid(2:end-1) > 0.15 * P_max_all)) + 1;

% Filtra picos muito próximos mantendo o maior de cada vizinhança
idx_picos = [];
[~, ord_pk] = sort(P_grid(cand_idx), 'descend');
for k = 1:numel(ord_pk)
    c = cand_idx(ord_pk(k));
    if isempty(idx_picos) || all(abs(c - idx_picos) >= min_dist)
        % Refina no dado original (sem suavização) na janela +/- 10 pontos
        j1 = max(1, c - 10);
        j2 = min(numel(P_grid), c + 10);
        [~, rel] = max(P_grid(j1:j2));
        idx_picos(end+1) = j1 + rel - 1; %#ok<AGROW>
    end
end
idx_picos = sort(idx_picos);

% Identifica qual pico é o Global (GMPP) e quais são Locais (LMPP)
P_picos = P_grid(idx_picos);
x_picos = x_grid(idx_picos);
[P_gmpp, pos_gmpp] = max(P_picos);
x_gmpp  = x_picos(pos_gmpp);

%% ========================================================================
%  4. RELATÓRIO NO COMMAND WINDOW
%  ========================================================================
fprintf('\n=========================================================================\n');
fprintf('  CARACTERÍSTICA DE POTÊNCIA SOB SOMBREAMENTO PARCIAL (PSC)\n');
fprintf('=========================================================================\n');
fprintf('  Módulo FV    : CS6W-550MS (Half-Cell) | T = %.0f °C\n', T_op_C);
fprintf('  Condição PSC : %s\n', strrep(desc_psc, '\rightarrow', '->'));
fprintf('  Picos Detectados (%d no total):\n', numel(idx_picos));
n_lmpp = 0;
for k = 1:numel(idx_picos)
    if k == pos_gmpp
        fprintf('    [GMPP] Pico Global  : %6.2f W  (@ %.2f %s)  <-- MAIOR PICO!\n', ...
                P_picos(k), x_picos(k), x_unit);
    else
        n_lmpp = n_lmpp + 1;
        fprintf('    [LMPP %d] Pico Local : %6.2f W  (@ %.2f %s)  (%.1f%% menor que o GMPP)\n', ...
                n_lmpp, P_picos(k), x_picos(k), x_unit, (1 - P_picos(k)/P_gmpp)*100);
    end
end
if ~isnan(P_rastreado_GMPPT)
    fprintf('  Rastreado pelo GMPPT  : %6.2f W  (Eficiência = %.2f%%)\n', ...
            P_rastreado_GMPPT, min(100, P_rastreado_GMPPT/P_gmpp*100));
end
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURA EM ALTA RESOLUÇÃO (300 DPI) — SOMENTE A CURVA DE POTÊNCIA
%  ========================================================================
cor_azul     = [0.05 0.33 0.76];
cor_verde    = [0.06 0.56 0.28];
cor_vermelho = [0.80 0.12 0.14];
cor_cinza    = [0.45 0.45 0.45];

fig = figure('Name', 'Curva de Potência sob Sombreamento Parcial (PSC)', ...
             'Color', 'w', 'Position', [90 70 1120 560]);
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');

% Área sombreada sutil sob a curva (visual limpo para slides)
area(ax, x_grid, P_grid, 'FaceColor', cor_azul, 'FaceAlpha', 0.08, ...
     'EdgeColor', 'none', 'HandleVisibility', 'off');

% Curva principal de potência em PSC
plot(ax, x_grid, P_grid, 'Color', cor_azul, 'LineWidth', 2.2, ...
     'DisplayName', 'Curva de Potência do Módulo em PSC');

% Linha tracejada no nível do GMPP
yline(ax, P_gmpp, '--', 'Color', cor_verde, 'LineWidth', 1.2, ...
      'DisplayName', sprintf('Nível do Pico Global — GMPP (%.1f W)', P_gmpp));

% Linha opcional do valor rastreado pelo algoritmo GMPPT
if ~isnan(P_rastreado_GMPPT)
    yline(ax, P_rastreado_GMPPT, ':', 'Color', [0.86 0.42 0.04], 'LineWidth', 1.6, ...
          'DisplayName', sprintf('Potência Rastreada pelo Segmental P&J (%.1f W)', P_rastreado_GMPPT));
end

% Marcação dos Picos Locais (LMPP) e do Pico Global (GMPP)
ja_leg_lmpp = false;
n_lmpp = 0;
dx_span = max(x_grid) - min(x_grid);

for k = 1:numel(idx_picos)
    xk = x_picos(k);
    pk = P_picos(k);

    if k == pos_gmpp
        % Linha guia vertical até o GMPP
        plot(ax, [xk xk], [0 pk], ':', 'Color', cor_verde, 'LineWidth', 1.2, 'HandleVisibility', 'off');
        % Marcador de destaque do GMPP
        plot(ax, xk, pk, 'p', 'MarkerSize', 14, 'MarkerEdgeColor', [0.02 0.35 0.16], ...
             'MarkerFaceColor', cor_verde, 'LineWidth', 1.2, ...
             'DisplayName', sprintf('GMPP (Maior Pico): %.1f W', pk));

        if tem_V
            txt_gmpp = sprintf('  GMPP (Global)\n  %.1f W @ %.1f V', pk, xk);
        else
            txt_gmpp = sprintf('  GMPP (Global)\n  %.1f W', pk);
        end
        % Posiciona o rótulo à esquerda se estiver perto da borda direita
        if xk > min(x_grid) + 0.72 * dx_span
            text(ax, xk - 0.025*dx_span, pk + 0.06*P_gmpp, txt_gmpp, ...
                 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom', ...
                 'Color', cor_verde, 'FontWeight', 'bold', 'FontSize', 10.5, ...
                 'BackgroundColor', [0.94 0.99 0.95], 'EdgeColor', cor_verde, 'Margin', 4);
        else
            text(ax, xk + 0.02*dx_span, pk + 0.06*P_gmpp, txt_gmpp, ...
                 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom', ...
                 'Color', cor_verde, 'FontWeight', 'bold', 'FontSize', 10.5, ...
                 'BackgroundColor', [0.94 0.99 0.95], 'EdgeColor', cor_verde, 'Margin', 4);
        end
    else
        n_lmpp = n_lmpp + 1;
        plot(ax, [xk xk], [0 pk], ':', 'Color', cor_cinza, 'LineWidth', 1.0, 'HandleVisibility', 'off');
        if ~ja_leg_lmpp
            plot(ax, xk, pk, 'o', 'MarkerSize', 9, 'MarkerEdgeColor', cor_vermelho, ...
                 'MarkerFaceColor', cor_vermelho, 'LineWidth', 1.2, ...
                 'DisplayName', sprintf('LMPP (Pico Local): %.1f W', pk));
            ja_leg_lmpp = true;
        else
            plot(ax, xk, pk, 'o', 'MarkerSize', 9, 'MarkerEdgeColor', cor_vermelho, ...
                 'MarkerFaceColor', cor_vermelho, 'LineWidth', 1.2, 'HandleVisibility', 'off');
        end

        if tem_V
            txt_lmpp = sprintf('LMPP %d (Local)\n%.1f W @ %.1f V', n_lmpp, pk, xk);
        else
            txt_lmpp = sprintf('LMPP %d (Local)\n%.1f W', n_lmpp, pk);
        end
        text(ax, xk, pk + 0.06*P_gmpp, txt_lmpp, ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
             'Color', cor_vermelho, 'FontWeight', 'bold', 'FontSize', 9.8, ...
             'BackgroundColor', [1.0 0.95 0.95], 'EdgeColor', cor_vermelho, 'Margin', 4);
    end
end

xlim(ax, [min(x_grid), max(x_grid)]);
ylim(ax, [0, P_gmpp * 1.24]);
xlabel(ax, x_label_str, 'FontSize', 11.5, 'FontWeight', 'bold');
ylabel(ax, 'Potência do Módulo FV — P_{PV} (W)', 'FontSize', 11.5, 'FontWeight', 'bold');
title(ax, sprintf('Picos de Potência sob Sombreamento Parcial — CS6W-550MS (T = %.0f °C | %s)', ...
      T_op_C, desc_psc), 'FontSize', 12, 'FontWeight', 'bold');
legend(ax, 'Location', 'northwest', 'FontSize', 9.8);
set(ax, 'FontSize', 10.5);

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_Simulink');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    arq = fullfile(pasta, sprintf('GMPPT_00_%s.png', sufixo_fig));
    drawnow;
    try
        exportgraphics(fig, arq, 'Resolution', 300);
    catch
        print(fig, arq, '-dpng', '-r300');
    end
    fprintf('  [OK] Figura salva em 300 DPI:\n       %s\n', arq);
end

%% ========================================================================
%  FUNÇÃO AUXILIAR: EXTRAÇÃO SEGURA (SUPORTA out.W_PSC, W_PSC, TIMESERIES)
%  ========================================================================
function [t, y] = extrair_sinal_seguro(nome)
    s = [];
    if evalin('base', 'exist(''out'', ''var'')')
        out_obj = evalin('base', 'out');
        % Tenta out.get('W_PSC'), out.W_PSC ou out.get('out.W_PSC')
        try
            s = out_obj.get(nome);
        catch
            try
                s = out_obj.(nome);
            catch
                try
                    s = out_obj.get(['out.', nome]);
                catch
                    s = [];
                end
            end
        end
    end
    if isempty(s) && evalin('base', sprintf('exist(''%s'', ''var'')', nome))
        s = evalin('base', nome);
    end
    if isempty(s)
        error('Sinal ''%s'' não encontrado em ''out'' nem no Workspace!', nome);
    end

    if isa(s, 'timeseries')
        t = double(s.Time(:));
        y = double(squeeze(s.Data));
        if size(y, 1) ~= numel(t), y = y.'; end
        y = y(:, 1);
    elseif isstruct(s) && isfield(s, 'time') && isfield(s, 'signals')
        t = double(s.time(:));
        y = double(s.signals.values(:, 1));
    elseif isnumeric(s) && size(s, 2) >= 2
        t = double(s(:, 1));
        y = double(s(:, 2));
    else
        error('Formato não reconhecido para ''%s''. Use Save format = Timeseries no To Workspace.', nome);
    end
end
