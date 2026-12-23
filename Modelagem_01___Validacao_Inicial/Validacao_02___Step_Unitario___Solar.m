% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD (Gholizadeh et al., 2025)
% Etapa 04.2 : Validação do Ganho Estático no Circuito Solar Real (Simulink)
%              Extrai Vg, Vo e Pg de "Boost_Modificado_VMC_LCD___Solar.slx"
%              e verifica se o ponto nominal (Vg = 41,7 V, Vo = 400 V) e o
%              degrau em Vo (400 -> 401 V) batem com Gb(D) = (1+D^2)/(1-D).
% =========================================================================
clear; clc; close all;

%% 1. PARÂMETROS E EQUAÇÃO TEÓRICA DO AUTOR
mdl = 'Boost_Modificado_VMC_LCD___Solar';
pasta_atual = fileparts(mfilename('fullpath'));
pasta_fig   = fullfile(pasta_atual, 'Figuras_Validacao_Inicial');
if ~exist(pasta_fig, 'dir'), mkdir(pasta_fig); end

% Carrega o modelo Solar e lê a razão cíclica D configurada no bloco 'D'
load_system(fullfile(pasta_atual, [mdl '.slx']));
D_nom    = str2double(get_param([mdl '/D'], 'PulseWidth')) / 100;
Gb_autor = (1 + D_nom^2) / (1 - D_nom);   % Ganho estático teórico do autor
invGb    = 1 / Gb_autor;                  % Relação inversa esperada: Vg / Vo = 1 / Gb

%% 2. EXECUTA O CIRCUITO SOLAR REAL NO SIMULINK E EXTRAI Vg(t), Vo(t) e Pg(t)
fprintf('Simulando circuito real Solar (%s.slx)...\n', mdl);
[t_vg, Vg, t_vo, Vo, t_pg, Pg] = simular_e_extrair_solar(mdl, '1.2');

%% 3. CÁLCULO DAS MÉDIAS EM REGIME PERMANENTE (ANTES E DEPOIS DO DEGRAU EM 0,5 s)
% Janela 1 (Antes do degrau -> Ponto Nominal Vo = 400 V): [0,35 ; 0,48] s
% Janela 2 (Depois do degrau -> Vo = 401 V)             : [1,00 ; 1,20] s
media_janela = @(t, y, t1, t2) trapz(t(t>=t1 & t<=t2), y(t>=t1 & t<=t2)) / ...
                               (t(find(t>=t1 & t<=t2, 1, 'last')) - t(find(t>=t1 & t<=t2, 1, 'first')));

Vo_pre = media_janela(t_vo, Vo, 0.35, 0.48);
Vg_pre = media_janela(t_vg, Vg, 0.35, 0.48);
Pg_pre = media_janela(t_pg, Pg, 0.35, 0.48);

Vo_pos = media_janela(t_vo, Vo, 1.00, 1.20);
Vg_pos = media_janela(t_vg, Vg, 1.00, 1.20);

% 1) Ganho Estático no Ponto Nominal (Vo / Vg)
Gb_solar_nom  = Vo_pre / Vg_pre;
erro_nom_pct  = abs(Gb_solar_nom - Gb_autor) / Gb_autor * 100;
Vg_teor_nom   = Vo_pre / Gb_autor;

% 2) Ganho Incremental no Degrau Unitário (dVg / dVo e dVo / dVg)
dVo           = Vo_pos - Vo_pre;
dVg           = Vg_pos - Vg_pre;
invGb_degrau  = dVg / dVo;
Gb_degrau     = dVo / dVg;
erro_deg_pct  = abs(Gb_degrau - Gb_autor) / Gb_autor * 100;

%% 4. RELATÓRIO NO COMMAND WINDOW
fprintf('=========================================================================\n');
fprintf('  VALIDAÇÃO DO GANHO ESTÁTICO — CIRCUITO SOLAR REAL (SIMULINK)\n');
fprintf('=========================================================================\n');
fprintf('  Razão Cíclica (bloco D)              : D = %.6f (%.4f%%)\n', D_nom, D_nom*100);
fprintf('  Ganho Teórico (Autor)                : Gb = %.4f  (1/Gb = %.5f)\n', Gb_autor, invGb);
fprintf('  -----------------------------------------------------------------------\n');
fprintf('  [A] PONTO NOMINAL (t = 0,35 a 0,48 s)\n');
fprintf('      Vo medido (Barramento CC)        : %.3f V\n', Vo_pre);
fprintf('      Vg medido (Módulo FV)            : %.3f V  (Teórico Vo/Gb = %.3f V)\n', Vg_pre, Vg_teor_nom);
fprintf('      Pg medido (Potência FV)          : %.2f W\n', Pg_pre);
fprintf('      Ganho Estático Real (Vo/Vg)      : %.4f  (Erro vs. Autor = %.3f%%)\n', Gb_solar_nom, erro_nom_pct);
fprintf('  -----------------------------------------------------------------------\n');
fprintf('  [B] DEGRAU UNITÁRIO EM Vo (t = 0,5 s: %.1f V -> %.1f V)\n', Vo_pre, Vo_pos);
fprintf('      Variação dVo medida              : %+.4f V\n', dVo);
fprintf('      Variação dVg medida              : %+.4f V  (Teórico = %+.4f V)\n', dVg, dVo * invGb);
fprintf('      Razão dVg/dVo medida             : %.5f  (Teórico 1/Gb = %.5f)\n', invGb_degrau, invGb);
fprintf('      Ganho Estático no Degrau (dVo/dVg): %.4f  (Erro vs. Autor = %.3f%%)\n', Gb_degrau, erro_deg_pct);
fprintf('=========================================================================\n');

%% 5. FIGURA 3 — VALIDAÇÃO DO GANHO ESTÁTICO NO CIRCUITO SOLAR (Vo e Vg)
fig = figure('Name', 'Validacao Ganho Estatico - Circuito Solar (Simulink)', ...
             'Color', 'w', 'Position', [80, 60, 1020, 640]);

% --- Subplot 1: Degrau Unitário no Barramento CC Vo ---
subplot(2, 1, 1); hold on; grid on; box on;
plot(t_vo, Vo, 'Color', [0.06 0.25 0.65], 'LineWidth', 1.8, 'DisplayName', 'Barramento CC V_o(t) — Simulink (Real)');
xlim([0.30 1.20]);
ylim([Vo_pre - 0.4, Vo_pos + 0.5]);
ylabel('V_o  [V]', 'FontSize', 11.5, 'FontWeight', 'bold');
title('Degrau Unitário no Barramento CC (400 V \rightarrow 401 V) — Circuito Solar Real', ...
      'FontSize', 12.5, 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 9.5);
set(gca, 'FontSize', 10.5);

% --- Subplot 2: Resposta Real em Vg vs. Valor Teórico do Autor (Vo / Gb) ---
subplot(2, 1, 2); hold on; grid on; box on;
plot(t_vg, Vg, 'Color', [0.85 0.35 0.05], 'LineWidth', 1.6, 'DisplayName', 'Tensão de Entrada V_g(t) — Simulink (Real)');
plot([0.30 0.50], [Vg_teor_nom Vg_teor_nom], '--k', 'LineWidth', 1.7, ...
     'DisplayName', sprintf('Teórico (Autor): V_o / G_b = %.3f V \\rightarrow %.3f V', Vg_teor_nom, Vo_pos/Gb_autor));
plot([0.50 1.20], [Vo_pos/Gb_autor Vo_pos/Gb_autor], '--k', 'LineWidth', 1.7, 'HandleVisibility', 'off');

% Caixa de resumo da validação
text(0.86, Vg_pre - 0.015, sprintf(['Validação Solar (D = %.4f):\n' ...
                                    '\\bullet Ponto Nominal: V_o/V_g = %.3f (Erro %.2f%%)\n' ...
                                    '\\bullet Degrau: \\DeltaV_g/\\DeltaV_o = %.4f (1/G_b = %.4f)\n' ...
                                    '\\bullet Potência FV: P_g = %.1f W'], ...
                                    D_nom, Gb_solar_nom, erro_nom_pct, invGb_degrau, invGb, Pg_pre), ...
     'FontSize', 9.2, 'BackgroundColor', [0.95 0.99 0.96], ...
     'EdgeColor', [0.05 0.48 0.28], 'LineWidth', 1.2, 'Margin', 5);

xlim([0.30 1.20]);
ylim([min(Vg_pre, Vg_teor_nom) - 0.14, max(Vg_pos, Vo_pos/Gb_autor) + 0.22]);
xlabel('Tempo  [s]', 'FontSize', 11.5, 'FontWeight', 'bold');
ylabel('V_g  [V]', 'FontSize', 11.5, 'FontWeight', 'bold');
title(sprintf('Resposta em V_g(t): %.3f V \\rightarrow %.3f V  (\\DeltaV_g = %+.3f V | Teórico = %+.3f V)', ...
      Vg_pre, Vg_pos, dVg, dVo*invGb), 'FontSize', 12, 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 9.2);
set(gca, 'FontSize', 10.5);

salvar_figura_hd(fig, fullfile(pasta_fig, '04_3___Validacao_Ganho_Estatico_Solar_Simulink.png'));
fprintf('  [OK] Figura salva em: %s\n', pasta_fig);

%% ========================================================================
%  FUNÇÕES AUXILIARES (EXTRAÇÃO LIMPA DIRETO DO BUS SELECTOR DO SIMULINK)
%  ========================================================================
function [t_vg, Vg, t_vo, Vo, t_pg, Pg] = simular_e_extrair_solar(mdl, stop_time_str)
    bs_list = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'BusSelector');
    bs = bs_list{1};
    ph = get_param(bs, 'PortHandles');
    nomes = strrep(strrep(get_param(bs, 'OutputSignalNames'), '<', ''), '>', '');

    idx_vg = find(strcmp(nomes, 'Vg'), 1);
    idx_vo = find(strcmp(nomes, 'Vo'), 1);
    idx_pg = find(strcmp(nomes, 'Pg'), 1);

    set_param(ph.Outport(idx_vg), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Vg_log');
    set_param(ph.Outport(idx_vo), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Vo_log');
    set_param(ph.Outport(idx_pg), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Pg_log');

    try
        out = sim(mdl, 'StopTime', stop_time_str, ...
                       'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
                       'ZeroCrossAlgorithm', 'Adaptive', ...
                       'IgnoredZcDiagnostic', 'none');
    catch ME
        set_param(ph.Outport(idx_vg), 'DataLogging', 'off');
        set_param(ph.Outport(idx_vo), 'DataLogging', 'off');
        set_param(ph.Outport(idx_pg), 'DataLogging', 'off');
        rethrow(ME);
    end

    set_param(ph.Outport(idx_vg), 'DataLogging', 'off');
    set_param(ph.Outport(idx_vo), 'DataLogging', 'off');
    set_param(ph.Outport(idx_pg), 'DataLogging', 'off');

    ts_vg = out.logsout.getElement('Vg_log').Values;
    ts_vo = out.logsout.getElement('Vo_log').Values;
    ts_pg = out.logsout.getElement('Pg_log').Values;

    t_vg = ts_vg.Time;  Vg = squeeze(ts_vg.Data);
    t_vo = ts_vo.Time;  Vo = squeeze(ts_vo.Data);
    t_pg = ts_pg.Time;  Pg = squeeze(ts_pg.Data);
end

function salvar_figura_hd(fig_handle, caminho)
    if exist('exportgraphics', 'file') == 2
        exportgraphics(fig_handle, caminho, 'Resolution', 300, 'BackgroundColor', 'white');
    else
        print(fig_handle, caminho, '-dpng', '-r300');
    end
end
