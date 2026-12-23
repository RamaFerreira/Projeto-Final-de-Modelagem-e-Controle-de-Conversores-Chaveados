% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD (Gholizadeh et al., 2025)
% Etapa 04.1 : Validação do Ganho Estático do Autor via Circuito Real (Simulink)
%              Extrai Vg e Vo de "Boost_Modificado_VMC_LCD___Autor.slx" e
%              compara com a equação teórica Gb(D) = (1 + D^2) / (1 - D).
% =========================================================================
clear; clc; close all;

%% 1. PARÂMETROS E EQUAÇÃO TEÓRICA DO AUTOR
mdl = 'Boost_Modificado_VMC_LCD___Autor';
pasta_atual = fileparts(mfilename('fullpath'));
pasta_fig   = fullfile(pasta_atual, 'Figuras_Validacao_Inicial');
if ~exist(pasta_fig, 'dir'), mkdir(pasta_fig); end

% Carrega o modelo do Simulink e lê a razão cíclica D configurada no bloco 'D'
load_system(fullfile(pasta_atual, [mdl '.slx']));
D_nom    = str2double(get_param([mdl '/D'], 'PulseWidth')) / 100;
Gb_autor = (1 + D_nom^2) / (1 - D_nom);   % Equação de ganho estático do autor

%% 2. EXECUTA O CIRCUITO REAL NO SIMULINK E EXTRAI Vg(t) e Vo(t)
fprintf('Simulando circuito real do Autor (%s.slx)...\n', mdl);
% Obs.: força C1 e C2 em 0 V na partida (evita descarga de 434V/400V herdada do Solar)
%       e ativa algoritmo Adaptive de zero-crossing (evita travamento em diodos a 0 V)
[t_vg, Vg, t_vo, Vo] = simular_e_extrair_Vg_Vo(mdl, '0.20', '0.05');

%% 3. CÁLCULO DO GANHO ESTÁTICO MEDIDO NO CIRCUITO REAL (REGIME PERMANENTE)
% Degrau unitário em t = 0,05 s -> mede a média real em regime [0,12 ; 0,20] s
% (usa trapz para média temporal exata em solver de passo variável ode23tb)
idx_vg = (t_vg >= 0.12) & (t_vg <= 0.20);
idx_vo = (t_vo >= 0.12) & (t_vo <= 0.20);

Vg_ss  = trapz(t_vg(idx_vg), Vg(idx_vg)) / (t_vg(find(idx_vg, 1, 'last')) - t_vg(find(idx_vg, 1, 'first')));
Vo_ss  = trapz(t_vo(idx_vo), Vo(idx_vo)) / (t_vo(find(idx_vo, 1, 'last')) - t_vo(find(idx_vo, 1, 'first')));

Gb_real = Vo_ss / Vg_ss;
erro_pct = abs(Gb_real - Gb_autor) / Gb_autor * 100;

%% 4. RELATÓRIO NO COMMAND WINDOW
fprintf('=========================================================================\n');
fprintf('  VALIDAÇÃO DO GANHO ESTÁTICO — CIRCUITO DO AUTOR (SIMULINK REAL)\n');
fprintf('=========================================================================\n');
fprintf('  Razão Cíclica (bloco D)           : D = %.6f (%.4f%%)\n', D_nom, D_nom*100);
fprintf('  Ganho Teórico (Autor)             : Gb = (1+D^2)/(1-D) = %.4f\n', Gb_autor);
fprintf('  -----------------------------------------------------------------------\n');
fprintf('  Entrada medida em regime (Vg_ss)  : %.4f V\n', Vg_ss);
fprintf('  Saída medida em regime   (Vo_ss)  : %.4f V\n', Vo_ss);
fprintf('  Ganho Medido no Simulink (Vo/Vg)  : %.4f\n', Gb_real);
fprintf('  Erro Percentual (Real vs. Autor)  : %.3f%%\n', erro_pct);
fprintf('=========================================================================\n');

%% 5. FIGURA 1 — RESPOSTA AO DEGRAU UNITÁRIO NO CIRCUITO REAL (Vg e Vo)
fig1 = figure('Name', 'Validacao Ganho Estatico - Circuito do Autor (Simulink)', ...
              'Color', 'w', 'Position', [80, 70, 980, 620]);

% --- Subplot 1: Degrau unitário na entrada Vg ---
subplot(2, 1, 1); hold on; grid on; box on;
plot(t_vg, Vg, 'Color', [0.06 0.25 0.65], 'LineWidth', 2.0, 'DisplayName', 'Tensão de Entrada V_g(t) — Simulink');
xlim([0.035 0.20]); ylim([-0.15 1.25]);
ylabel('V_g  [V]', 'FontSize', 11.5, 'FontWeight', 'bold');
title('Degrau Unitário na Entrada — Circuito Chaveado Real (Modelo do Autor)', 'FontSize', 12.5, 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 9.5);
set(gca, 'FontSize', 10.5);

% --- Subplot 2: Tensão de saída Vo vs. Ganho teórico do autor ---
subplot(2, 1, 2); hold on; grid on; box on;
plot(t_vo, Vo, 'Color', [0.80 0.15 0.10], 'LineWidth', 1.8, 'DisplayName', 'Tensão de Saída V_o(t) — Simulink (Real)');
yline(Gb_autor, '--k', 'LineWidth', 1.8, ...
      'DisplayName', sprintf('Ganho Teórico do Autor: G_b = %.4f V', Gb_autor));

% Caixa de resumo da validação
text(0.115, 4.2, sprintf(['Validação (D = %.4f):\n' ...
                          '\\bullet Autor: G_b = %.4f\n' ...
                          '\\bullet Simulink: V_o/V_g = %.4f\n' ...
                          '\\bullet Erro = %.3f%%'], D_nom, Gb_autor, Gb_real, erro_pct), ...
     'FontSize', 10, 'BackgroundColor', [0.95 0.99 0.96], ...
     'EdgeColor', [0.05 0.48 0.28], 'LineWidth', 1.2, 'Margin', 6);

xlim([0.035 0.20]); ylim([-1 19]);
xlabel('Tempo  [s]', 'FontSize', 11.5, 'FontWeight', 'bold');
ylabel('V_o  [V]', 'FontSize', 11.5, 'FontWeight', 'bold');
title(sprintf('Resposta de Saída V_o(t): Regime Permanente = %.3f V (Teórico = %.3f V)', Vo_ss, Gb_autor), ...
      'FontSize', 12, 'FontWeight', 'bold');
legend('Location', 'northeast', 'FontSize', 9.5);
set(gca, 'FontSize', 10.5);

salvar_figura_hd(fig1, fullfile(pasta_fig, '04_1___Validacao_Ganho_Estatico_Autor_Simulink.png'));

%% 6. FIGURA 2 — CURVA DE GANHO ESTÁTICO Gb(D) COM O PONTO MEDIDO NO SIMULINK
D_vec    = linspace(0.05, 0.93, 1000);
Gb_vmc   = (1 + D_vec.^2) ./ (1 - D_vec);
Gb_boost = 1 ./ (1 - D_vec);

% Janela MPPT do microinversor NEP BDM-2000 (22 V a 55 V -> Vo = 400 V)
calc_D     = @(G) (-G + sqrt(G.^2 - 4*(1 - G))) / 2;
D_mppt_min = calc_D(400 / 55);
D_mppt_max = calc_D(400 / 22);

fig2 = figure('Name', 'Curva de Ganho Estatico Gb(D) vs Simulink', ...
              'Color', 'w', 'Position', [120, 80, 960, 540]);
hold on; grid on; box on;

patch([D_mppt_min D_mppt_max D_mppt_max D_mppt_min], [0 0 25 25], ...
      [0.86 0.92 1.00], 'EdgeColor', [0.11 0.31 0.85], 'LineStyle', '--', 'FaceAlpha', 0.45, ...
      'DisplayName', sprintf('Janela MPPT NEP BDM-2000 (22–55 V | D = %.3f–%.3f)', D_mppt_min, D_mppt_max));

plot(D_vec, Gb_vmc,   'Color', [0.06 0.16 0.45], 'LineWidth', 2.5, ...
     'DisplayName', 'Boost VMC-LCD (Autor):  G_b(D) = (1 + D^2) / (1 - D)');
plot(D_vec, Gb_boost, '--', 'Color', [0.65 0.15 0.15], 'LineWidth', 1.9, ...
     'DisplayName', 'Boost Clássico:  1 / (1 - D)');
plot(D_nom, Gb_real, 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0.05 0.60 0.30], ...
     'MarkerEdgeColor', 'k', 'LineWidth', 1.5, ...
     'DisplayName', sprintf('Medido no Simulink (D = %.4f | G_b = %.3f | Erro = %.2f%%)', D_nom, Gb_real, erro_pct));

plot([D_nom D_nom], [0 Gb_real], ':', 'Color', [0.05 0.50 0.25], 'LineWidth', 1.4, 'HandleVisibility', 'off');
plot([0 D_nom], [Gb_real Gb_real], ':', 'Color', [0.05 0.50 0.25], 'LineWidth', 1.4, 'HandleVisibility', 'off');

xlim([0.05 0.93]); ylim([0 24]);
xlabel('Razão Cíclica  D', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Ganho Estático  G_b(D) = V_o / V_g', 'FontSize', 12, 'FontWeight', 'bold');
title('Curva de Ganho Estático do Autor vs. Ponto Validado no Simulink', 'FontSize', 13, 'FontWeight', 'bold');
legend('Location', 'northwest', 'FontSize', 9.5);
set(gca, 'FontSize', 11);

salvar_figura_hd(fig2, fullfile(pasta_fig, '04_2___Curva_Ganho_Estatico_Gb_vs_Simulink.png'));
fprintf('  [OK] Figuras salvas em: %s\n', pasta_fig);

%% ========================================================================
%  FUNÇÕES AUXILIARES (EXTRAÇÃO LIMPA DIRETO DO BUS SELECTOR DO SIMULINK)
%  ========================================================================
function [t_vg, Vg, t_vo, Vo] = simular_e_extrair_Vg_Vo(mdl, stop_time_str, step_time_str)
    % Localiza automaticamente o Bus Selector, o Step e os capacitores C1 e C2
    bs_list   = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'BusSelector');
    bs        = bs_list{1};
    ph        = get_param(bs, 'PortHandles');
    nomes     = strrep(strrep(get_param(bs, 'OutputSignalNames'), '<', ''), '>', '');
    idx_vg    = find(strcmp(nomes, 'Vg'), 1);
    idx_vo    = find(strcmp(nomes, 'Vo'), 1);

    step_list = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Step');
    c1_list   = find_system(mdl, 'Name', 'C1');
    c2_list   = find_system(mdl, 'Name', 'C2');

    % Salva estados originais para restaurar depois (não altera o .slx salvo)
    t_step_orig = get_param(step_list{1}, 'Time');
    c1_x0_orig  = get_param(c1_list{1}, 'Setx0');
    c2_x0_orig  = get_param(c2_list{1}, 'Setx0');

    set_param(step_list{1}, 'Time', step_time_str);
    set_param(c1_list{1}, 'Setx0', 'off');
    set_param(c2_list{1}, 'Setx0', 'off');
    set_param(ph.Outport(idx_vg), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Vg_log');
    set_param(ph.Outport(idx_vo), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Vo_log');

    try
        out = sim(mdl, 'StopTime', stop_time_str, ...
                       'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
                       'ZeroCrossAlgorithm', 'Adaptive', ...
                       'IgnoredZcDiagnostic', 'none');
    catch ME
        set_param(step_list{1}, 'Time', t_step_orig);
        set_param(c1_list{1}, 'Setx0', c1_x0_orig);
        set_param(c2_list{1}, 'Setx0', c2_x0_orig);
        set_param(ph.Outport(idx_vg), 'DataLogging', 'off');
        set_param(ph.Outport(idx_vo), 'DataLogging', 'off');
        rethrow(ME);
    end

    % Restaura configurações originais
    set_param(step_list{1}, 'Time', t_step_orig);
    set_param(c1_list{1}, 'Setx0', c1_x0_orig);
    set_param(c2_list{1}, 'Setx0', c2_x0_orig);
    set_param(ph.Outport(idx_vg), 'DataLogging', 'off');
    set_param(ph.Outport(idx_vo), 'DataLogging', 'off');

    ts_vg = out.logsout.getElement('Vg_log').Values;
    ts_vo = out.logsout.getElement('Vo_log').Values;

    t_vg = ts_vg.Time;  Vg = squeeze(ts_vg.Data);
    t_vo = ts_vo.Time;  Vo = squeeze(ts_vo.Data);
end

function salvar_figura_hd(fig_handle, caminho)
    if exist('exportgraphics', 'file') == 2
        exportgraphics(fig_handle, caminho, 'Resolution', 300, 'BackgroundColor', 'white');
    else
        print(fig_handle, caminho, '-dpng', '-r300');
    end
end
