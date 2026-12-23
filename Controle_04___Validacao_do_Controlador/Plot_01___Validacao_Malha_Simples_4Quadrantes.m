% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : Plot_01___Validacao_Malha_Simples_4Quadrantes.m
% Objetivo   : Gera as 2 figuras oficiais da Validação Chaveada em Malha
%              Simples (PID + Polo: fz=450 Hz, zeta=0.05, fp=800 Hz, K=-57.62 dB)
%              a partir dos sinais do Workspace (out.Vg, out.Vo, out.IL1,
%              out.IL2, out.VL1, out.VL2):
%                Fig. 1 (2 quadrantes) -> Vg e Vo
%                Fig. 2 (4 quadrantes) -> IL1, IL2, VL1 e VL2
% =========================================================================
% COMO USAR:
%   1) Rode o Simulink 'Boost_Modificado_VMC_LCD___Controlado_MS.slx'
%      (para gerar 'out' no Workspace), OU mude rodar_sim = true;
%   2) Execute este script (ele NÃO apaga 'out' do Workspace!).
% =========================================================================
close all; clc;

%% ========================================================================
%  1. CONFIGURAÇÕES — [AJUSTE SE NECESSÁRIO]
%  ========================================================================
rodar_sim  = false;   % true = roda o Simulink; false = usa 'out' já no Workspace
modelo_slx = 'Boost_Modificado_VMC_LCD___Controlado_MS';

% Degrau de referência aplicado em V_ref (Step block no Simulink)
t_step_s   = 0.25;    % Instante do degrau [s]
Vref_ini   = 30.7;    % Valor inicial de V_ref [V]
Vref_fim   = 41.7;    % Valor final de V_ref [V]
Vo_nom     = 400.0;   % Barramento CC nominal [V]

salvarPNG  = true;    % true = salva as 2 figuras em 300 DPI em Figuras_Simulink/

%% ========================================================================
%  2. OBTENÇÃO E EXTRAÇÃO SEGURA DOS 6 SINAIS DO WORKSPACE
%  ========================================================================
if rodar_sim || ~exist('out', 'var')
    fprintf('Executando simulação Simulink: %s.slx ...\n', modelo_slx);
    out = sim(modelo_slx);
    fprintf('  [OK] Simulação concluída!\n');
else
    fprintf('Usando variável ''out'' já existente no Workspace.\n');
end

[t_vg,  Vg]  = extrair_sinal(out, 'Vg');
[t_vo,  Vo]  = extrair_sinal(out, 'Vo');
[t_il1, IL1] = extrair_sinal(out, 'IL1');
[t_il2, IL2] = extrair_sinal(out, 'IL2');
[t_vl1, VL1] = extrair_sinal(out, 'VL1');
[t_vl2, VL2] = extrair_sinal(out, 'VL2');

t_fim = t_vg(end);

% Curva de referência V_ref(t)
Vref_curve = Vref_ini * ones(size(t_vg));
Vref_curve(t_vg >= t_step_s) = Vref_fim;

%% ========================================================================
%  3. MÉTRICAS AUTOMÁTICAS PARA CONFERÊNCIA E SLIDES
%  ========================================================================
% Janelas de regime permanente (antes e depois do degrau)
jan1_vg  = (t_vg  >= 0.15*t_fim) & (t_vg  <= t_step_s - 0.01);
jan2_vg  = (t_vg  >= t_step_s + 0.10) & (t_vg <= t_fim);
jan1_vo  = (t_vo  >= 0.15*t_fim) & (t_vo  <= t_step_s - 0.01);
jan2_vo  = (t_vo  >= t_step_s + 0.10) & (t_vo <= t_fim);
jan1_il1 = (t_il1 >= 0.15*t_fim) & (t_il1 <= t_step_s - 0.01);
jan2_il1 = (t_il1 >= t_step_s + 0.10) & (t_il1 <= t_fim);
jan1_il2 = (t_il2 >= 0.15*t_fim) & (t_il2 <= t_step_s - 0.01);
jan2_il2 = (t_il2 >= t_step_s + 0.10) & (t_il2 <= t_fim);

Vg_reg1 = mean(Vg(jan1_vg));   Vg_reg2 = mean(Vg(jan2_vg));
Vo_reg1 = mean(Vo(jan1_vo));   Vo_reg2 = mean(Vo(jan2_vo));
IL1_r1  = mean(IL1(jan1_il1)); IL1_r2  = mean(IL1(jan2_il1));
IL2_r1  = mean(IL2(jan1_il2)); IL2_r2  = mean(IL2(jan2_il2));

[Vg_max,  idx_vg_max]  = max(Vg);   t_vg_max  = t_vg(idx_vg_max);
[IL1_max, idx_il1_max] = max(IL1);  t_il1_max = t_il1(idx_il1_max);
[IL2_max, idx_il2_max] = max(IL2);  t_il2_max = t_il2(idx_il2_max);

% Tempo de acomodação (2%) e overshoot do degrau em t = t_step_s
idx_pos = find(t_vg >= t_step_s);
t_pos   = t_vg(idx_pos) - t_step_s;
vg_pos  = Vg(idx_pos);
delta_V = Vref_fim - Vref_ini;
Mp_step = max(0, (max(vg_pos) - Vref_fim) / abs(delta_V) * 100);
fora_2  = find(abs(vg_pos - Vref_fim) > 0.02 * abs(delta_V));
if isempty(fora_2)
    Ts_step_ms = 0;
elseif fora_2(end) < numel(t_pos)
    Ts_step_ms = t_pos(fora_2(end) + 1) * 1e3;
else
    Ts_step_ms = t_pos(end) * 1e3;
end

fprintf('\n=========================================================================\n');
fprintf('  VALIDAÇÃO CHAVEADA (SIMULINK) — CONTROLE EM MALHA SIMPLES (PID + POLO)\n');
fprintf('=========================================================================\n');
fprintf('  Vg Regime 1 (ref %.1f V) : %6.2f V  (ess = %.2f%%)\n', ...
        Vref_ini, Vg_reg1, abs(Vg_reg1 - Vref_ini)/Vref_ini*100);
fprintf('  Vg Regime 2 (ref %.1f V) : %6.2f V  (ess = %.2f%%)\n', ...
        Vref_fim, Vg_reg2, abs(Vg_reg2 - Vref_fim)/Vref_fim*100);
fprintf('  Degrau em t = %.2f s     : Mp = %.2f%% | Ts(2%%) = %.2f ms\n', ...
        t_step_s, Mp_step, Ts_step_ms);
fprintf('  Vg Pico na Partida       : %6.2f V  (@ %.2f ms)\n', Vg_max, t_vg_max*1e3);
fprintf('  Vo Médio (Reg1 / Reg2)   : %.2f V / %.2f V  (desvio = %.3f%%)\n', ...
        Vo_reg1, Vo_reg2, abs(Vo_reg2 - Vo_nom)/Vo_nom*100);
fprintf('  IL1 (Pico | Reg1 | Reg2) : %5.2f A (@ %.1f ms) | %.2f A -> %.2f A\n', ...
        IL1_max, t_il1_max*1e3, IL1_r1, IL1_r2);
fprintf('  IL2 (Pico | Reg1 | Reg2) : %5.2f A (@ %.1f ms) | %.2f A -> %.2f A\n', ...
        IL2_max, t_il2_max*1e3, IL2_r1, IL2_r2);
fprintf('=========================================================================\n');

pasta = fullfile(pwd, 'Figuras_Simulink');
if salvarPNG && ~exist(pasta, 'dir'), mkdir(pasta); end

% Paleta padronizada (alto contraste para projeção em slides)
cor_azul    = [0.05 0.33 0.76];
cor_vermelho= [0.80 0.12 0.14];
cor_laranja = [0.86 0.42 0.04];
cor_petroleo= [0.04 0.50 0.56];
cor_cinza   = [0.45 0.45 0.45];

%% ========================================================================
%  4. FIGURA 1 DE 2: 2 QUADRANTES — TENSÃO DE ENTRADA (Vg) E SAÍDA (Vo)
%  ========================================================================
fig1 = figure('Name', 'Malha Simples (PID + Polo) - Vg e Vo', ...
              'Color', 'w', 'Position', [70 60 1120 620]);

tl1 = tiledlayout(fig1, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
%title(tl1, 'Validação em Circuito Chaveado — Controle em Malha Simples (PID + Polo)', ...
%      'FontSize', 13.5, 'FontWeight', 'bold');
%subtitle(tl1, sprintf('Degrau em V_{ref} (%.1f V \\rightarrow %.1f V em t = %.2f s)  |  M_p = %.2f%%  |  T_s (2%%) = %.1f ms  |  e_{ss} = 0,0%%', ...
%         Vref_ini, Vref_fim, t_step_s, Mp_step, Ts_step_ms), ...
%         'FontSize', 10.5, 'Color', [0.22 0.27 0.35]);

% --- Quadrante 1: Tensão de Entrada Vg ---
ax1 = nexttile(tl1, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
plot(ax1, t_vg, Vg, 'Color', cor_azul, 'LineWidth', 1.6);
plot(ax1, t_vg, Vref_curve, 'k--', 'LineWidth', 1.3);
xline(ax1, t_step_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax1, [0 t_fim]);
ylim(ax1, [24 max(58, Vg_max + 3)]);
ylabel(ax1, 'Tensão V_g (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax1, sprintf('Tensão de Entrada do Módulo FV — V_g (%.2f V \\rightarrow %.2f V)', Vg_reg1, Vg_reg2), ...
      'FontSize', 11, 'FontWeight', 'bold');
legend(ax1, 'V_g Medida (Simulink)', 'Referência V_{ref}', ...
       'Location', 'northeast', 'FontSize', 9.5);
set(ax1, 'FontSize', 10);

% --- Quadrante 2: Tensão de Saída Vo ---
ax2 = nexttile(tl1, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
plot(ax2, t_vo, Vo, 'Color', cor_vermelho, 'LineWidth', 1.1);
yline(ax2, Vo_nom, 'k--', 'LineWidth', 1.2);
xline(ax2, t_step_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax2, [0 t_fim]);
ylim(ax2, [min(399.96, min(Vo) - 0.02), max(400.32, max(Vo) + 0.03)]);
xlabel(ax2, 'Tempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax2, 'Tensão V_o (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax2, sprintf('Tensão no Barramento CC de Saída — V_o (Média = %.2f V | Desvio = %.2f%%)', ...
      Vo_reg2, abs(Vo_reg2 - Vo_nom)/Vo_nom*100), 'FontSize', 11, 'FontWeight', 'bold');
legend(ax2, 'V_o Medida (Simulink)', 'Barramento CC Nominal (400 V)', ...
       'Location', 'northeast', 'FontSize', 9.5);
set(ax2, 'FontSize', 10);

if salvarPNG
    salvar_figura_segura(fig1, fullfile(pasta, 'MS_01_2Quadrantes_Vg_Vo.png'));
end

%% ========================================================================
%  5. FIGURA 2 DE 2: 4 QUADRANTES — INDUTORES L1 E L2 (IL1, IL2, VL1, VL2)
%  ========================================================================
fig2 = figure('Name', 'Malha Simples (PID + Polo) - IL1, IL2, VL1 e VL2', ...
              'Color', 'w', 'Position', [100 50 1240 660]);

tl2 = tiledlayout(fig2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% title(tl2, 'Esforços nos Indutores da Célula Switched-Inductor (L_1 e L_2) — Malha Simples', ...
%       'FontSize', 13.5, 'FontWeight', 'bold');
% subtitle(tl2, sprintf('Simetria perfeita entre L_1 e L_2  |  Pico de partida sem malha interna: I_{L1,máx} = %.2f A  |  Regime: %.2f A \\rightarrow %.2f A', ...
%          IL1_max, IL1_r1, IL1_r2), 'FontSize', 10.5, 'Color', [0.22 0.27 0.35]);

% Limites Y idênticos para comparar L1 e L2 diretamente
ylim_I = [0, max([IL1_max, IL2_max]) * 1.12];
ylim_V = [min([min(VL1), min(VL2)]) - 20, max([max(VL1), max(VL2)]) + 25];

% --- Q1 (Superior Esquerdo): IL1 ---
ax3 = nexttile(tl2, 1); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
plot(ax3, t_il1, IL1, 'Color', cor_azul, 'LineWidth', 1.1);
plot(ax3, t_il1_max, IL1_max, 'ro', 'MarkerSize', 6, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
text(ax3, t_il1_max + 0.015, IL1_max, sprintf('Pico: %.2f A', IL1_max), ...
     'Color', cor_vermelho, 'FontWeight', 'bold', 'FontSize', 9.5);
xline(ax3, t_step_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax3, [0 t_fim]); ylim(ax3, ylim_I);
ylabel(ax3, 'Corrente I_{L1} (A)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax3, sprintf('Corrente no Indutor L_1 — I_{L1} (%.2f A \\rightarrow %.2f A)', IL1_r1, IL1_r2), ...
      'FontSize', 11, 'FontWeight', 'bold');
set(ax3, 'FontSize', 10);

% --- Q2 (Superior Direito): IL2 ---
ax4 = nexttile(tl2, 2); hold(ax4, 'on'); grid(ax4, 'on'); box(ax4, 'on');
plot(ax4, t_il2, IL2, 'Color', cor_laranja, 'LineWidth', 1.1);
plot(ax4, t_il2_max, IL2_max, 'ro', 'MarkerSize', 6, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
text(ax4, t_il2_max + 0.015, IL2_max, sprintf('Pico: %.2f A', IL2_max), ...
     'Color', cor_vermelho, 'FontWeight', 'bold', 'FontSize', 9.5);
xline(ax4, t_step_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax4, [0 t_fim]); ylim(ax4, ylim_I);
ylabel(ax4, 'Corrente I_{L2} (A)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax4, sprintf('Corrente no Indutor L_2 — I_{L2} (%.2f A \\rightarrow %.2f A)', IL2_r1, IL2_r2), ...
      'FontSize', 11, 'FontWeight', 'bold');
set(ax4, 'FontSize', 10);

% --- Q3 (Inferior Esquerdo): VL1 ---
ax5 = nexttile(tl2, 3); hold(ax5, 'on'); grid(ax5, 'on'); box(ax5, 'on');
plot(ax5, t_vl1, VL1, 'Color', cor_petroleo, 'LineWidth', 0.9);
yline(ax5, 0, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(ax5, t_step_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax5, [0 t_fim]); ylim(ax5, ylim_V);
xlabel(ax5, 'Tempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax5, 'Tensão V_{L1} (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax5, 'Tensão no Indutor L_1 — V_{L1}', 'FontSize', 11, 'FontWeight', 'bold');
set(ax5, 'FontSize', 10);

% --- Q4 (Inferior Direito): VL2 ---
ax6 = nexttile(tl2, 4); hold(ax6, 'on'); grid(ax6, 'on'); box(ax6, 'on');
plot(ax6, t_vl2, VL2, 'Color', cor_vermelho, 'LineWidth', 0.9);
yline(ax6, 0, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(ax6, t_step_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax6, [0 t_fim]); ylim(ax6, ylim_V);
xlabel(ax6, 'Tempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax6, 'Tensão V_{L2} (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax6, 'Tensão no Indutor L_2 — V_{L2}', 'FontSize', 11, 'FontWeight', 'bold');
set(ax6, 'FontSize', 10);

if salvarPNG
    salvar_figura_segura(fig2, fullfile(pasta, 'MS_02_4Quadrantes_IL1_IL2_VL1_VL2.png'));
    fprintf('  [OK] As 2 figuras (300 DPI) foram salvas em:\n       %s\n', pasta);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function [t, y] = extrair_sinal(out_obj, campo)
    try
        s = out_obj.get(campo);
    catch
        try
            s = out_obj.(campo);
        catch
            if evalin('base', sprintf('exist(''%s'', ''var'')', campo))
                s = evalin('base', campo);
            else
                error('Sinal ''%s'' não encontrado em out.%s nem no Workspace.', campo, campo);
            end
        end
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
        error('Formato não reconhecido para out.%s. Configure o To Workspace como Timeseries!', campo);
    end
end

function salvar_figura_segura(fig, arq)
    drawnow;
    if ~isgraphics(fig)
        warning('Figura fechada antes do salvamento: %s', arq);
        return;
    end
    try
        exportgraphics(fig, arq, 'Resolution', 300);
    catch
        print(fig, arq, '-dpng', '-r300');
    end
end
