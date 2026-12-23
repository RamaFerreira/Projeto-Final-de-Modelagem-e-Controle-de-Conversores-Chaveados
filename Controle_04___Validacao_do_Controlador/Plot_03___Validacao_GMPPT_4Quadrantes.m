% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : Plot_03___Validacao_GMPPT_4Quadrantes.m
% Objetivo   : Gera as 2 figuras oficiais da Validação Chaveada em Malha
%              Dupla + GMPPT (Segmental P&J v2) no MESMO PADRÃO EXATO de
%              Plot_01 (MS) e Plot_02 (MD), usando 'out' do Workspace:
%                Fig. 1 (3 quadrantes) -> Pg, Vg e Vo
%                Fig. 2 (4 quadrantes) -> IL1, IL2, VL1 e VL2
% =========================================================================
% COMO USAR:
%   1) Rode o Simulink 'Boost_Modificado_VMC_LCD___Controlado_MD_e_GMPPT.slx'
%      (para gerar 'out' no Workspace), OU mude rodar_sim = true;
%   2) Execute este script (ele NÃO apaga 'out' do Workspace!).
% =========================================================================
close all; clc;

%% ========================================================================
%  1. CONFIGURAÇÕES — [MESMO PADRÃO DE MS E MD]
%  ========================================================================
rodar_sim  = false;   % true = roda o Simulink; false = usa 'out' já no Workspace
modelo_slx = 'Boost_Modificado_VMC_LCD___Controlado_MD_e_GMPPT';

% Parâmetros do ensaio de sombreamento parcial (PSC)
t_psc_s    = 0.25;    % Instante de entrada do sombreamento [s]
T_op_C     = 50.0;    % Temperatura de operação do módulo [°C] (Recife = 50 °C)
desc_psc   = 'G_1: 1000 \rightarrow 600 W/m^2 (1/6 sombreado)';

% Referências teóricas do módulo CS6W-550MS a 50 °C (para cálculo de eficiência)
% (Obs.: se rodar a 25 °C ou outro PSC, basta atualizar estes 2 valores)
P_teo_reg1 = 506.5;   % Potência máxima teórica em Sol Pleno (50 °C) [W]
P_teo_reg2 = 436.4;   % Potência máxima teórica sob PSC (50 °C, G1=600) [W]

Vo_nom     = 400.0;   % Barramento CC nominal [V]
I_lim_DSP  = 9.0;     % Limite de proteção de corrente por indutor (18 A / 2) [A]

salvarPNG  = true;    % true = salva as 2 figuras em 300 DPI em Figuras_Simulink/

%% ========================================================================
%  2. OBTENÇÃO E EXTRAÇÃO SEGURA DOS 7 SINAIS DO WORKSPACE
%  ========================================================================
if rodar_sim || ~exist('out', 'var')
    fprintf('Executando simulação Simulink: %s.slx ...\n', modelo_slx);
    out = sim(modelo_slx);
    fprintf('  [OK] Simulação concluída!\n');
else
    fprintf('Usando variável ''out'' já existente no Workspace.\n');
end

[t_pg,  Pg]  = extrair_sinal(out, 'Pg');
[t_vg,  Vg]  = extrair_sinal(out, 'Vg');
[t_vo,  Vo]  = extrair_sinal(out, 'Vo');
[t_il1, IL1] = extrair_sinal(out, 'IL1');
[t_il2, IL2] = extrair_sinal(out, 'IL2');
[t_vl1, VL1] = extrair_sinal(out, 'VL1');
[t_vl2, VL2] = extrair_sinal(out, 'VL2');

t_fim = t_pg(end);

%% ========================================================================
%  3. MÉTRICAS AUTOMÁTICAS DO GMPPT (REGIME 1, VALE LMPP E REGIME 2 GMPP)
%  ========================================================================
jan1_pg  = (t_pg  >= 0.18) & (t_pg  <= t_psc_s - 0.005);
jan2_pg  = (t_pg  >= t_fim - 0.10) & (t_pg <= t_fim);
jan1_vg  = (t_vg  >= 0.18) & (t_vg  <= t_psc_s - 0.005);
jan2_vg  = (t_vg  >= t_fim - 0.10) & (t_vg <= t_fim);
jan1_vo  = (t_vo  >= 0.18) & (t_vo  <= t_psc_s - 0.005);
jan2_vo  = (t_vo  >= t_fim - 0.10) & (t_vo <= t_fim);
jan1_il1 = (t_il1 >= 0.18) & (t_il1 <= t_psc_s - 0.005);
jan2_il1 = (t_il1 >= t_fim - 0.10) & (t_il1 <= t_fim);
jan1_il2 = (t_il2 >= 0.18) & (t_il2 <= t_psc_s - 0.005);
jan2_il2 = (t_il2 >= t_fim - 0.10) & (t_il2 <= t_fim);

Pg_reg1 = mean(Pg(jan1_pg));    Pg_reg2 = mean(Pg(jan2_pg));
Vg_reg1 = mean(Vg(jan1_vg));    Vg_reg2 = mean(Vg(jan2_vg));
Vo_reg1 = mean(Vo(jan1_vo));    Vo_reg2 = mean(Vo(jan2_vo));
IL1_r1  = mean(IL1(jan1_il1));  IL1_r2  = mean(IL1(jan2_il1));
IL2_r1  = mean(IL2(jan1_il2));  IL2_r2  = mean(IL2(jan2_il2));

eff_reg1 = min(100.0, Pg_reg1 / P_teo_reg1 * 100);
eff_reg2 = min(100.0, Pg_reg2 / P_teo_reg2 * 100);

% Detecção do mergulho no pico local (LMPP) logo após t_psc_s (próximos 35 ms)
idx_vale = find((t_pg >= t_psc_s + 0.003) & (t_pg <= t_psc_s + 0.035));
[Pg_vale, iv_p] = min(Pg(idx_vale));
t_vale_p = t_pg(idx_vale(iv_p));

idx_vval = find((t_vg >= t_psc_s + 0.003) & (t_vg <= t_psc_s + 0.035));
[Vg_vale, iv_v] = min(Vg(idx_vval));
t_vale_v = t_vg(idx_vval(iv_v));

% Tempo de rastreamento do GMPP após PSC (entra e permanece em >= 98% de Pg_reg2)
idx_pos  = find(t_pg >= t_psc_s);
t_pos    = t_pg(idx_pos) - t_psc_s;
pg_pos   = Pg(idx_pos);
abaixo   = find(pg_pos < 0.98 * Pg_reg2);
if isempty(abaixo)
    T_track_ms = 0.0;
elseif abaixo(end) < numel(t_pos)
    T_track_ms = t_pos(abaixo(end) + 1) * 1e3;
else
    T_track_ms = t_pos(end) * 1e3;
end

% Picos globais de corrente nos indutores L1 e L2
[IL1_max, idx_il1_max] = max(IL1); t_il1_max = t_il1(idx_il1_max);
[IL2_max, idx_il2_max] = max(IL2); t_il2_max = t_il2(idx_il2_max);

fprintf('\n=========================================================================\n');
fprintf('  VALIDAÇÃO CHAVEADA (SIMULINK) — MALHA DUPLA + GMPPT (SEGMENTAL P&J v2)\n');
fprintf('=========================================================================\n');
fprintf('  Condição Térmica         : T = %.0f °C (Datasheet STC exato no DSP)\n', T_op_C);
fprintf('  Pg Regime 1 (Sol Pleno)  : %6.2f W  (Teórico %.1f W | Eficiência = %.2f%%)\n', ...
        Pg_reg1, P_teo_reg1, eff_reg1);
fprintf('  Pg Queda p/ LMPP (PSC)   : %6.2f W  (@ Vg = %.2f V em t = %.3f s)\n', ...
        Pg_vale, Vg_vale, t_vale_p);
fprintf('  Pg Regime 2 (GMPP Pós)   : %6.2f W  (Teórico %.1f W | Eficiência = %.2f%%)\n', ...
        Pg_reg2, P_teo_reg2, eff_reg2);
fprintf('  Ganho sobre o LMPP       : +%5.2f W recuperados pelo Segmental P&J!\n', ...
        Pg_reg2 - Pg_vale);
fprintf('  Tempo Rastreamento GMPP  : %6.1f ms (critério >= 98%% do GMPP)\n', T_track_ms);
fprintf('  Vg (Reg1 -> Vale -> Reg2): %.2f V -> %.2f V -> %.2f V\n', Vg_reg1, Vg_vale, Vg_reg2);
fprintf('  Vo Médio (Reg1 / Reg2)   : %.2f V / %.2f V  (desvio = %.3f%%)\n', ...
        Vo_reg1, Vo_reg2, abs(Vo_reg2 - Vo_nom)/Vo_nom*100);
fprintf('  IL1 (Máx | Reg1 | Reg2)  : %.2f A (@ %.1f ms) | %.2f A -> %.2f A\n', ...
        IL1_max, t_il1_max*1e3, IL1_r1, IL1_r2);
fprintf('  IL2 (Máx | Reg1 | Reg2)  : %.2f A (@ %.1f ms) | %.2f A -> %.2f A\n', ...
        IL2_max, t_il2_max*1e3, IL2_r1, IL2_r2);
fprintf('=========================================================================\n');

pasta = fullfile(pwd, 'Figuras_Simulink');
if salvarPNG && ~exist(pasta, 'dir'), mkdir(pasta); end

% Paleta padronizada (idêntica a Plot_01 e Plot_02)
cor_azul     = [0.05 0.33 0.76];
cor_verde    = [0.06 0.56 0.28];
cor_vermelho = [0.80 0.12 0.14];
cor_laranja  = [0.86 0.42 0.04];
cor_petroleo = [0.04 0.50 0.56];
cor_cinza    = [0.45 0.45 0.45];

%% ========================================================================
%  4. FIGURA 1 DE 2: 3 QUADRANTES — POTÊNCIA (Pg), TENSÃO FV (Vg) E SAÍDA (Vo)
%  ========================================================================
fig1 = figure('Name', 'Malha Dupla + GMPPT - Pg, Vg e Vo', ...
              'Color', 'w', 'Position', [60 40 1160 760]);

tl1 = tiledlayout(fig1, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- Quadrante 1: Potência Extraída do Módulo FV (Pg) ---
ax1 = nexttile(tl1, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
plot(ax1, t_pg, Pg, 'Color', cor_verde, 'LineWidth', 1.6);
yline(ax1, P_teo_reg1, '--', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0);
yline(ax1, P_teo_reg2, ':',  'Color', cor_azul, 'LineWidth', 1.2);
xline(ax1, t_psc_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(ax1, t_vale_p, Pg_vale, 'ro', 'MarkerSize', 6, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
text(ax1, t_vale_p + 0.012, max(80, Pg_vale - 65), ...
     sprintf('Queda LMPP: %.0f W', Pg_vale), ...
     'Color', cor_vermelho, 'FontWeight', 'bold', 'FontSize', 9.2);
text(ax1, t_psc_s + 0.060, Pg_reg2 + 38, ...
     sprintf('GMPP: %.1f W (\\eta = %.1f%% | T_{track} = %.0f ms)', Pg_reg2, eff_reg2, T_track_ms), ...
     'Color', cor_verde, 'FontWeight', 'bold', 'FontSize', 9.5);
xlim(ax1, [0 t_fim]);
ylim(ax1, [0, max(580, P_teo_reg1 + 75)]);
ylabel(ax1, 'Potência P_g (W)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax1, sprintf('Potência Extraída do Módulo FV — P_g (T = %.0f °C | %s)', T_op_C, desc_psc), ...
      'FontSize', 11, 'FontWeight', 'bold');
legend(ax1, 'P_g Medida (MD + Segmental P&J)', ...
       sprintf('P_{mpp} Teórico Sol (%.1f W)', P_teo_reg1), ...
       sprintf('GMPP Teórico PSC (%.1f W)', P_teo_reg2), ...
       'Location', 'southeast', 'FontSize', 8.8);
set(ax1, 'FontSize', 10);

% --- Quadrante 2: Tensão de Entrada do Módulo FV (Vg) ---
ax2 = nexttile(tl1, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
plot(ax2, t_vg, Vg, 'Color', cor_azul, 'LineWidth', 1.6);
xline(ax2, t_psc_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(ax2, t_vale_v, Vg_vale, 'ro', 'MarkerSize', 6, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
text(ax2, t_vale_v + 0.014, Vg_vale - 0.5, ...
     sprintf('Bypass (Seg. 2): %.1f V', Vg_vale), ...
     'Color', cor_vermelho, 'FontWeight', 'bold', 'FontSize', 9.2);
xlim(ax2, [0 t_fim]);
ylim(ax2, [22, max(50, max(Vg) + 3)]);
ylabel(ax2, 'Tensão V_g (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax2, sprintf('Tensão de Entrada do Módulo FV — V_g (%.1f V \\rightarrow %.1f V \\rightarrow %.1f V)', ...
      Vg_reg1, Vg_vale, Vg_reg2), 'FontSize', 11, 'FontWeight', 'bold');
legend(ax2, 'V_g Rastreada (MD + Segmental P&J)', 'Location', 'southeast', 'FontSize', 9.2);
set(ax2, 'FontSize', 10);

% --- Quadrante 3: Tensão no Barramento CC de Saída (Vo) ---
ax3 = nexttile(tl1, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
plot(ax3, t_vo, Vo, 'Color', cor_vermelho, 'LineWidth', 1.1);
yline(ax3, Vo_nom, 'k--', 'LineWidth', 1.2);
xline(ax3, t_psc_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax3, [0 t_fim]);
ylim(ax3, [min(399.95, min(Vo) - 0.02), max(400.18, max(Vo) + 0.02)]);
xlabel(ax3, 'Tempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax3, 'Tensão V_o (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax3, sprintf('Tensão no Barramento CC de Saída — V_o (Média = %.2f V | Desvio = %.2f%%)', ...
      Vo_reg2, abs(Vo_reg2 - Vo_nom)/Vo_nom*100), 'FontSize', 11, 'FontWeight', 'bold');
legend(ax3, 'V_o Medida (MD + GMPPT)', 'Barramento CC Nominal (400 V)', ...
       'Location', 'southeast', 'FontSize', 9.2);
set(ax3, 'FontSize', 10);

if salvarPNG
    salvar_figura_segura(fig1, fullfile(pasta, 'GMPPT_01_3Quadrantes_Pg_Vg_Vo.png'));
end

%% ========================================================================
%  5. FIGURA 2 DE 2: 4 QUADRANTES — INDUTORES L1 E L2 (IL1, IL2, VL1, VL2)
%  ========================================================================
fig2 = figure('Name', 'Malha Dupla + GMPPT - IL1, IL2, VL1 e VL2', ...
              'Color', 'w', 'Position', [100 50 1240 660]);

tl2 = tiledlayout(fig2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ylim_I = [0, max(10.2, max([IL1_max, IL2_max]) * 1.20)];
ylim_V = [-225, 115];   % Enquadramento limpo e padronizado (mesmo de MS e MD)

% --- Q1 (Superior Esquerdo): IL1 ---
ax4 = nexttile(tl2, 1); hold(ax4, 'on'); grid(ax4, 'on'); box(ax4, 'on');
plot(ax4, t_il1, IL1, 'Color', cor_azul, 'LineWidth', 1.1);
yline(ax4, I_lim_DSP, 'k--', 'LineWidth', 1.0);
xline(ax4, t_psc_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax4, [0 t_fim]); ylim(ax4, ylim_I);
ylabel(ax4, 'Corrente I_{L1} (A)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax4, sprintf('Corrente no Indutor L_1 — I_{L1} (%.2f A \\rightarrow %.2f A | Máx: %.2f A)', ...
      IL1_r1, IL1_r2, IL1_max), 'FontSize', 11, 'FontWeight', 'bold');
legend(ax4, 'I_{L1} Medida', sprintf('Limite DSP (%.0f A)', I_lim_DSP), ...
       'Location', 'northeast', 'FontSize', 8.8);
set(ax4, 'FontSize', 10);

% --- Q2 (Superior Direito): IL2 ---
ax5 = nexttile(tl2, 2); hold(ax5, 'on'); grid(ax5, 'on'); box(ax5, 'on');
plot(ax5, t_il2, IL2, 'Color', cor_laranja, 'LineWidth', 1.1);
yline(ax5, I_lim_DSP, 'k--', 'LineWidth', 1.0);
xline(ax5, t_psc_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax5, [0 t_fim]); ylim(ax5, ylim_I);
ylabel(ax5, 'Corrente I_{L2} (A)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax5, sprintf('Corrente no Indutor L_2 — I_{L2} (%.2f A \\rightarrow %.2f A | Máx: %.2f A)', ...
      IL2_r1, IL2_r2, IL2_max), 'FontSize', 11, 'FontWeight', 'bold');
legend(ax5, 'I_{L2} Medida', sprintf('Limite DSP (%.0f A)', I_lim_DSP), ...
       'Location', 'northeast', 'FontSize', 8.8);
set(ax5, 'FontSize', 10);

% --- Q3 (Inferior Esquerdo): VL1 ---
ax6 = nexttile(tl2, 3); hold(ax6, 'on'); grid(ax6, 'on'); box(ax6, 'on');
plot(ax6, t_vl1, VL1, 'Color', cor_petroleo, 'LineWidth', 0.9);
yline(ax6, 0, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(ax6, t_psc_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax6, [0 t_fim]); ylim(ax6, ylim_V);
xlabel(ax6, 'Tempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax6, 'Tensão V_{L1} (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax6, 'Tensão no Indutor L_1 — V_{L1}', 'FontSize', 11, 'FontWeight', 'bold');
set(ax6, 'FontSize', 10);

% --- Q4 (Inferior Direito): VL2 ---
ax7 = nexttile(tl2, 4); hold(ax7, 'on'); grid(ax7, 'on'); box(ax7, 'on');
plot(ax7, t_vl2, VL2, 'Color', cor_vermelho, 'LineWidth', 0.9);
yline(ax7, 0, 'k--', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(ax7, t_psc_s, ':', 'Color', cor_cinza, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax7, [0 t_fim]); ylim(ax7, ylim_V);
xlabel(ax7, 'Tempo (s)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax7, 'Tensão V_{L2} (V)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax7, 'Tensão no Indutor L_2 — V_{L2}', 'FontSize', 11, 'FontWeight', 'bold');
set(ax7, 'FontSize', 10);

if salvarPNG
    salvar_figura_segura(fig2, fullfile(pasta, 'GMPPT_02_4Quadrantes_IL1_IL2_VL1_VL2.png'));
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
