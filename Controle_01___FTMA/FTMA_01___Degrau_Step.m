% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : FTMA_01___Degrau_Step.m
% Objetivo   : Resposta ao DEGRAU UNITÁRIO em Malha Aberta (FTMA), comparando
%              Caso Nominal vs. Pior Caso CCM para Gvpvd(s) e GiL12d(s).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE PREENCHIMENTO — [PREENCHER AQUI]
%  ========================================================================
T_vpv_ms  = 45;         % Janela de simulação p/ Gvpvd(s)  [ms] (acomoda em ~26 ms)
T_iL_ms   = 350;        % Janela de simulação p/ GiL12d(s) [ms] (acomoda em ~301 ms)
salvarPNG = true;       % true = salva figura em Controle_01___FTMA/Figuras_FTMA/

%% ========================================================================
%  2. CARREGAMENTO DAS PLANTAS (NOMINAL vs. PIOR CASO CCM DE CADA MALHA)
%  ========================================================================
C = FTMA_00___Planta_SSA('cenarios');

t_vpv    = linspace(0, T_vpv_ms*1e-3, 12000);
t_vpv_ms = t_vpv * 1e3;

t_iL     = linspace(0, T_iL_ms*1e-3,  20000);
t_iL_ms  = t_iL * 1e3;

% Resposta física ao DEGRAU UNITÁRIO em d(t) (Malha Aberta):
%   Gvpvd(s)  tem ganho CC negativo (aumentar d descarrega C_PV -> v_PV cai!)
%   GiL12d(s) tem ganho CC positivo (aumentar d eleva corrente i_L12!)
y_vpv_nom  = step(C.Nom.ss_Gvpvd,         t_vpv);
y_vpv_pior = step(C.Pior_Gvpvd.ss_Gvpvd,  t_vpv);

y_iL_nom   = step(C.Nom.ss_GiL12d,        t_iL);
y_iL_pior  = step(C.Pior_GiL12d.ss_GiL12d, t_iL);

%% ========================================================================
%  3. RESUMO DAS MÉTRICAS NO COMMAND WINDOW (stepinfo)
%  ========================================================================
% Usa ss_Gvpvd_ctrl (= -Gvpvd) no stepinfo apenas para obter Mp% positivo limpo
info_vpv_nom  = stepinfo(C.Nom.ss_Gvpvd_ctrl,        'SettlingTimeThreshold', 0.02);
info_vpv_pior = stepinfo(C.Pior_Gvpvd.ss_Gvpvd_ctrl, 'SettlingTimeThreshold', 0.02);
info_iL_nom   = stepinfo(C.Nom.ss_GiL12d,            'SettlingTimeThreshold', 0.02);
info_iL_pior  = stepinfo(C.Pior_GiL12d.ss_GiL12d,    'SettlingTimeThreshold', 0.02);

fprintf('===========================================================================================\n');
fprintf('  FTMA 01 — RESPOSTA AO DEGRAU UNITÁRIO (MODELO SOLAR: NOMINAL vs. PIOR CASO CCM)\n');
fprintf('===========================================================================================\n');
fprintf('  %-44s | %10s | %9s | %8s | %10s\n', ...
        'FT / Cenário', 'Valor Final', 'Ts (2%)', 'Mp (%)', 'Undershoot');
fprintf('-------------------------------------------------------------------------------------------\n');
fprintf('  [Gvpvd ] %-35s | %8.2f V | %6.1f ms | %6.1f %% | %8.2f %%\n', ...
        'Nominal (D=0,825 | r_pv=3,16 Ohm)', ...
        C.Nom.Kdc_Gvpvd,        info_vpv_nom.SettlingTime*1e3,  info_vpv_nom.Overshoot,  info_vpv_nom.Undershoot);
fprintf('  [Gvpvd ] %-35s | %8.2f V | %6.1f ms | %6.1f %% | %8.2f %%\n', ...
        'Pior CCM (D=0,900 | r_pv=6,32 | RHPZ)', ...
        C.Pior_Gvpvd.Kdc_Gvpvd, info_vpv_pior.SettlingTime*1e3, info_vpv_pior.Overshoot, info_vpv_pior.Undershoot);
fprintf('-------------------------------------------------------------------------------------------\n');
fprintf('  [GiL12d] %-35s | %8.2f A | %6.1f ms | %6.1f %% | %8.2f %%\n', ...
        'Nominal (D=0,825 | r_pv=3,16 Ohm)', ...
        C.Nom.Kdc_GiL12d,        info_iL_nom.SettlingTime*1e3,  info_iL_nom.Overshoot,  info_iL_nom.Undershoot);
fprintf('  [GiL12d] %-35s | %8.2f A | %6.1f ms | %6.1f %% | %8.2f %%\n', ...
        'Pior CCM (D=0,779 | r_pv=6,32 Ohm)', ...
        C.Pior_GiL12d.Kdc_GiL12d, info_iL_pior.SettlingTime*1e3, info_iL_pior.Overshoot, info_iL_pior.Undershoot);
fprintf('===========================================================================================\n');

%% ========================================================================
%  4. PLOTAGEM LIMPA (DEGRAU UNITÁRIO: NOMINAL vs. PIOR CASO CCM)
%  ========================================================================
fig = figure('Name', 'FTMA 01 - Degrau Unitario (Gvpvd e GiL12d)', ...
             'Color', 'w', 'Position', [70 100 1320 510]);

% --- Esquerda: Gvpvd(s) ---
subplot(1, 2, 1); hold on; grid on; box on;
plot(t_vpv_ms, y_vpv_nom,  'k-', 'LineWidth', 1.9);
plot(t_vpv_ms, y_vpv_pior, 'r-', 'LineWidth', 1.6);
yline(0, ':k', 'LineWidth', 0.8, 'HandleVisibility', 'off');
title('G_{v_{PV}d}(s) — Resposta ao Degrau Unitário (FTMA)', 'FontSize', 11.5, 'FontWeight', 'bold');
xlabel('Tempo (ms)', 'FontSize', 10.5);
ylabel('\Delta v_{PV} (V)', 'FontSize', 10.5);
legend('Caso Nominal (D = 0,825 | r_{pv} = 3,16 \Omega)', ...
       'Pior Caso CCM (D = 0,900 | r_{pv} = 6,32 \Omega | RHPZ)', ...
       'Location', 'southeast', 'FontSize', 9.0);
xlim([0 T_vpv_ms]);

% --- Direita: GiL12d(s) ---
subplot(1, 2, 2); hold on; grid on; box on;
plot(t_iL_ms, y_iL_nom,  'k-', 'LineWidth', 1.9);
plot(t_iL_ms, y_iL_pior, 'r-', 'LineWidth', 1.5);
yline(0, ':k', 'LineWidth', 0.8, 'HandleVisibility', 'off');
title('G_{i_{L12}d}(s) — Resposta ao Degrau Unitário (FTMA)', 'FontSize', 11.5, 'FontWeight', 'bold');
xlabel('Tempo (ms)', 'FontSize', 10.5);
ylabel('\Delta i_{L12} (A)', 'FontSize', 10.5);
legend('Caso Nominal (D = 0,825 | r_{pv} = 3,16 \Omega)', ...
       'Pior Caso CCM (D = 0,779 | r_{pv} = 6,32 \Omega)', ...
       'Location', 'northeast', 'FontSize', 9.0);
xlim([0 T_iL_ms]);

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_FTMA');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    arq = fullfile(pasta, 'FTMA_01_Degrau_Unitario.png');
    exportgraphics(fig, arq, 'Resolution', 300);
    fprintf('  [OK] Figura salva em: %s\n', arq);
end
