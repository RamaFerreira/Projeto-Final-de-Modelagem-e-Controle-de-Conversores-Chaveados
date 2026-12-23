% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : Val_02___Degrau_Unitario_Nominal_vs_Pior.m
% Objetivo   : Gera 1 figura simples e limpa do Degrau Unitário (0 -> 1) do
%              controlador definitivo em Malha Dupla PI(MI) + PI(ME) com
%              GANHOS FIXOS comparando no MESMO gráfico:
%                (1) Caso Nominal (STC: D = 0,825)
%                (2) Pior Caso CCM MI  (D = 0,779)
%                (3) Pior Caso CCM ME  (D = 0,900)
%              Carrega automaticamente Vencedor_MI_PI.mat e Vencedor_ME_PI.mat!
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. CONFIGURAÇÃO — CARREGA AUTOMATICAMENTE OS VENCEDORES PI(MI) + PI(ME)
%  ========================================================================
[Kp_i, Ki_i, fz_i_Hz, K_i_dB] = carregar_vencedor_MI();
[Kp_e, Ki_e, fz_e_Hz, K_e_dB] = carregar_vencedor_ME();

Vo        = 400.0;      % Barramento CC [V]
R_load    = 0.10;       % Resistência de desacoplamento [Ohm]
fs        = 50e3;       % Frequência de chaveamento [Hz]
T_sim_ms  = 100;        % Horizonte do degrau [ms]
salvarPNG = true;       % true = salva em Figuras_Validacao/

%% ========================================================================
%  2. MALHAS FECHADAS (NOMINAL STC vs. PIOR CASO MI vs. PIOR CASO ME)
%  ========================================================================
MF_nom = monta_mf_solar(680e-6, 4.70e-3, 4.70e-6, 470e-6, 41.7/13.2, 0.824825, Vo, R_load, fs, Kp_i, Ki_i, Kp_e, Ki_e);
MF_pmi = monta_mf_solar(748e-6, 5.17e-3, 4.23e-6, 517e-6, 6.320,     0.7790,   Vo, R_load, fs, Kp_i, Ki_i, Kp_e, Ki_e);
MF_pme = monta_mf_solar(612e-6, 4.23e-3, 4.23e-6, 517e-6, 6.320,     0.9000,   Vo, R_load, fs, Kp_i, Ki_i, Kp_e, Ki_e);

t    = linspace(0, T_sim_ms*1e-3, 10000);
t_ms = t * 1e3;

v_nom = step(MF_nom, t);
v_pmi = step(MF_pmi, t);
v_pme = step(MF_pme, t);

info_nom = stepinfo(v_nom, t, 1.0, 'SettlingTimeThreshold', 0.02);
info_pmi = stepinfo(v_pmi, t, 1.0, 'SettlingTimeThreshold', 0.02);
info_pme = stepinfo(v_pme, t, 1.0, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  VALIDAÇÃO 02 — DEGRAU UNITÁRIO: PI(MI) + PI(ME) (NOMINAL vs. PIORES)\n');
fprintf('=========================================================================\n');
fprintf('  MI_PI : fz_i = %.1f Hz | K_i = %.2f dB (Kp_i = %.6f | Ki_i = %.4f)\n', ...
        fz_i_Hz, K_i_dB, Kp_i, Ki_i);
fprintf('  ME_PI : fz_e = %.1f Hz | K_e = %.2f dB (Kp_e = %.6f | Ki_e = %.4f)\n', ...
        fz_e_Hz, K_e_dB, Kp_e, Ki_e);
fprintf('-------------------------------------------------------------------------\n');
fprintf('  Caso Nominal STC : ess = %.1f%% | Mp = %.2f%% | Ts(2%%) = %.1f ms | Fase Não-Mínima (Undershoot) = %.2f%%\n', ...
        abs(1-dcgain(MF_nom))*100, info_nom.Overshoot, info_nom.SettlingTime*1e3, info_nom.Undershoot);
fprintf('  Pior Caso CCM MI : ess = %.1f%% | Mp = %.2f%% | Ts(2%%) = %.1f ms | Fase Não-Mínima (Undershoot) = %.2f%%\n', ...
        abs(1-dcgain(MF_pmi))*100, info_pmi.Overshoot, info_pmi.SettlingTime*1e3, info_pmi.Undershoot);
fprintf('  Pior Caso CCM ME : ess = %.1f%% | Mp = %.2f%% | Ts(2%%) = %.1f ms | Fase Não-Mínima (Undershoot) = %.2f%%\n', ...
        abs(1-dcgain(MF_pme))*100, info_pme.Overshoot, info_pme.SettlingTime*1e3, info_pme.Undershoot);
fprintf('=========================================================================\n');

%% ========================================================================
%  3. FIGURA ÚNICA: NOMINAL vs. PIORES CASOS NO MESMO GRÁFICO
%  ========================================================================
fig = figure('Name', 'Validacao 02 - Degrau Unitario PI(MI)+PI(ME) (Nominal vs Piores Casos)', ...
             'Color', 'w', 'Position', [120 100 960 560]);
hold on; grid on; box on;

yline(1.00, 'k--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(1.02, 'k:',  'LineWidth', 0.8, 'HandleVisibility', 'off');
yline(0.98, 'k:',  'LineWidth', 0.8, 'HandleVisibility', 'off');

plot(t_ms, v_nom, 'Color', [0.05 0.33 0.76], 'LineWidth', 2.2);
plot(t_ms, v_pmi, 'Color', [0.05 0.56 0.35], 'LineStyle', '--', 'LineWidth', 2.0);
plot(t_ms, v_pme, 'Color', [0.80 0.12 0.14], 'LineWidth', 2.1);

xlim([0 T_sim_ms]);
ylim([-0.05 1.12]);
xlabel('Tempo (ms)', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Tensão FV Normalizada V_{PV} (0 \rightarrow 1)', 'FontSize', 12, 'FontWeight', 'bold');
title('Resposta ao Degrau Unitário — Malha Dupla PI(MI) + PI(ME) (Ganhos Fixos)', ...
      'FontSize', 12.5, 'FontWeight', 'bold');
legend(sprintf('Caso Nominal STC (M_p = %.2f%% | T_s = %.1f ms)', info_nom.Overshoot, info_nom.SettlingTime*1e3), ...
       sprintf('Pior Caso CCM MI (M_p = %.2f%% | T_s = %.1f ms)', info_pmi.Overshoot, info_pmi.SettlingTime*1e3), ...
       sprintf('Pior Caso CCM ME (M_p = %.2f%% | T_s = %.1f ms)', info_pme.Overshoot, info_pme.SettlingTime*1e3), ...
       'Location', 'southeast', 'FontSize', 10.5);
set(gca, 'FontSize', 11);

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_Validacao');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    arq = fullfile(pasta, 'Val_02_Degrau_Unitario_Nominal_vs_Pior.png');
    salvar_figura_segura(fig, arq);
    fprintf('  [OK] Figura salva em: %s\n', arq);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function [Kp_i, Ki_i, fz_i, K_dB_i] = carregar_vencedor_MI()
    arq = fullfile(fileparts(mfilename('fullpath')), '..', ...
                   'Controle_01___Malha_Interta', 'Controlador_03___Tipo_PI', 'Vencedor_MI_PI.mat');
    if exist(arq, 'file')
        D = load(arq);
        Kp_i = D.Kp_i; Ki_i = D.Ki_i; fz_i = D.fz_i; K_dB_i = D.K_dB_i;
    else
        Kp_i = 0.060256; Ki_i = 39.3426; fz_i = 103.9; K_dB_i = -24.40;
    end
end

function [Kp_e, Ki_e, fz_e, K_dB_e] = carregar_vencedor_ME()
    arq = fullfile(fileparts(mfilename('fullpath')), '..', ...
                   'Controle_02___Malha_Externa', 'Controlador_03___Tipo_PI', 'Vencedor_ME_PI.mat');
    if exist(arq, 'file')
        D = load(arq);
        Kp_e = D.Kp_e; Ki_e = D.Ki_e; fz_e = D.fz_e; K_dB_e = D.K_dB_e;
    else
        Kp_e = 0.012023; Ki_e = 9.3467; fz_e = 123.7; K_dB_e = -38.40;
    end
end

function MF = monta_mf_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, fs, Kp_i, Ki_i, Kp_e, Ki_e)
    D2 = 1 - D1; f_sl = 0.5;
    Vpv = Vo * D2 / (1 + D1^2); U = [2.0 * Vpv / r_pv; Vo];
    Kmat = diag([L12, L3, C1, CPV]);
    A1 = [0, 0, 0, 1; 0, -R_load, 1, 1; 0, -1, 0, 0; -2, -1, 0, -1/r_pv];
    B1 = [0, 0; 0, -1; 0, 0; 1, 0];
    A2 = [0, 0, -f_sl, f_sl; 0, -R_load, 0, 1; 1, 0, 0, 0; -1, -1, 0, -1/r_pv];
    Am = D1*A1 + D2*A2; Bm = D1*B1 + D2*B1;
    X  = -Am \ (Bm * U);
    An = Kmat \ Am; Bd = Kmat \ ((A1 - A2)*X);

    sys_conv = ss(An, Bd, [1, 0, 0, 0; 0, 0, 0, -1], [0; 0]);
    Ts = 1 / fs; td = 3 * Ts / 2;
    [nump, denp] = pade(td, 1);
    FT_td = ss(tf(nump, denp));
    s     = tf('s');

    Gci = ss(Kp_i + Ki_i / s);
    Gce = ss(Kp_e + Ki_e / s);

    CL_mi = feedback(sys_conv * FT_td * Gci, 1, 1, 1, -1);
    G_ext = minreal(CL_mi(2, 1), 1e-6);
    MF    = feedback(Gce * G_ext, 1, -1);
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
