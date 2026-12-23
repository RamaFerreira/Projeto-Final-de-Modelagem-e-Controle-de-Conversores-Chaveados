% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : Val_01___Desacoplamento_MI_vs_ME.m
% Objetivo   : Gera 1 figura simples e limpa em 2 QUADRANTES (Parâmetros
%              Nominais STC) do controlador vencedor PI(MI) + PI(ME):
%                Esquerda -> Ação da Malha Interna (MI_PI — Corrente I_L1)
%                Direita  -> Ação da Malha Externa (ME_PI — Tensão V_PV)
%              Carrega automaticamente Vencedor_MI_PI.mat e Vencedor_ME_PI.mat!
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. CONFIGURAÇÃO — CARREGA AUTOMATICAMENTE OS VENCEDORES PI(MI) + PI(ME)
%  ========================================================================
[Kp_i, Ki_i, fz_i_Hz, K_i_dB] = carregar_vencedor_MI();
[Kp_e, Ki_e, fz_e_Hz, K_e_dB] = carregar_vencedor_ME();

% --- Parâmetros NOMINAIS STC do Conversor (Vpv = 41,7 V | 550 W) ---
L12    = 680e-6;            % Indutor L1 = L2 nominal [H]
L3     = 4.70e-3;           % Indutor L3 nominal [H]
C1     = 4.70e-6;           % Capacitor C1 nominal [F]
CPV    = 470e-6;            % Capacitor C_PV nominal [F]
r_pv   = 41.7 / 13.2;       % Resistência dinâmica nominal STC [Ohm]
D1     = 0.824825;          % Razão cíclica nominal (Vpv = 41,7 V) [-]
Vo     = 400.0;             % Barramento CC [V]
R_load = 0.10;              % Resistência de desacoplamento [Ohm]
fs     = 50e3;              % Frequência de chaveamento [Hz]

T_MI_ms   = 15;             % Janela do degrau da Malha Interna [ms]
T_ME_ms   = 100;            % Janela do degrau da Malha Externa [ms]
salvarPNG = true;           % true = salva em Figuras_Validacao/

%% ========================================================================
%  2. MODELO EM PARÂMETROS NOMINAIS (MI FECHADA E ME EM CASCATA)
%  ========================================================================
D2   = 1 - D1; f_sl = 0.5;
Vpv  = Vo * D2 / (1 + D1^2);
U    = [2.0 * Vpv / r_pv; Vo];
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

Gc_i = ss(Kp_i + Ki_i / s);
Gc_e = ss(Kp_e + Ki_e / s);

% Malha Interna (MI) isolada
L_simo = sys_conv * FT_td * Gc_i;
FTMA_i = minreal(L_simo(1, 1), 1e-6);
CL_mi  = feedback(L_simo, 1, 1, 1, -1);
MF_i   = minreal(CL_mi(1, 1), 1e-6);

% Malha Externa (ME) em cascata com a MI
G_ext  = minreal(CL_mi(2, 1), 1e-6);
FTMA_e = minreal(Gc_e * G_ext, 1e-6);
MF_e   = feedback(FTMA_e, 1, -1);

% Métricas exatas no tempo e frequência
Si = allmargin(FTMA_i);  fc_MI = max(Si.PMFrequency) / (2*pi);
Se = allmargin(FTMA_e);  fc_ME = min(Se.PMFrequency) / (2*pi);

t_mi = linspace(0, T_MI_ms*1e-3, 4000);
t_me = linspace(0, T_ME_ms*1e-3, 4000);
y_mi = step(MF_i, t_mi);
y_me = step(MF_e, t_me);

info_mi = stepinfo(y_mi, t_mi, 1.0, 'SettlingTimeThreshold', 0.02);
info_me = stepinfo(y_me, t_me, 1.0, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  VALIDAÇÃO 01 — MALHA INTERNA vs. MALHA EXTERNA (PARÂMETROS NOMINAIS)\n');
fprintf('=========================================================================\n');
fprintf('  MI_PI : fz_i = %.1f Hz | K_i = %.2f dB (Kp_i = %.6f | Ki_i = %.4f)\n', ...
        fz_i_Hz, K_i_dB, Kp_i, Ki_i);
fprintf('  ME_PI : fz_e = %.1f Hz | K_e = %.2f dB (Kp_e = %.6f | Ki_e = %.4f)\n', ...
        fz_e_Hz, K_e_dB, Kp_e, Ki_e);
fprintf('-------------------------------------------------------------------------\n');
fprintf('  Malha Interna (I_L1) : fc = %6.1f Hz | Mp = %5.2f%% | Ts(2%%) = %5.2f ms | Fase Não-Mínima (Undershoot) = %5.2f%%\n', ...
        fc_MI, info_mi.Overshoot, info_mi.SettlingTime*1e3, info_mi.Undershoot);
fprintf('  Malha Externa (V_PV) : fc = %6.1f Hz | Mp = %5.2f%% | Ts(2%%) = %5.2f ms | Fase Não-Mínima (Undershoot) = %5.2f%%\n', ...
        fc_ME, info_me.Overshoot, info_me.SettlingTime*1e3, info_me.Undershoot);
fprintf('  Desacoplamento       : fc_MI / fc_ME = %.1fx (>= 10x!)\n', fc_MI / fc_ME);
fprintf('=========================================================================\n');

%% ========================================================================
%  3. FIGURA ÚNICA: 2 QUADRANTES LADO A LADO (MI À ESQUERDA | ME À DIREITA)
%  ========================================================================
cor_azul = [0.05 0.33 0.76];
cor_verm = [0.80 0.12 0.14];

fig = figure('Name', 'Validacao 01 - Malha Interna vs Malha Externa (Nominal)', ...
             'Color', 'w', 'Position', [70 110 1240 500]);

tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% title(tl, 'Ação do Controle em Malha Dupla — Parâmetros Nominais (STC)', ...
%       'FontSize', 13.5, 'FontWeight', 'bold');
% subtitle(tl, sprintf('Desacoplamento Dinâmico: f_{c,MI} = %.0f Hz  |  f_{c,ME} = %.1f Hz  (Razão = %.0fx \\geq 10x)', ...
%          fc_MI, fc_ME, fc_MI / fc_ME), 'FontSize', 10.5, 'Color', [0.22 0.27 0.35]);

% --- Quadrante Esquerdo: Malha Interna (MI_PI — Corrente I_L1) ---
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
yline(ax1, 1.00, 'k--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax1, 1.02, 'k:',  'LineWidth', 0.8, 'HandleVisibility', 'off');
yline(ax1, 0.98, 'k:',  'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(ax1, t_mi*1e3, y_mi, 'Color', cor_azul, 'LineWidth', 2.0);
xlim(ax1, [0 T_MI_ms]); ylim(ax1, [-0.05 1.25]);
xlabel(ax1, 'Tempo (ms)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax1, 'Corrente Normalizada I_{L1} (0 \rightarrow 1)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax1, sprintf('Malha Interna — PI (I_{L1}) | T_s = %.2f ms | M_p = %.1f%%', ...
      info_mi.SettlingTime*1e3, info_mi.Overshoot), 'FontSize', 11, 'FontWeight', 'bold');
legend(ax1, sprintf('PI (MI): f_{c,MI} = %.0f Hz | e_{ss} = 0,0%%', fc_MI), ...
       'Location', 'southeast', 'FontSize', 10);
set(ax1, 'FontSize', 10);

% --- Quadrante Direito: Malha Externa (ME_PI — Tensão V_PV) ---
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
yline(ax2, 1.00, 'k--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax2, 1.02, 'k:',  'LineWidth', 0.8, 'HandleVisibility', 'off');
yline(ax2, 0.98, 'k:',  'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(ax2, t_me*1e3, y_me, 'Color', cor_verm, 'LineWidth', 2.0);
xlim(ax2, [0 T_ME_ms]); ylim(ax2, [-0.05 1.25]);
xlabel(ax2, 'Tempo (ms)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel(ax2, 'Tensão Normalizada V_{PV} (0 \rightarrow 1)', 'FontSize', 11, 'FontWeight', 'bold');
title(ax2, sprintf('Malha Externa — PI (V_{PV}) | T_s = %.1f ms | M_p = %.2f%%', ...
      info_me.SettlingTime*1e3, info_me.Overshoot), 'FontSize', 11, 'FontWeight', 'bold');
legend(ax2, sprintf('PI (ME): f_{c,ME} = %.1f Hz | e_{ss} = 0,0%%', fc_ME), ...
       'Location', 'southeast', 'FontSize', 10);
set(ax2, 'FontSize', 10);

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_Validacao');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    arq = fullfile(pasta, 'Val_01_Desacoplamento_MI_vs_ME.png');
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
