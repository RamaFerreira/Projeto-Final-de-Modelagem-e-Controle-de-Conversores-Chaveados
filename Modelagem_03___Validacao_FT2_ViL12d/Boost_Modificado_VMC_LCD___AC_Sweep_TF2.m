% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD (Gholizadeh et al., 2025)
%              Aplicação FV — Microinversor NEP BDM-2000 + CS6W-550MS
% Etapa 06.2 : Validação da FT2: GiL12d(s) = i_L12(s) / d(s)
%              AC Sweep (Circuito Chaveado Simulink) vs. Modelo SSA (4ª Ordem)
% Modelo MDL : Boost_Modificado_VMC_LCD___Modelagem_FT2.mdl
% =========================================================================
clear; clc; close all; warning off;

%% ========================================================================
%  1. PARÂMETROS FÍSICOS E PONTO DE OPERAÇÃO NOMINAL (MODELO SOLAR STC)
%  ========================================================================
L1     = 680e-6;        % Indutor 1 da célula Switched-Inductor [H]
L2     = 680e-6;        % Indutor 2 da célula Switched-Inductor [H] (L12 = L1 = L2)
L12    = L1;            % Notação unificada L12 [H]
L3     = 4.7e-3;        % Indutor de saída [H]
C1     = 4.7e-6;        % Capacitor multiplicador VMC [F]
C2     = 10e-6;         % Capacitor de filtro HF na saída [F]
C_PV   = 470e-6;        % Capacitor de desacoplamento do módulo FV [F]
fs_nom = 50e3;          % Frequência de chaveamento nominal [Hz]

% Módulo FV (Canadian Solar HiKu6 CS6W-550MS — Equivalente Norton STC)
Vmp    = 41.7;          % Tensão nominal no MPP [V]
Imp    = 13.20;         % Corrente nominal no MPP [A]
r_pv   = Vmp / Imp;     % Resistência dinâmica no MPP (= 3,1591 Ohm)
I_N    = 2 * Imp;       % Corrente Norton (= 26,40 A)

% Microinversor NEP BDM-2000 (Barramento CC regulado)
Vo     = 400.0;         % Tensão fixa do barramento CC [V]
R_load = 0.10;          % Resistência série do barramento no Simulink [Ohm]

% Razão cíclica nominal D1 (para Vmp = 41,7 V -> Vo = 400 V)
Gb_nom = Vo / Vmp;
D1     = (-Gb_nom + sqrt(Gb_nom^2 - 4*(1 - Gb_nom))) / 2;   % ~0.824825
D2     = 1 - D1;
f_sl   = L1 / (L1 + L2);                                    % = 0.5

% Nome exato do modelo Simulink nesta pasta
modelo_simulink = 'Boost_Modificado_VMC_LCD___Modelagem_FT2';

% Pasta para salvar figuras em 300 DPI
pasta_fig = fullfile(fileparts(mfilename('fullpath')), 'Figuras_FT2_iL12d');
if ~exist(pasta_fig, 'dir'), mkdir(pasta_fig); end

%% ========================================================================
%  2. MATRIZES SSA DE 4ª ORDEM — MODELO SOLAR
%     x(t) = [ iL12 ; iL3 ; vC1 ; vPV ]^T  |  u(t) = [ I_N ; Vo ]^T
%  ========================================================================
K = diag([L12, L3, C1, C_PV]);

% Estado 1: Ton (S, D2, D4 ON)
A1 = [  0,       0,      0,        1      ;
        0,   -R_load,    1,        1      ;
        0,      -1,      0,        0      ;
       -2,      -1,      0,    -1/r_pv   ];

B1 = [  0,   0 ;
        0,  -1 ;
        0,   0 ;
        1,   0 ];

% Estado 2: Toff (D1, D3 ON)
A2 = [  0,       0,   -f_sl,     f_sl     ;
        0,   -R_load,    0,        1      ;
        1,       0,      0,        0      ;
       -1,      -1,      0,    -1/r_pv   ];

B2 = B1;

% Saída da FT2: i_L12 (1º estado)
Cs1 = [1, 0, 0, 0];  E1 = [0, 0];
Cs2 = [1, 0, 0, 0];  E2 = [0, 0];

%% ========================================================================
%  3. MODELO MÉDIO SSA, EQUILÍBRIO CC E GiL12d(s)
%  ========================================================================
A_mat = D1 * A1  + D2 * A2;
B_mat = D1 * B1  + D2 * B2;
C_mat = D1 * Cs1 + D2 * Cs2;
E_mat = D1 * E1  + D2 * E2;

U     = [I_N ; Vo];
X_mat = -A_mat \ (B_mat * U);

% Condições iniciais de equilíbrio CC (nomes EXATOS dos blocos no .mdl!)
IL1_0 = X_mat(1);   % ~6.477 A
IL2_0 = X_mat(1);   % ~6.477 A
IL3_0 = X_mat(2);   % ~1.376 A
VC1_0 = X_mat(3);   % ~434.54 V
VPV_0 = X_mat(4);   % ~41.71 V
VC2_0 = Vo;         % 400.00 V

% Perturbação de controle d_hat (u_hat = 0) -> GiL12d(s) = i_L12(s) / d(s)
T1 = (A1 - A2) * X_mat + (B1 - B2) * U;
T2 = (Cs1 - Cs2) * X_mat + (E1 - E2) * U;

Ad = K \ A_mat;
Bd = K \ T1;
Cd = C_mat;
Ed = T2;

GiL12d     = minreal(tf(ss(Ad, Bd, Cd, Ed)));
GiL12d_zpk = zpk(GiL12d);

fprintf('=========================================================================\n');
fprintf('  FUNÇÃO DE TRANSFERÊNCIA SSA OBTIDA — FT2: GiL12d(s) = i_L12(s) / d(s)\n');
fprintf('=========================================================================\n');
fprintf('  Equilíbrio CC: IL12=%.3f A | IL3=%.3f A | VC1=%.2f V | VPV=%.2f V\n', ...
        IL1_0, IL3_0, VC1_0, VPV_0);
fprintf('  Ganho CC     : %.2f A (%.2f dB | fase CC = 0 deg)\n', ...
        dcgain(GiL12d), 20*log10(abs(dcgain(GiL12d))));
display(GiL12d_zpk);

%% ========================================================================
%  4. CONFIGURAÇÃO DA VARREDURA DE FREQUÊNCIA (AC SWEEP) — [AJUSTAR FAIXA]
%  ========================================================================
%  Exemplos prontos:
%    Geral completa (10 Hz -> 10 kHz, 60 pts) : f_min = 10;  f_max = 10e3; N_pts = 60;
%    Zoom 1º pico   (150 -> 600 Hz,  40 pts)  : f_min = 150; f_max = 600;  N_pts = 40;
%    Zoom 2º pico   (700 -> 1400 Hz, 40 pts)  : f_min = 700; f_max = 1400; N_pts = 40;
f_min = 10;           % Frequência inicial [Hz]
f_max = 10e3;         % Frequência final   [Hz]
N_pts = 100;           % Pontos logarítmicos

flog = logspace(log10(f_min), log10(f_max), N_pts);
tam  = length(flog);

% Amplitude da perturbação senoidal em d_hat:
% -> 0.001 até 2.5 kHz (|i_L12_ac| ~ 0.045 A em CC e ~ 0.45 A no pico 377 Hz -> CCM 100%!)
% -> 0.010 acima de 2.5 kHz (|i_L12_ac| ~ 0.06–0.24 A -> alta SNR sem saturar)
Amp_d_baixa = 0.001;
Amp_d_alta  = 0.010;

usar_paralelo = true;

% Passos mínimos por ciclo PWM (>= 4 passos dentro do pulso estreito Toff!)
spc = max(25, ceil(4 / min(D1, D2)));

Amp_d_vec   = zeros(1, tam);
fpwm_vec    = zeros(1, tam);
T_amost_vec = zeros(1, tam);
Tpasso_vec  = zeros(1, tam);
Ttotal_vec  = zeros(1, tam);
RelTol_vec  = cell(1, tam);

for i = 1:tam
    f_i = flog(i);

    if f_i <= 2500
        Amp_d_vec(i) = Amp_d_baixa;
    else
        Amp_d_vec(i) = Amp_d_alta;
    end

    fpwm_vec(i)    = max(fs_nom, 20 * f_i);
    T_amost_vec(i) = 1 / fpwm_vec(i);
    Tpasso_vec(i)  = 1 / (spc * fpwm_vec(i));

    if (f_i >= 700) && (f_i <= 1300)
        T_ac_i = 0.35;
    else
        T_ac_i = 0.08;
    end
    Ttotal_vec(i) = max(T_ac_i, 3 / f_i);

    if f_i <= 5000
        RelTol_vec{i} = '1e-3';
    else
        RelTol_vec{i} = '1e-4';
    end
end

freq    = flog(1);
Amp_d   = Amp_d_vec(1);
fpwm    = fpwm_vec(1);
T_amost = T_amost_vec(1);
Tpasso  = Tpasso_vec(1);
Ttotal  = Ttotal_vec(1);

magnitude_sweep = zeros(1, tam);
fase_sweep_raw  = zeros(1, tam);

%% ========================================================================
%  5. EXECUÇÃO DO AC SWEEP NO SIMULINK (PARALELO OU SEQUENCIAL)
%  ========================================================================
load_system(modelo_simulink);

if strcmp(get_param(modelo_simulink, 'Dirty'), 'on')
    save_system(modelo_simulink);
    fprintf('  [INFO] Alterações pendentes em "%s" salvas automaticamente.\n', modelo_simulink);
end

set_param(modelo_simulink, 'SimulationMode', 'normal');

scopes = find_system(modelo_simulink, 'BlockType', 'Scope');
for s_idx = 1:length(scopes)
    set_param(scopes{s_idx}, 'Open', 'off');
end

tem_parallel = usar_paralelo && ...
               license('test', 'Distrib_Computing_Toolbox') && ...
               ~isempty(ver('parallel'));

executou_paralelo = false;
t_inicio_total    = tic;

if tem_parallel
    fprintf('=========================================================================\n');
    fprintf('  INICIANDO AC SWEEP PARALELO (FT2: GiL12d): %s\n', modelo_simulink);
    fprintf('  Faixa: %.1f Hz -> %.1f kHz (%d pontos)\n', flog(1), flog(end)/1e3, tam);
    fprintf('=========================================================================\n');
    try
        in(1:tam) = Simulink.SimulationInput(modelo_simulink);
        for i = 1:tam
            in(i) = in(i).setModelParameter( ...
                'SimulationMode', 'normal', ...
                'ReturnWorkspaceOutputs', 'on', ...
                'ZeroCrossAlgorithm', 'Adaptive', ...
                'IgnoredZcDiagnostic', 'none', ...
                'RelTol', RelTol_vec{i});
            in(i) = in(i).setVariable('freq',    flog(i));
            in(i) = in(i).setVariable('Amp_d',   Amp_d_vec(i));
            in(i) = in(i).setVariable('fpwm',    fpwm_vec(i));
            in(i) = in(i).setVariable('T_amost', T_amost_vec(i));
            in(i) = in(i).setVariable('Tpasso',  Tpasso_vec(i));
            in(i) = in(i).setVariable('Ttotal',  Ttotal_vec(i));
        end

        simOutAll = parsim(in, ...
            'ShowProgress', 'on', ...
            'TransferBaseWorkspaceVariables', 'on');

        for i = 1:tam
            if ~isempty(simOutAll(i).ErrorMessage)
                error('Erro no ponto %d (f=%.2f Hz): %s', i, flog(i), simOutAll(i).ErrorMessage);
            end
            mag_vec = simOutAll(i).get('mag');
            ph_vec  = simOutAll(i).get('ph');
            if isa(mag_vec, 'timeseries'), mag_vec = mag_vec.Data; end
            if isa(ph_vec,  'timeseries'), ph_vec  = ph_vec.Data;  end

            N_samples   = length(mag_vec);
            idx_ini     = max(1, N_samples - floor(N_samples / 10));
            mag_estavel = mag_vec(idx_ini:end);
            ph_estavel  = ph_vec(idx_ini:end);

            magnitude_sweep(i) = mean(mag_estavel);
            fase_sweep_raw(i)  = rad2deg(angle(mean(exp(1j * deg2rad(ph_estavel)))));

            fprintf('Ponto %3d/%3d | f = %9.2f Hz | Mag = %7.2f dB | Fase_raw = %7.2f deg\n', ...
                    i, tam, flog(i), 20*log10(magnitude_sweep(i)), fase_sweep_raw(i));
        end
        executou_paralelo = true;
    catch ME
        warning('AC_Sweep:ParallelFallback', ...
                'Modo paralelo indisponível (%s). Alternando para sequencial...', ME.message);
    end
end

if ~executou_paralelo
    fprintf('=========================================================================\n');
    fprintf('  INICIANDO AC SWEEP SEQUENCIAL (FT2: GiL12d): %s\n', modelo_simulink);
    fprintf('  Faixa: %.1f Hz -> %.1f kHz (%d pontos)\n', flog(1), flog(end)/1e3, tam);
    fprintf('=========================================================================\n');

    for i = 1:tam
        t_pt    = tic;
        freq    = flog(i);
        Amp_d   = Amp_d_vec(i);
        fpwm    = fpwm_vec(i);
        T_amost = T_amost_vec(i);
        Tpasso  = Tpasso_vec(i);
        Ttotal  = Ttotal_vec(i);

        set_param(modelo_simulink, 'RelTol', RelTol_vec{i}, ...
                  'ZeroCrossAlgorithm', 'Adaptive', 'IgnoredZcDiagnostic', 'none');
        simOut = sim(modelo_simulink);

        if exist('mag', 'var') && exist('ph', 'var')
            mag_vec = mag;  ph_vec = ph;
        else
            mag_vec = simOut.mag;  ph_vec = simOut.ph;
        end
        if isa(mag_vec, 'timeseries'), mag_vec = mag_vec.Data; end
        if isa(ph_vec,  'timeseries'), ph_vec  = ph_vec.Data;  end

        N_samples   = length(mag_vec);
        idx_ini     = max(1, N_samples - floor(N_samples / 10));
        mag_estavel = mag_vec(idx_ini:end);
        ph_estavel  = ph_vec(idx_ini:end);

        magnitude_sweep(i) = mean(mag_estavel);
        fase_sweep_raw(i)  = rad2deg(angle(mean(exp(1j * deg2rad(ph_estavel)))));

        fprintf('Ponto %3d/%3d | f = %9.2f Hz | Mag = %7.2f dB | Fase_raw = %7.2f deg | %.1f s\n', ...
                i, tam, freq, 20*log10(magnitude_sweep(i)), fase_sweep_raw(i), toc(t_pt));
    end
    set_param(modelo_simulink, 'RelTol', '1e-3');
end

fprintf('-------------------------------------------------------------------------\n');
fprintf('  AC SWEEP FT2 CONCLUÍDO EM %.1f s (%.2f min)!\n', toc(t_inicio_total), toc(t_inicio_total)/60);
fprintf('=========================================================================\n');

%% ========================================================================
%  6. RESPOSTA EM FREQUÊNCIA DO MODELO SSA E DESEMBRULHO CONTÍNUO DE FASE
%  ========================================================================
f_cont   = logspace(log10(min(flog)), log10(max(flog)), 2000);
f_anchor = logspace(-2, log10(min(flog)), 200);
f_all    = [f_anchor(1:end-1), f_cont];

[mag_all, fase_all] = bode(GiL12d, 2*pi*f_all);
mag_all  = squeeze(mag_all);
fase_all = squeeze(fase_all);

% GiL12d tem ganho CC positivo (+44,8 A) -> ancora fase CC em 0 deg!
fase_all = fase_all - round(fase_all(1) / 360) * 360;

mag_mod_c  = mag_all(length(f_anchor):end);
fase_mod_c = fase_all(length(f_anchor):end);

fase_sweep = rad2deg(unwrap(deg2rad(fase_sweep_raw)));
fase_sweep = fase_sweep - round((fase_sweep(1) - fase_mod_c(1)) / 360) * 360;

%% ========================================================================
%  7. PLOTAGEM COMPARATIVA DOS DIAGRAMAS DE BODE (AC SWEEP vs. SSA)
%  ========================================================================
fig = figure('Name', 'Validacao AC Sweep - FT2: GiL12d(s)', ...
             'Color', 'w', 'Position', [100, 70, 960, 680]);

% --- Subplot 1: Magnitude (dB) ---
subplot(2, 1, 1); hold on; grid on; box on;
semilogx(f_cont, 20*log10(mag_mod_c), '-k', 'LineWidth', 2.2, ...
         'DisplayName', 'Modelo Matemático SSA  G_{i_{L12}d}(s)');
semilogx(flog, 20*log10(magnitude_sweep), 'ro', 'MarkerSize', 5.0, ...
         'MarkerFaceColor', [0.85 0.15 0.10], 'LineWidth', 1.1, ...
         'DisplayName', 'AC Sweep — Circuito Chaveado (Simulink)');
xlim([f_min, f_max]);
ylabel('Magnitude  [dB]', 'FontSize', 11.5, 'FontWeight', 'bold');
title('Validação da FT2 — G_{i_{L12}d}(s) = i_{L12}(s) / d(s): Modelo SSA vs. AC Sweep (Simulink)', ...
      'FontSize', 12.5, 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 9.5);
set(gca, 'XScale', 'log', 'FontSize', 10.5);

% --- Subplot 2: Fase (graus) ---
subplot(2, 1, 2); hold on; grid on; box on;
semilogx(f_cont, fase_mod_c, '-k', 'LineWidth', 2.2, ...
         'DisplayName', 'Modelo Matemático SSA  G_{i_{L12}d}(s)');
semilogx(flog, fase_sweep, 'ro', 'MarkerSize', 5.0, ...
         'MarkerFaceColor', [0.85 0.15 0.10], 'LineWidth', 1.1, ...
         'DisplayName', 'AC Sweep — Circuito Chaveado (Simulink)');
xlim([f_min, f_max]);
xlabel('Frequência  [Hz]', 'FontSize', 11.5, 'FontWeight', 'bold');
ylabel('Fase  [graus]', 'FontSize', 11.5, 'FontWeight', 'bold');
legend('Location', 'southwest', 'FontSize', 9.5);
set(gca, 'XScale', 'log', 'FontSize', 10.5);

% Salva automaticamente em 300 DPI + salva .mat dos resultados
arq_png = fullfile(pasta_fig, sprintf('06_2___AC_Sweep_FT2_GiL12d_%.0fHz_a_%.0fHz.png', f_min, f_max));
if exist('exportgraphics', 'file') == 2
    exportgraphics(fig, arq_png, 'Resolution', 300, 'BackgroundColor', 'white');
else
    print(fig, arq_png, '-dpng', '-r300');
end
save(fullfile(pasta_fig, 'Dados_AC_Sweep_FT2_GiL12d.mat'), ...
     'flog', 'magnitude_sweep', 'fase_sweep', 'f_cont', 'mag_mod_c', 'fase_mod_c', 'GiL12d');
fprintf('  [OK] Figura e dados salvos em: %s\n', pasta_fig);
