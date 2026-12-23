% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD (Gholizadeh et al., 2025)
%              Aplicação FV — Microinversor NEP BDM-2000 + CS6W-550MS
% Objetivo   : Modelagem Analítica em Espaço de Estados Médio (SSA - 4ª Ordem)
%              para o Modelo Solar:
%                x(t) = [ iL12 ; iL3 ; vC1 ; vPV ]^T
%                u(t) = [ I_N  ; Vo  ]^T
%                y(t) = [ iL12 ; vPV ]^T
%              Extrai FT1: Gvpvd(s) = vPV/d  e  FT2: GiL12d(s) = iL12/d
% =========================================================================
clear; clc; close all;

%% 1. PARÂMETROS NOMINAIS DO CONVERSOR E DO MÓDULO FV (STC)
L1     = 680e-6;         % Indutor 1 da célula Switched-Inductor [H]
L2     = 680e-6;         % Indutor 2 da célula Switched-Inductor [H] (L12 = L1 = L2)
L12    = L1;             % Notação unificada do par simétrico L1 = L2 [H]
L3     = 4.7e-3;         % Indutor de saída [H]
C1     = 4.7e-6;         % Capacitor multiplicador VMC [F]
C2     = 10e-6;          % Capacitor de desacoplamento HF [F]
C_PV   = 470e-6;         % Capacitor de entrada do módulo FV [F]
fs_nom = 50e3;           % Frequência de chaveamento [Hz]

% Módulo FV Canadian Solar CS6W-550MS (Equivalente Norton em STC)
Vmp    = 41.7;           % Tensão de máxima potência [V]
Imp    = 13.20;          % Corrente de máxima potência [A]
r_pv   = Vmp / Imp;      % Resistência dinâmica Norton [Ohm] (~3,1591 Ohm)
I_N    = 2 * Imp;        % Fonte de corrente Norton [A] (= 26,40 A)

% Microinversor NEP BDM-2000 (Barramento CC regulado)
Vo     = 400.0;          % Tensão do barramento CC [V]
R_load = 0.10;           % Resistência série do barramento CC no Simulink [Ohm]

% Razão cíclica nominal (Ganho estático: Gb = (1 + D^2) / (1 - D))
Gb_nom = Vo / Vmp;
D1     = (-Gb_nom + sqrt(Gb_nom^2 - 4*(1 - Gb_nom))) / 2;   % ~0,824825
D2     = 1 - D1;
f_sl   = L1 / (L1 + L2);                                    % = 0,5

%% 2. MATRIZES DE ESPAÇO DE ESTADOS POR SUBINTERVALO (4ª ORDEM — MODELO FV)
%  Vetor de estados: x(t) = [ iL12 ; iL3 ; vC1 ; vPV ]^T
%  Vetor de entradas: u(t) = [ I_N  ; Vo  ]^T
%  Vetor de saídas  : y(t) = [ iL12 ; vPV ]^T
K = diag([L12, L3, C1, C_PV]);

% --- Estado 1: Ton (S, D2, D4 ON | D1, D3 OFF) ---
A1 = [  0,       0,      0,        1      ;
        0,   -R_load,    1,        1      ;
        0,      -1,      0,        0      ;
       -2,      -1,      0,    -1/r_pv   ];

B1 = [  0,   0 ;
        0,  -1 ;
        0,   0 ;
        1,   0 ];

C1_m = [ 1, 0, 0, 0 ;
         0, 0, 0, 1 ];
E1_m = zeros(2, 2);

% --- Estado 2: Toff (D1, D3 ON | S, D2, D4 OFF) ---
A2 = [  0,       0,   -f_sl,     f_sl     ;
        0,   -R_load,    0,        1      ;
        1,       0,      0,        0      ;
       -1,      -1,      0,    -1/r_pv   ];

B2 = B1;
C2_m = C1_m;
E2_m = E1_m;

%% 3. MODELO MÉDIO SSA, EQUILÍBRIO CC E FUNÇÕES DE TRANSFERÊNCIA
A_mat = D1 * A1   + D2 * A2;
B_mat = D1 * B1   + D2 * B2;
C_mat = D1 * C1_m + D2 * C2_m;
E_mat = D1 * E1_m + D2 * E2_m;

U     = [I_N ; Vo];
X_eq  = -A_mat \ (B_mat * U);

% Vetor de perturbação na razão cíclica d_hat (u_hat = 0)
T1 = (A1 - A2) * X_eq + (B1 - B2) * U;
T2 = (C1_m - C2_m) * X_eq + (E1_m - E2_m) * U;

Ad = K \ A_mat;
Bd = K \ T1;

% FT1: Gvpvd(s)  = vPV(s)  / d(s)  (Malha Externa / Interface MPPT)
% FT2: GiL12d(s) = iL12(s) / d(s)  (Malha Interna de Corrente)
Gvpvd  = minreal(tf(ss(Ad, Bd, [0, 0, 0, 1], 0)));
GiL12d = minreal(tf(ss(Ad, Bd, [1, 0, 0, 0], 0)));

%% 4. EXIBIÇÃO DOS RESULTADOS NO COMMAND WINDOW
fprintf('=========================================================================\n');
fprintf('  MODELAGEM SSA (4ª ORDEM) — BOOST MODIFICADO VMC-LCD (MODELO SOLAR)\n');
fprintf('=========================================================================\n');
fprintf('  Equilíbrio CC (D = %.6f | r_pv = %.3f Ohm | R_load = %.2f Ohm):\n', D1, r_pv, R_load);
fprintf('    I_L12 = %.4f A | I_L3 = %.4f A | V_C1 = %.2f V | V_PV = %.2f V\n', ...
        X_eq(1), X_eq(2), X_eq(3), X_eq(4));
fprintf('-------------------------------------------------------------------------\n');
fprintf('  FT1: Gvpvd(s) = v_PV(s) / d(s)  [Ganho CC = %.2f V]\n', dcgain(Gvpvd));
display(zpk(Gvpvd));
fprintf('-------------------------------------------------------------------------\n');
fprintf('  FT2: GiL12d(s) = i_L12(s) / d(s)  [Ganho CC = %.2f A]\n', dcgain(GiL12d));
display(zpk(GiL12d));
fprintf('=========================================================================\n');
