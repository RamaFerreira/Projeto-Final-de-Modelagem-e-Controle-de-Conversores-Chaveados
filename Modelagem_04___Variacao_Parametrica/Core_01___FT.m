function [TF, P, Z, Kdc, sys] = Core_01___FT(L1, L3, C1, C2, R, Vg, D1, FT)
% =========================================================================
% CORE_01___FT - Modelo SSA (4ª Ordem) do Conversor Boost Modificado VMC-LCD
%                (Gholizadeh et al., IEEE Access, 2025 - Fig. 8b)
% =========================================================================
% Entradas:
%   L1   : Indutância da célula Switched-Inductor [H] (assume L2 = L1)
%   L3   : Indutância do filtro de saída [H]
%   C1   : Capacitância de transferência [F]
%   C2   : Capacitância do filtro de saída [F]
%   R    : Resistência equivalente de carga [Ohm]
%   Vg   : Tensão de entrada [V]
%   D1   : Razão cíclica (Duty Cycle) nominal/atual (0 < D1 < 1)
%   FT   : String da Função de Transferência desejada:
%          'Gvd'   -> Vo(s) / d(s)   (Controle de tensão - FASE NÃO-MÍNIMA)
%          'Gvvg'  -> Vo(s) / vg(s)  (Rejeição de entrada - Notch em jw)
%          'GiL1d' -> iL1(s) / d(s)  (Malha interna de corrente - FASE MÍNIMA)
%          'GiL3d' -> iL3(s) / d(s)  (Corrente de saída / d)
%
% Saídas:
%   TF   : Objeto Transfer Function (tf) simplificado (calculado só se pedido)
%   P    : Vetor coluna com os 4 polos exatos via autovalores eig(An) [rad/s]
%   Z    : Vetor coluna com os zeros exatos de transmissão via tzero [rad/s]
%   Kdc  : Ganho CC estático (-C * An^-1 * B)
%   sys  : Objeto de espaço de estados (ss)
% =========================================================================

    D2   = 1 - D1;
    L2   = L1;                 % Simetria obrigatória da célula SL (L1 = L2)
    f_sl = L1 / (L1 + L2);     % = 0.5

    % Matriz de elementos armazenadores de energia K = diag([L1, L3, C1, C2])
    K = diag([L1, L3, C1, C2]);

    % --- Subintervalo 1 (Ton: Chave S fechada; D2, D4 ON) ---
    A1 = [ 0,  0,   0,     0   ;
           0,  0,   1,    -1   ;
           0, -1,   0,     0   ;
           0,  1,   0,   -1/R ];
    B1 = [ 1 ; 1 ; 0 ; 0 ];

    % --- Subintervalo 2 (Toff: Chave S aberta; D1, D3 ON) ---
    A2 = [ 0,  0, -f_sl,   0   ;
           0,  0,   0,    -1   ;
           1,  0,   0,     0   ;
           0,  1,   0,   -1/R ];
    B2 = [ f_sl ; 1 ; 0 ; 0 ];

    % --- Modelo Médio e Linearização (Small-Signal SSA) ---
    A_mat = D1*A1 + D2*A2;
    B_mat = D1*B1 + D2*B2;

    % Ponto de operação CC: X = [IL1; IL3; VC1; VC2]
    X_mat = -A_mat \ (B_mat * Vg);

    % Vetor de perturbação do ciclo de trabalho (d_hat)
    T1 = (A1 - A2)*X_mat + (B1 - B2)*Vg;

    % Normalização pela matriz K
    An  = K \ A_mat;
    Bvg = K \ B_mat;
    Bd  = K \ T1;

    % --- Seleção de Entrada e Saída conforme a FT escolhida ---
    switch upper(strtrim(FT))
        case 'GVD'
            B_in  = Bd;
            C_out = [0, 0, 0, 1];
        case 'GVVG'
            B_in  = Bvg;
            C_out = [0, 0, 0, 1];
        case 'GIL1D'
            B_in  = Bd;
            C_out = [1, 0, 0, 0];
        case 'GIL3D'
            B_in  = Bd;
            C_out = [0, 1, 0, 0];
        otherwise
            error('FT inválida: "%s". Use ''Gvd'', ''Gvvg'', ''GiL1d'' ou ''GiL3d''.', FT);
    end

    % --- Cálculo Rápido e Numericamente Exato (Espaço de Estados) ---
    sys = ss(An, B_in, C_out, 0);
    P   = eig(An);
    Z   = tzero(sys);
    Kdc = -C_out * (An \ B_in);

    % Monta objeto tf apenas se o chamador realmente precisar de TF
    if nargout >= 1
        TF = minreal(tf(sys), 1e-6);
    else
        TF = [];
    end
end
