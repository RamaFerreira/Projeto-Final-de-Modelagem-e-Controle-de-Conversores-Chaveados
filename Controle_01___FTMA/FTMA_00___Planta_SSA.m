function out = FTMA_00___Planta_SSA(L12, L3, C1, CPV, r_pv, D1, Vo, R_load)
% =========================================================================
% FTMA_00___PLANTA_SSA - Motor SSA (4ª Ordem) do Conversor Boost Modificado
%                        VMC-LCD no Modelo Solar FV (Barramento Vo = 400 V)
% =========================================================================
% Estados  : x(t) = [ iL12 ; iL3 ; vC1 ; vPV ]^T
% Entradas : u(t) = [ I_N  ; Vo ]^T   (Equivalente Norton FV no MPP)
% Saídas   : y(t) = [ iL12 ; vPV ]^T
%
% Modos de uso:
%   1) C = FTMA_00___Planta_SSA('cenarios')
%      Retorna struct com os 3 cenários validados na Variação Paramétrica (100% CCM):
%        C.Nom         -> Caso Nominal STC (D = 0,8248 | r_pv = 3,16 Ohm | Vpv = 41,7 V)
%        C.Pior_Gvpvd  -> Pior Caso CCM da Malha Externa (D = 0,900 | r_pv = 6,32 Ohm | RHPZ)
%        C.Pior_GiL12d -> Pior Caso CCM da Malha Interna (D = 0,779 | r_pv = 6,32 Ohm)
%
%   2) P = FTMA_00___Planta_SSA(L12, L3, C1, CPV, r_pv, D1, Vo, R_load)
%      Monta a planta para um ponto operacional personalizado.
% =========================================================================

    if nargin == 1 && ischar(L12) && strcmpi(L12, 'cenarios')
        Vo_nom = 400.0;
        R_dec  = 0.10;

        % 1) Caso Nominal (STC: CS6W-550MS | Vpv = 41,7 V | Imp = 13,2 A | Pg = 550 W)
        out.Nom = monta_planta_solar( ...
            680e-6, 4.70e-3, 4.70e-6, 470e-6, 41.7/13.2, 0.824825, Vo_nom, R_dec, ...
            'Caso Nominal (D = 0,825 | r_{pv} = 3,16 \Omega)');

        % 2) Pior Caso CCM da Malha Externa — Gvpvd(s) (Sombreamento severo + RHPZ)
        out.Pior_Gvpvd = monta_planta_solar( ...
            612e-6, 4.23e-3, 4.23e-6, 517e-6, 6.320, 0.9000, Vo_nom, R_dec, ...
            'Pior Caso CCM G_{v_{PV}d} (D = 0,900 | r_{pv} = 6,32 \Omega | RHPZ)');

        % 3) Pior Caso CCM da Malha Interna — GiL12d(s) (Menor amortecimento absoluto)
        out.Pior_GiL12d = monta_planta_solar( ...
            748e-6, 5.17e-3, 4.23e-6, 517e-6, 6.320, 0.7790, Vo_nom, R_dec, ...
            'Pior Caso CCM G_{i_{L12}d} (D = 0,779 | r_{pv} = 6,32 \Omega)');

        % Atraso digital de controle (amostragem + atualização PWM: Td = 1,5*Ts @ 50 kHz)
        fs = 50e3;
        Td = 1.5 / fs;
        [num_td, den_td] = pade(Td, 2);
        out.fs    = fs;
        out.Ts    = 1 / fs;
        out.Td    = Td;
        out.FT_td = tf(num_td, den_td);
        return;
    end

    if nargin < 7, Vo     = 400.0; end
    if nargin < 8, R_load = 0.10;  end
    out = monta_planta_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, 'Personalizado');
end

function P = monta_planta_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, rotulo)
    D2   = 1 - D1;
    f_sl = 0.5;                 % Simetria L1 = L2 = L12
    K    = diag([L12, L3, C1, CPV]);

    % Equivalente Norton no MPP para (D1, r_pv, Vo)
    Vpv_est = Vo * D2 / (1 + D1^2);
    I_N     = 2.0 * Vpv_est / r_pv;
    U       = [I_N; Vo];

    % Estado 1: Ton (S, D2, D4 ON)
    A1 = [ 0,   0,      0,  1     ;
           0,  -R_load, 1,  1     ;
           0,  -1,      0,  0     ;
          -2,  -1,      0, -1/r_pv ];
    B1 = [ 0,  0 ;
           0, -1 ;
           0,  0 ;
           1,  0 ];

    % Estado 2: Toff (D1, D3 ON)
    A2 = [ 0,   0,     -f_sl,  f_sl  ;
           0,  -R_load, 0,     1     ;
           1,   0,      0,     0     ;
          -1,  -1,      0,    -1/r_pv ];
    B2 = B1;

    % Ponto de Equilíbrio CC
    Am = D1*A1 + D2*A2;
    Bm = D1*B1 + D2*B2;
    X  = -Am \ (Bm * U);

    % Linearização para pequenos sinais
    An  = K \ Am;
    Bd  = K \ ((A1 - A2)*X + (B1 - B2)*U);
    BiN = K \ Bm(:, 1);         % Entrada de perturbação solar i_N(s)
    Bvo = K \ Bm(:, 2);         % Entrada de perturbação no barramento v_o(s)

    Cvpv  = [0, 0, 0, 1];
    CiL12 = [1, 0, 0, 0];
    CiL3  = [0, 1, 0, 0];

    % Sistemas em Espaço de Estados
    sys_vpvd      = ss(An, Bd,   Cvpv,  0);
    sys_vpvd_ctrl = ss(An, Bd,  -Cvpv,  0);  % Polaridade de controle: e_v = v_PV - v_ref (Kdc > 0!)
    sys_iL12d     = ss(An, Bd,   CiL12, 0);
    sys_iL3d      = ss(An, Bd,   CiL3,  0);
    sys_vpv_iN    = ss(An, BiN,  Cvpv,  0);
    sys_vpv_vo    = ss(An, Bvo,  Cvpv,  0);

    P.Nome   = rotulo;
    P.Params = struct('L12',L12,'L3',L3,'C1',C1,'CPV',CPV,'r_pv',r_pv, ...
                      'D1',D1,'Vo',Vo,'R_load',R_load,'I_N',I_N,'Vpv',X(4),'Pg',X(4)^2/r_pv);
    P.X_cc   = X;
    P.An = An; P.Bd = Bd; P.BiN = BiN; P.Bvo = Bvo;
    P.Cvpv = Cvpv; P.CiL12 = CiL12; P.CiL3 = CiL3;

    % Espaço de Estados e Funções de Transferência (zpk / tf)
    P.ss_Gvpvd      = sys_vpvd;       P.Gvpvd      = zpk(sys_vpvd);
    P.ss_Gvpvd_ctrl = sys_vpvd_ctrl;  P.Gvpvd_ctrl = zpk(sys_vpvd_ctrl);
    P.ss_GiL12d     = sys_iL12d;      P.GiL12d     = zpk(sys_iL12d);
    P.ss_GiL3d      = sys_iL3d;       P.GiL3d      = zpk(sys_iL3d);
    P.ss_Gvpv_iN    = sys_vpv_iN;     P.Gvpv_iN    = zpk(sys_vpv_iN);
    P.ss_Gvpv_vo    = sys_vpv_vo;     P.Gvpv_vo    = zpk(sys_vpv_vo);

    % Polos, Zeros e Ganhos CC exatos
    P.Polos    = eig(An);
    P.Z_Gvpvd  = tzero(sys_vpvd);
    P.Z_GiL12d = tzero(sys_iL12d);

    P.Kdc_Gvpvd  = -Cvpv  * (An \ Bd);
    P.Kdc_GiL12d = -CiL12 * (An \ Bd);
    P.Kdc_GiL3d  = -CiL3  * (An \ Bd);
end
