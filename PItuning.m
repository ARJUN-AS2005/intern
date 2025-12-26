clc; clear;
%% ================== LOAD MODEL ==================
modelPath = 'C:\Users\EEE LAB\Downloads';
addpath(modelPath);

modelName = 'PI_FOC_TUNING';
load_system(modelName);
%% ================== PARAMETERS ==================
params.Rs = 0.018;
params.Ls = 0.000192;
params.J  = 0.000168;
params.B  = 0.001;
params.KT = 0.232;
params.p  = 4;
params.fsw = 10000;
params.Ts = 1e-4;

s = tf('s');

%% ================== SPEED OPERATING POINT ==================
speed_rpm_list = 100;

%% ================== CURRENT LOOP FREQUENCY RANGE ==================
omega_cb     = (1/5)*2*pi*params.fsw;
omega_cc_min = 2*pi*params.p*3000/60;
omega_cc_max = (1/1.4)*omega_cb;

wcc_range   = linspace(omega_cc_min, omega_cc_max, 40);
phi_c_range = linspace(40, 90, 20);

phi_s_range = linspace(40, 89, 20);

%% ================== PLANTS ==================
Gdelay   = 1/(1.5*params.Ts*s + 1);
Gplant_q = 1/(params.Ls*s + params.Rs);
Ginertia = 30/(pi*params.J*s);

%% ================== RESULT STORAGE ==================
results = struct([]);

%% ================== MAIN LOOP ==================
%for idx = 1:length(speed_rpm_list)

    %rpm = speed_rpm_list(idx);
    speed_ref  = speed_rpm_list;
    torque_ref = 2;

    fprintf('\nOptimizing for %d rpm\n', speed_ref);

    best.ITAE = inf;
    best.valid = false;

  %% ================== MAIN SEARCH ==================
for wcc = wcc_range
    for phic = phi_c_range

        %% -------- CURRENT LOOP PI --------
        phic_rad = deg2rad(phic);

        A_c = tan(phic_rad - pi/2 ...
              + atan(1.5*wcc*params.Ts) ...
              + atan(wcc*params.Ls/params.Rs));

        mag_c = (1 + (1.5*wcc*params.Ts)^2) * ...
                (params.Rs^2 + (wcc*params.Ls)^2);

        kpq = A_c * sqrt(mag_c) / sqrt(1 + A_c^2);
        kiq = wcc * sqrt(mag_c) / sqrt(1 + A_c^2);

        %% -------- CURRENT LOOP STABILITY --------
        Gopen_q = (kpq + kiq/s) * Gdelay * Gplant_q;
        [Gm_q, Pm_q] = margin(Gopen_q);

        if isempty(Pm_q) || isnan(Pm_q) || Pm_q <= 0 || mag2db(Gm_q) <= 0
            continue
        end

        %% -------- SPEED LOOP BANDWIDTH --------
        wcl = 2*pi*1.1*wcc;
        wcs_max = (1/14) * wcl;
        wcs_min = wcs_max / 10;

        wcs_range = linspace(wcs_min, wcs_max, 20);

        %% -------- SPEED LOOP SEARCH --------
        for wcs = wcs_range
            for phis = phi_s_range

                phis_rad = deg2rad(phis);

                %% -------- SPEED PI --------
                kpN = (pi * params.J * wcs * sin(phis_rad)) / 30;
                kiN = (pi * params.J * wcs^2 * cos(phis_rad)) / 30;

                if kpN <= 0 || kiN <= 0
                    continue
                end

                %% -------- SPEED LOOP STABILITY --------
                Gopen_N = (kpN + kiN/s) * Ginertia;                [Gm_N, Pm_N] = margin(Gopen_N);

                if isempty(Pm_N) || isnan(Pm_N) || Pm_N <= 0 || mag2db(Gm_N) <= 0
                    continue
                end

                %% -------- SIMULATION --------
                assignin('base','kpq',kpq);
                assignin('base','kiq',kiq);
                assignin('base','kpN',kpN);
                assignin('base','kiN',kiN);
                assignin('base','speed_ref',speed_ref);
                assignin('base','torque_ref',torque_ref);

                out = sim(modelName,'StopTime','0.5','FastRestart','on');

                if ~isfield(out,'speedfoc') || ~isfield(out,'torquefoc')
                    continue
                end

                %% -------- ITAE --------
                t  = out.speedfoc.time;
                ys = out.speedfoc.signals.values;
                    yt = out.torquefoc.signals.values;

                itae_speed  = trapz(t, t .* abs(speed_ref - ys));
                itae_torque = trapz(t, t .* abs(yt));
                itae_total  = itae_speed + itae_torque;

                if itae_total < best.ITAE
                    best.valid = true;
                    best.ITAE = itae_total;
                    best.kpq = kpq; best.kiq = kiq;
                    best.kpN = kpN; best.kiN = kiN;
                    best.wcc = wcc; best.wcs = wcs;
                    best.phic = phic; best.phis = phis;
                end

            end
        end
    end
end
